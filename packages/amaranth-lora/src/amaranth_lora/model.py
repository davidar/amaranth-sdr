# SPDX-License-Identifier: MIT
"""LoRa bit chain, both directions.

Transmit order (one frame):

    payload bytes -> whiten -> nibbles (low first) ++ CRC nibbles (not whitened)
    explicit header: 5 nibbles in front
    -> Hamming (4, 4+cr) per nibble (first block at 4/8, the rest at the frame's cr)
    -> diagonal interleaver per block (or the long interleaver after the first block)
    -> reduced-rate mapping (first block, and every block under LDRO)
    -> inverse Gray -> +1 mod N -> chirp id

Everything here is integer arithmetic on Python ints and lists; numpy is not needed.

Coding-rate conventions: ``cr`` is 1..4 for 4/5..4/8. The header's CR field is 1..4 for the block interleaver
and 5, 6, 7 for long interleaving at 4/5, 4/6, 4/8 (4/7 has no long-interleaved form).
"""

from dataclasses import dataclass, field

__all__ = [
    "whitening_sequence", "whitening_nibble", "crc16", "payload_crc", "header_nibbles", "header_check",
    "hamming_encode", "hamming_decode", "interleave", "deinterleave", "gray", "inverse_gray",
    "to_chirp_id", "from_chirp_id", "ldro_auto", "cr_field_for", "cr_from_field", "n_payload_symbols",
    "encode", "decode", "decode_header", "Header", "Decoded",
]

LI_FIELD = {1: 5, 2: 6, 4: 7}
LI_CR = {5: 1, 6: 2, 7: 4}


# --- whitening -----------------------------------------------------------------------------------------------

def whitening_sequence(n):
    """First ``n`` bytes of the whitening sequence (8-bit Fibonacci LFSR x^8+x^6+x^5+x^4+1, seed 0xFF)."""
    out = []
    w = 0xFF
    for _ in range(n):
        out.append(w)
        fb = ((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1
        w = ((w << 1) | fb) & 0xFF
    return out


_W = whitening_sequence(255)


def whitening_nibble(j):
    """Whitening nibble for payload nibble ``j`` (low nibble of W[j/2] for even j, high nibble for odd j)."""
    w = _W[(j >> 1) % 255]
    return (w >> 4) & 0xF if j & 1 else w & 0xF


# --- CRC and header ------------------------------------------------------------------------------------------

def crc16(data, init=0x0000):
    """CRC-16, polynomial 0x1021, MSB first, no reflection, no final XOR."""
    crc = init
    for b in data:
        crc ^= (b & 0xFF) << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def payload_crc(payload):
    """The 16-bit value a LoRa frame carries for ``payload``: CRC over all but the last two bytes, XOR those two
    bytes as a big-endian word. Missing bytes of payloads shorter than two count as zero."""
    p = bytes(payload)
    if len(p) >= 2:
        return crc16(p[:-2]) ^ (p[-2] << 8) ^ p[-1]
    return p[0] if p else 0


def _bit(x, i):
    return (x >> i) & 1


def _header_checksum(h0, h1, h2):
    c4 = _bit(h0, 3) ^ _bit(h0, 2) ^ _bit(h0, 1) ^ _bit(h0, 0)
    c3 = _bit(h0, 3) ^ _bit(h1, 3) ^ _bit(h1, 2) ^ _bit(h1, 1) ^ _bit(h2, 0)
    c2 = _bit(h0, 2) ^ _bit(h1, 3) ^ _bit(h1, 0) ^ _bit(h2, 3) ^ _bit(h2, 1)
    c1 = _bit(h0, 1) ^ _bit(h1, 2) ^ _bit(h1, 0) ^ _bit(h2, 2) ^ _bit(h2, 1) ^ _bit(h2, 0)
    c0 = _bit(h0, 0) ^ _bit(h1, 1) ^ _bit(h2, 3) ^ _bit(h2, 2) ^ _bit(h2, 1) ^ _bit(h2, 0)
    return c4, (c3 << 3) | (c2 << 2) | (c1 << 1) | c0


def header_nibbles(length, cr_field, crc):
    """The five explicit-header nibbles."""
    if not 0 <= length <= 255:
        raise ValueError("length must be 0..255")
    h0, h1 = length >> 4, length & 0xF
    h2 = ((cr_field & 7) << 1) | (1 if crc else 0)
    h3, h4 = _header_checksum(h0, h1, h2)
    return [h0, h1, h2, h3, h4]


@dataclass
class Header:
    length: int
    cr_field: int
    crc: bool
    checksum_ok: bool

    @property
    def long_interleaving(self):
        return self.cr_field in LI_CR

    @property
    def cr(self):
        return LI_CR.get(self.cr_field, self.cr_field)

    @property
    def valid(self):
        return self.checksum_ok and self.length > 0 and 1 <= self.cr_field <= 7


def header_check(nibbles):
    """Parse five header nibbles; returns a ``Header`` (``valid`` tells whether a receiver should accept it)."""
    h0, h1, h2, h3, h4 = nibbles[:5]
    c4, c30 = _header_checksum(h0, h1, h2)
    ok = h3 == c4 and h4 == c30
    return Header(length=(h0 << 4) | h1, cr_field=(h2 >> 1) & 7, crc=bool(h2 & 1), checksum_ok=ok)


# --- Hamming -------------------------------------------------------------------------------------------------

def _parity_bits(d, cr):
    d0, d1, d2, d3 = (_bit(d, i) for i in range(4))
    if cr == 1:
        return [d0 ^ d1 ^ d2 ^ d3]
    p = [d0 ^ d1 ^ d2, d1 ^ d2 ^ d3, d0 ^ d1 ^ d3, d0 ^ d2 ^ d3]
    return p[:2] if cr == 2 else p[:3] if cr == 3 else p


def hamming_encode(nibble, cr):
    """Codeword of 4+cr bits as an int whose MSB is d0 (bit order d0 d1 d2 d3 p0 p1 p2 p3, MSB first)."""
    bits = [_bit(nibble, i) for i in range(4)] + _parity_bits(nibble & 0xF, cr)
    v = 0
    for b in bits:
        v = (v << 1) | b
    return v


_CODEBOOK = {cr: [hamming_encode(n, cr) for n in range(16)] for cr in (1, 2, 3, 4)}


def hamming_decode(codeword, cr):
    """Hard-decision decode of one codeword. Returns ``(nibble, errors)``.

    Policy (implementer's choice, see NOTES.md): 4/7 and 4/8 decode to the nearest codeword (one error corrected;
    ``errors`` = Hamming distance to it, so 2 at 4/8 flags an uncorrectable word whose data bits are still the
    nearest guess, lowest nibble on a tie); 4/5 and 4/6 cannot correct, so the data bits are taken as received and
    ``errors`` is 1 when the parity does not match.
    """
    L = 4 + cr
    cw = codeword & ((1 << L) - 1)
    if cr in (1, 2):
        d = 0
        for i in range(4):
            d |= _bit(cw, L - 1 - i) << i
        return d, int(_CODEBOOK[cr][d] != cw)
    best, bestd = 0, L + 1
    for n, c in enumerate(_CODEBOOK[cr]):
        dist = bin(c ^ cw).count("1")
        if dist < bestd:
            best, bestd = n, dist
    return best, bestd


# --- interleavers --------------------------------------------------------------------------------------------

def interleave(codewords, sf_app, cr):
    """Diagonal interleaver: ``sf_app`` codewords of 4+cr bits -> 4+cr symbol values of ``sf_app`` bits."""
    R, L = sf_app, 4 + cr
    if len(codewords) != R:
        raise ValueError("need exactly sf_app codewords")
    out = []
    for i in range(L):
        v = 0
        for j in range(R):
            r = (i - j - 1) % R
            b = _bit(codewords[r], L - 1 - i)
            v |= b << (sf_app - 1 - j)
        out.append(v)
    return out


def deinterleave(values, sf_app, cr):
    """Inverse of ``interleave``: 4+cr symbol values -> ``sf_app`` codewords."""
    R, L = sf_app, 4 + cr
    if len(values) != L:
        raise ValueError("need exactly 4+cr values")
    out = []
    for r in range(R):
        cw = 0
        for c in range(L):
            b = _bit(values[c], sf_app - 1 - ((c - r - 1) % R))
            cw |= b << (L - 1 - c)
        out.append(cw)
    return out


def long_interleave(codewords, cr, bits_per_symbol):
    """Long interleaver: bit c of codeword n -> stream position R*c + n; stream packed LSB first into symbols."""
    R, L = len(codewords), 4 + cr
    stream = [0] * (R * L)
    for n, cw in enumerate(codewords):
        for c in range(L):
            stream[R * c + n] = _bit(cw, L - 1 - c)
    nsym = -(-len(stream) // bits_per_symbol)
    stream += [0] * (nsym * bits_per_symbol - len(stream))
    out = []
    for s in range(nsym):
        v = 0
        for b in range(bits_per_symbol):
            v |= stream[s * bits_per_symbol + b] << b
        out.append(v)
    return out


def long_deinterleave(values, n_codewords, cr, bits_per_symbol):
    """Inverse of ``long_interleave``."""
    R, L = n_codewords, 4 + cr
    stream = []
    for v in values:
        stream.extend(_bit(v, b) for b in range(bits_per_symbol))
    stream += [0] * max(0, R * L - len(stream))
    out = []
    for n in range(R):
        cw = 0
        for c in range(L):
            cw |= stream[R * c + n] << (L - 1 - c)
        out.append(cw)
    return out


# --- Gray mapping and chirp ids ------------------------------------------------------------------------------

def gray(x):
    return x ^ (x >> 1)


def inverse_gray(v):
    x = 0
    while v:
        x ^= v
        v >>= 1
    return x


def _parity(x):
    return bin(x).count("1") & 1


def to_chirp_id(value, sf, reduced):
    """Symbol value -> chirp id. ``reduced``: ``value`` has SF-2 bits and is sent as 4x + 2*parity(x)."""
    N = 1 << sf
    v = 4 * value + 2 * _parity(value) if reduced else value
    return (inverse_gray(v % N) + 1) % N


def from_chirp_id(k, sf, reduced):
    """Chirp id -> symbol value (SF-2 bits when ``reduced``, else SF bits). Hard decision."""
    N = 1 << sf
    v = (int(k) - 1) % N
    if reduced:
        return gray(((v + 2) >> 2) % (N >> 2))
    return gray(v)


# --- frame layout --------------------------------------------------------------------------------------------

def ldro_auto(sf, bw_hz):
    """LowDataRateOptimize on when the symbol time exceeds 16 ms."""
    return (1 << sf) / bw_hz > 16e-3


def cr_field_for(cr, long_interleaving=False):
    if long_interleaving:
        if cr not in LI_FIELD:
            raise ValueError("long interleaving exists for 4/5, 4/6, 4/8 only")
        return LI_FIELD[cr]
    return cr


def cr_from_field(cr_field):
    return LI_CR.get(cr_field, cr_field)


def _n_nibbles(length, crc, implicit):
    return 2 * length + (4 if crc else 0) + (0 if implicit else 5)


def n_payload_symbols(sf, length, cr, crc=True, ldro=False, implicit=False, long_interleaving=False,
                      li_ldro="reduced"):
    """Number of chirps after the 2.25 down-chirps (header block included)."""
    first = sf - 2
    rest = max(_n_nibbles(length, crc, implicit) - first, 0)
    if long_interleaving:
        bps = sf - 2 if (ldro and li_ldro == "reduced") else sf
        return 8 + -(-rest * (4 + cr) // bps)
    per = sf - 2 if ldro else sf
    return 8 + -(-rest // per) * (4 + cr)


def _whitened_payload_nibbles(payload, header_block_payload, long_interleaving):
    nib = []
    for i, b in enumerate(payload):
        nib.append(b & 0xF)
        nib.append(b >> 4)
    out = []
    for j, n in enumerate(nib):
        jw = j - header_block_payload if (long_interleaving and j >= header_block_payload) else j
        out.append(n ^ whitening_nibble(jw))
    return out


def encode(payload, sf, cr, crc=True, ldro=False, implicit=False, long_interleaving=False, li_ldro="reduced"):
    """Payload bytes -> list of chirp ids (the payload part of the frame, after the SFD).

    ``li_ldro`` picks the long-interleaving layout under LDRO, which no recording has settled yet:
    "reduced" (SF-2 bits per symbol, sent in the reduced-rate form) or "full" (SF bits, LDRO ignored).
    """
    payload = bytes(payload)
    if not 7 <= sf <= 12:
        raise ValueError("SF 7..12")
    if cr not in (1, 2, 3, 4):
        raise ValueError("cr 1..4")
    if long_interleaving and cr == 3:
        raise ValueError("4/7 has no long-interleaved form")
    if not implicit and not 1 <= len(payload) <= 255:
        raise ValueError("explicit header needs 1..255 bytes")
    head = [] if implicit else header_nibbles(len(payload), cr_field_for(cr, long_interleaving), crc)
    first = sf - 2
    hb_payload = max(0, first - len(head))
    stream = head + _whitened_payload_nibbles(payload, hb_payload, long_interleaving)
    if crc:
        c = payload_crc(payload)
        stream += [(c >> (4 * i)) & 0xF for i in range(4)]

    ids = []
    blk = (stream[:first] + [0] * first)[:first]
    for v in interleave([hamming_encode(n, 4) for n in blk], first, 4):
        ids.append(to_chirp_id(v, sf, True))
    rest = stream[first:]
    if long_interleaving:
        if not rest:
            return ids
        reduced = ldro and li_ldro == "reduced"
        bps = sf - 2 if reduced else sf
        for v in long_interleave([hamming_encode(n, cr) for n in rest], cr, bps):
            ids.append(to_chirp_id(v, sf, reduced))
        return ids
    per = sf - 2 if ldro else sf
    for o in range(0, len(rest), per):
        blk = (rest[o:o + per] + [0] * per)[:per]
        for v in interleave([hamming_encode(n, cr) for n in blk], per, cr):
            ids.append(to_chirp_id(v, sf, ldro))
    return ids


# --- decoding ------------------------------------------------------------------------------------------------

@dataclass
class Decoded:
    header: Header = None
    payload: bytes = b""
    crc_ok: bool = None          # None: frame has no CRC
    crc_rx: int = None
    crc_calc: int = None
    n_symbols: int = 0
    codeword_errors: int = 0     # corrected or detected codeword errors (payload part)
    header_errors: int = 0
    long_interleaving: bool = False
    li_ldro: str = None
    ok: bool = False
    reason: str = ""
    extra: dict = field(default_factory=dict)


def decode_header_block(ids, sf):
    """First 8 chirp ids -> (SF-2 nibbles, error count)."""
    first = sf - 2
    vals = [from_chirp_id(k, sf, True) for k in ids[:8]]
    nib, err = [], 0
    for cw in deinterleave(vals, first, 4):
        n, e = hamming_decode(cw, 4)
        nib.append(n)
        err += e
    return nib, err


def decode_header(ids, sf):
    """Header from the first 8 chirp ids (explicit mode). Returns ``(Header, header-block nibbles, errors)``."""
    nib, err = decode_header_block(ids, sf)
    return header_check(nib[:5]), nib, err


def decode(ids, sf, ldro=False, implicit=None, li_ldro="reduced"):
    """Chirp ids (from the first symbol after the SFD) -> ``Decoded``.

    ``implicit``: None for explicit mode, else a tuple ``(length, cr, crc)``. ``ids`` may be longer than the frame.
    ``li_ldro``: "reduced", "full" or "both" (try reduced, then full on a CRC failure).
    """
    out = Decoded()
    if len(ids) < 8:
        out.reason = "short"
        return out
    nib, herr = decode_header_block(ids, sf)
    out.header_errors = herr
    if implicit is None:
        hdr = header_check(nib[:5])
        out.header = hdr
        if not hdr.valid:
            out.reason = "header"
            return out
        length, cr, crc, li = hdr.length, hdr.cr, hdr.crc, hdr.long_interleaving
        hb = nib[5:]
    else:
        length, cr, crc = implicit
        li = False
        out.header = Header(length, cr, crc, True)
        hb = nib
    out.long_interleaving = li
    if li and ldro and li_ldro == "both":
        first = decode(ids, sf, ldro, implicit, "reduced")
        if first.ok:
            return first
        second = decode(ids, sf, ldro, implicit, "full")
        return second if second.ok or second.reason != "short" else first
    if li and ldro:
        out.li_ldro = li_ldro

    total = _n_nibbles(length, crc, implicit is not None)
    first = sf - 2
    n_sym = n_payload_symbols(sf, length, cr, crc, ldro, implicit is not None, li, li_ldro)
    out.n_symbols = n_sym
    if len(ids) < n_sym:
        out.reason = "short"
        return out
    need = max(total - first, 0)
    rest, cerr = [], 0
    body = ids[8:n_sym]
    if li:
        reduced = ldro and li_ldro == "reduced"
        bps = sf - 2 if reduced else sf
        vals = [from_chirp_id(k, sf, reduced) for k in body]
        for cw in long_deinterleave(vals, need, cr, bps):
            n, e = hamming_decode(cw, cr)
            rest.append(n)
            cerr += e
    else:
        per = sf - 2 if ldro else sf
        L = 4 + cr
        for o in range(0, len(body), L):
            vals = [from_chirp_id(k, sf, ldro) for k in body[o:o + L]]
            for cw in deinterleave(vals, per, cr):
                n, e = hamming_decode(cw, cr)
                rest.append(n)
                cerr += e
    out.codeword_errors = cerr
    hb_payload = max(0, first - (0 if implicit is not None else 5))
    stream = (hb + rest)[:total - (0 if implicit is not None else 5)]
    pn = stream[:2 * length]
    pl = []
    for j, n in enumerate(pn):
        jw = j - hb_payload if (li and j >= hb_payload) else j
        pl.append(n ^ whitening_nibble(jw))
    out.payload = bytes(pl[2 * i] | (pl[2 * i + 1] << 4) for i in range(length))
    if crc:
        cn = stream[2 * length:2 * length + 4]
        out.crc_rx = cn[0] | (cn[1] << 4) | (cn[2] << 8) | (cn[3] << 12)
        out.crc_calc = payload_crc(out.payload)
        out.crc_ok = out.crc_rx == out.crc_calc
        out.ok = out.crc_ok
        out.reason = "" if out.ok else "crc"
    else:
        out.ok = True
    return out
