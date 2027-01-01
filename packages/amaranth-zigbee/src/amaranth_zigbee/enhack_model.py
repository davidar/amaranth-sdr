"""Python references for amaranth_zigbee.enhack (no Amaranth): the header walk, Frame Pending eligibility, the CSL
phase, CCM* MIC-32 and the whole Enhanced ACK for a received frame. Sources: IEEE 802.15.4-2015 (7.2 frame formats,
7.4.2.3 CSL IE, 9.3 CCM*), Thread 1.4.1 3.2.6.3.5 for the phase bound, and the behaviour of OpenThread's frame
builder and Nordic's nrf_802154 driver where the standard leaves a choice; no code of theirs."""

__all__ = ["parse_mhr", "fp_eligible", "csl_phase", "ccm_nonce", "ccm_star_mic32", "enh_ack", "blob_with_patches"]


def _alen(mode):
    return {2: 2, 3: 8}.get(mode, 0)


def parse_mhr(psdu):
    """The MHR fields an Enh-ACK needs (802.15.4-2015 7.2, Table 7-2), as EnhAck's parser reads them."""
    f = bytes(psdu) + bytes(40)
    fc = f[0] | f[1] << 8
    ftype, sec, ar, comp = fc & 7, (fc >> 3) & 1, (fc >> 5) & 1, (fc >> 6) & 1
    seqsup, iep, dmode, ver, smode = (fc >> 8) & 1, (fc >> 9) & 1, (fc >> 10) & 3, (fc >> 12) & 3, (fc >> 14) & 3
    v2 = ver == 2
    seqp = not (seqsup and v2)
    dp, sp, both_ext = dmode >= 2, smode >= 2, dmode == 3 and smode == 3
    if v2:
        if dp and sp: dpan = (not comp) if both_ext else True
        elif dp: dpan = not comp
        elif sp: dpan = False
        else: dpan = bool(comp)
        span = sp and not comp and not (dp and both_ext)
    else:
        dpan, span = dp, sp and not comp
    o = 2 + int(seqp)
    o_daddr = o + 2 * dpan
    o_span = o_daddr + _alen(dmode)
    o_src = o_span + 2 * span
    o_aux = o_src + _alen(smode)
    sc = f[o_aux]
    fcsup = bool(sc >> 5 & 1) and v2
    return dict(ftype=ftype, sec=sec, ar=ar, ver=ver, seqp=seqp, iep=iep, dmode=dmode, smode=smode,
                seq=f[2] if seqp else 0, dpan=int.from_bytes(f[o:o + 2], "little") if dpan else None,
                span=int.from_bytes(f[o_span:o_span + 2], "little") if span else None,
                src=f[o_src:o_src + _alen(smode)], sec_level=sc & 7 if sec else 0, kim=(sc >> 3) & 3 if sec else 0,
                key_index=f[o_aux + 1 + (0 if fcsup else 4)] if sec else 0)


def fp_eligible(h, dreq, fp_data):
    """Which frames may get Frame Pending from a source-match table: Data Requests; with fp_data also data frames;
    2015 frames: data frames and every command (the rule of OpenThread's example radio for Thread 1.2 and later)."""
    if h["ver"] == 2:
        return h["ftype"] in (1, 3)
    return bool(dreq) or (fp_data and h["ftype"] == 1)


def csl_phase(t_mhr, t_sample, period_units, csl_unit=9600):
    """CSL phase (CSL IE: 802.15.4-2015 7.4.2.3, 802.15.4-2024 10.5.5.1) in units of 10 symbols: the time from the
    frame's first MHR symbol to the next sample time, rounded to the nearest unit, as Nordic's nrf_802154 driver
    computes it; 0 or 1 -> one period (Thread 1.4.1 3.2.6.3.5: CslPhase > 1 and <= CslPeriod; a phase of 1 unit =
    160 us puts the sender's preamble start, 192 us earlier, in the past). The 1 -> period case reports the sample
    one period on, up to 1.5 units (240 us) early. Times in samples; csl_unit = samples per unit. EnhAck applies the
    same rule."""
    CSL_UNIT = csl_unit
    pt = period_units * CSL_UNIT
    d = t_sample - t_mhr
    while d > pt: d -= pt
    while d <= 0: d += pt
    ph = (d + CSL_UNIT // 2) // CSL_UNIT
    return period_units if ph <= 1 else ph


def ccm_nonce(ext_addr_int, fcnt, level=5):
    """CCM* nonce: source extended address (as printed, big-endian), frame counter (big-endian), security level."""
    return ext_addr_int.to_bytes(8, "big") + fcnt.to_bytes(4, "big") + bytes([level])


def ccm_star_mic32(key, nonce, aad):
    """CCM* with M = 4, L = 2, no payload: the MIC over `aad` (pure Python)."""
    from amaranth_crypto.aes import aes128_encrypt
    key, nonce, aad = bytes(key), bytes(nonce), bytes(aad)
    assert len(nonce) == 13 and len(aad) < 0xFF00
    x = aes128_encrypt(key, bytes([0x49 if aad else 0x09]) + nonce + bytes(2))   # an Enh-ACK always has AAD
    a = len(aad).to_bytes(2, "big") + aad if aad else b""
    a += bytes((-len(a)) % 16)
    for k in range(0, len(a), 16):
        x = aes128_encrypt(key, bytes(u ^ v for u, v in zip(x, a[k:k + 16])))
    s0 = aes128_encrypt(key, bytes([0x01]) + nonce + bytes(2))
    return bytes(u ^ v for u, v in zip(x[:4], s0[:4]))


def enh_ack(psdu, *, fp=0, ext_addr=0, fcnt=0, key=None, csl_ie=None, blob=b""):
    """Reference Enh-ACK (PHR + MPDU without FCS) for a received frame-version-2 PSDU, as EnhAck builds it
    and as OpenThread's TxFrame::GenerateEnhAck lays it out: FC (ACK, version 2, src none, dst = the frame's
    source, PAN ID compression set iff no PAN ID is carried), seq, the frame's source PAN (else its destination PAN),
    the frame's source address, then for a secured frame an aux header (level 5, key id mode 1, `fcnt`, the frame's
    key index), header IEs (`csl_ie` = (phase, period) or None, then `blob`), then MIC-32. None if no ACK is due."""
    h = parse_mhr(psdu)
    if h["ver"] != 2 or not h["seqp"] or h["smode"] < 2:
        return None
    if h["sec"] and (h["sec_level"] != 5 or h["kim"] != 1 or key is None):
        return None
    pan = h["span"] if h["span"] is not None else h["dpan"]
    ies = b""
    if csl_ie is not None:
        ies += bytes([0x04, 0x0D]) + csl_ie[0].to_bytes(2, "little") + csl_ie[1].to_bytes(2, "little")
    ies += bytes(blob)
    fc = 0x02 | h["sec"] << 3 | fp << 4 | (0 if pan is not None else 1) << 6
    fc |= (1 if ies else 0) << 9 | h["smode"] << 10 | 2 << 12
    mhr = fc.to_bytes(2, "little") + bytes([h["seq"]])
    mhr += pan.to_bytes(2, "little") if pan is not None else b""
    mhr += h["src"]
    if h["sec"]:
        mhr += bytes([0x0D]) + fcnt.to_bytes(4, "little") + bytes([h["key_index"]])
    mhr += ies
    mic = ccm_star_mic32(key, ccm_nonce(ext_addr, fcnt), mhr) if h["sec"] else b""
    mpdu = mhr + mic
    return bytes([len(mpdu) + 2]) + mpdu


def blob_with_patches(blob, patches, luts, rssi):
    """A peer's IE bytes as sent: patch positions (byte index, table select) replaced by luts[sel][min(rssi, 255)]."""
    b = bytearray(blob)
    for pos, sel in patches:
        if sel and pos < len(b):
            b[pos] = luts[sel][min(rssi, 255)]
    return bytes(b)
