"""Extract the numbers of IEEE Std 802.11-2024 Annex I.1 (Example 1, BCC encoding) into annex_i1.json.

Usage: python -m amaranth_wifi.annex_extract <annex-I text> [out.json]

The input is the plain text of Annex I (for example `pdftotext -layout` of the standard's Annex I pages); the
standard itself is not distributed with this code. Only the tables' numbers are written out.

JSON layout (keys are the 2024 table numbers):
  I1          the 100-octet PSDU (list of octet values)
  I2 I5       frequency-domain short / long training symbols, I11 SIGNAL with pilots, I20 first DATA symbol:
              64 [re, im] pairs in IFFT order (index 0 = DC, index 63 = subcarrier -1)
  I3 I4 I6 I12 time-domain tables, [re, im] pairs from index 0
  I7 I8 I9 I19  SIGNAL bits, coded SIGNAL bits, interleaved SIGNAL bits, interleaved first DATA symbol:
              strings of '0'/'1' in transmit order
  I13 I15 I16 DATA bits before scrambling, after scrambling, after BCC encoding + puncturing (all symbols):
              strings of '0'/'1' in transmit order (B0 of each octet first)
  I14         the 127-bit scrambling sequence for the example's scrambler state
  I17 I18     the interleaver's first and second permutation (k -> i, i -> j) for 16-QAM, 192 entries each
  I21         pilot polarity p_n for the SIGNAL symbol and the six DATA symbols
  PPDU        Tables I-22 to I-30 joined: the whole 881-sample windowed PPDU
"""
import json
import re
import sys

TITLE = re.compile(r"Table I-(\d+)—")
HEX = re.compile(r"0x([0-9A-Fa-f]{2})\b")
CPLX = re.compile(r"(?<!\S)(-?\d+)\s+(-?\d+\.\d+|X)\s+(-?\d+\.\d+|X|0)(?=\s|$)")
PAIR = re.compile(r"(?<!\S)(\d+)\s+(-?\d+)(?=\s|$)")


def tables(text):
    """Map table number -> list of its lines (continuation pages joined)."""
    out, cur = {}, None
    for line in text.replace("–", "-").splitlines():
        m = TITLE.search(line)
        if m:
            cur = int(m.group(1))
            out.setdefault(cur, [])
            continue
        if line.lstrip().startswith(("I.1.", "I.2", "I.3")):
            cur = None          # a new subclause ends the table
        if cur is not None:
            out[cur].append(line)
    return out


def _skip(line):
    return ("IEEE" in line or "Copyright" in line or "Authorized" in line or "Downloaded" in line
            or "Restrictions" in line or "Part 11" in line or "reserved" in line)


def cplx(lines, lo, hi):
    d = {}
    for line in lines:
        if _skip(line):
            continue
        for k, re_, im in CPLX.findall(line):
            k = int(k)
            if re_ == "X":
                continue
            assert d.get(k, (float(re_), float(im))) == (float(re_), float(im)), (k, line)
            d[k] = (float(re_), float(im))
    assert sorted(d) == list(range(lo, hi)), (lo, hi, sorted(set(range(lo, hi)) - set(d)))
    return d


def pairs(lines, n):
    d = {}
    for line in lines:
        if _skip(line):
            continue
        for k, v in PAIR.findall(line):
            d.setdefault(int(k), int(v))
    assert sorted(d) == list(range(n)), (n, sorted(set(range(n)) ^ set(d)))
    return [d[k] for k in range(n)]


def hexes(lines):
    return [int(h, 16) for line in lines if not _skip(line) for h in HEX.findall(line)]


def ifft_order(d):
    return [list(d[k if k < 32 else k - 64]) for k in range(64)]


def bits_lsb_first(octets):
    return "".join(format(b, "08b")[::-1] for b in octets)


def bits_msb_first(octets):
    return "".join(format(b, "08b") for b in octets)


def extract(text):
    t = tables(text)
    j = {"_source": "IEEE Std 802.11-2024 Annex I.1 (Example 1, BCC encoding: 36 Mb/s, 100-octet PSDU), "
                    "the numbers of Tables I-1 to I-30. Layout: see annex_extract.py."}
    j["I1"] = hexes(t[1])
    assert len(j["I1"]) == 100
    for n in (2, 5, 11, 20):
        j[f"I{n}"] = ifft_order(cplx(t[n], -32, 32))
    for n, ln in ((3, 64), (4, 161), (6, 161), (12, 81)):
        d = cplx(t[n], 0, ln)
        j[f"I{n}"] = [list(d[k]) for k in range(ln)]
    for n, ln in ((7, 24), (8, 48), (9, 48), (19, 192)):
        b = pairs(t[n], ln)
        assert set(b) <= {0, 1}
        j[f"I{n}"] = "".join(map(str, b))
    j["I14"] = "".join(map(str, pairs(t[14], 127)))
    # I-13 octets are byte values (B0 sent first); I-15 / I-16 octets are written B0..B7 left to right.
    j["I13"] = bits_lsb_first(hexes(t[13]))
    j["I15"] = bits_msb_first(hexes(t[15]))
    j["I16"] = bits_msb_first(hexes(t[16]))
    assert len(j["I13"]) == len(j["I15"]) == 864 and len(j["I16"]) == 1152
    j["I17"] = pairs(t[17], 192)
    j["I18"] = pairs(t[18], 192)
    pol = []
    for line in t[21]:
        m = re.match(r"\s*(\d)\s+(SIGNAL|DATA \d)\s+(-?1)\s", line)
        if m:
            pol.append((int(m.group(1)), int(m.group(3))))
    assert [i for i, _ in pol] == list(range(7)), pol
    j["I21"] = [p for _, p in pol]
    ppdu = {}
    # each table's own index range is read from the text; overlapping samples must agree
    for n in range(22, 31):
        d = {}
        for line in t[n]:
            if not _skip(line):
                for k, re_, im in CPLX.findall(line):
                    d[int(k)] = (float(re_), float(im))
        ks = sorted(d)
        assert ks == list(range(ks[0], ks[-1] + 1)), n
        for k, v in d.items():
            assert ppdu.get(k, v) == v, (n, k, ppdu[k], v)
            ppdu[k] = v
    assert sorted(ppdu) == list(range(881))
    j["PPDU"] = [list(ppdu[k]) for k in range(881)]
    return j


def main(argv):
    j = extract(open(argv[1], encoding="utf-8").read())
    out = argv[2] if len(argv) > 2 else "annex_i1.json"
    with open(out, "w") as f:
        json.dump(j, f, separators=(",", ":"))
        f.write("\n")


if __name__ == "__main__":
    main(sys.argv)
