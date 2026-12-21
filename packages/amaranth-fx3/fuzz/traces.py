# SPDX-License-Identifier: MIT
"""GPIF fuzz traces (gpif_harness.cpp): FX3 timing knobs plus host transfers and FPGA packets. README.md.

Trace: {"fhalf": ps, "seed": n, "flags": b0 = out-of-contract knobs allowed, b1 = free resets, b2 = offer at reset release, "knobs": {...}, "ops": [...]}
knobs: flag_lat (2; 3 = outside), wm_rd (5), wm_wr (6), nbuf (1..4), sw_min / sw_max (buffer switch clocks, tSSD
2..68), host_delay (clocks before the host collects an IN buffer), glitch_p (one-clock READY+WATERMARK drops, /256,
outside the contract), adr_lat (flags of a new address after 2; 3 = outside).
ops:
  ["outx", thread, end, [words]]   host transfer words into OUT thread 0 (data) / 1 (control); end = end the transfer
  ["inpkt", path, gap, [words]]    an FPGA packet on rx (0) / resp (1); the first word's [15:0] is the CHDR length
  ["idle", n] ["tready", path, p] ["enb", n] ["fper", half_ps] ["rst", which, n] ["drain"]
"""
import json, random, struct

OPC = {"outx": 1, "inpkt": 2, "idle": 3, "tready": 4, "enb": 5, "fper": 6, "rst": 7, "drain": 8}
DEFAULT_KNOBS = dict(flag_lat=2, wm_rd=5, wm_wr=6, nbuf=2, sw_min=16, sw_max=16, host_delay=400, glitch_p=0, adr_lat=2)
MAX_OPS = 80


def encode(tr):
    k = dict(DEFAULT_KNOBS, **tr.get("knobs", {}))
    out = bytearray(b"GPF1")
    out += struct.pack("<III", tr.get("fhalf", 5000), tr.get("seed", 1) & 0xFFFFFFFF, tr.get("flags", 0))
    out += struct.pack("<BBBBBBHBBH", k["flag_lat"], k["wm_rd"], k["wm_wr"], k["nbuf"], k["sw_min"], k["sw_max"],
                       k["host_delay"] & 0xFFFF, k["glitch_p"], k["adr_lat"], 0)
    for op in tr["ops"]:
        c = op[0]; out.append(OPC[c])
        if c in ("outx", "inpkt"):
            ws = [w & 0xFFFFFFFF for w in op[3][:20000]]
            out += struct.pack("<BBH", op[1] & 1, op[2] & 255, len(ws)) + struct.pack("<%dI" % len(ws), *ws)
        elif c in ("idle", "enb", "fper"):
            out += struct.pack("<I", op[1] & 0xFFFFFFFF)
        elif c == "tready":
            out += struct.pack("<BB", op[1] & 1, op[2] & 255)
        elif c == "rst":
            out += struct.pack("<BH", op[1] & 3, op[2] & 0xFFFF)
    return bytes(out)


def chdr(nwords, tag, seq=0, extra_bytes=0):
    """A CHDR-shaped packet of nwords words: word 0 = {seq, length in bytes}, then tagged words."""
    nb = 4 * nwords - extra_bytes
    return [((seq & 0xFFF) << 16) | (nb & 0xFFFF)] + [((tag & 0xFF) << 24) | ((seq & 0xFFF) << 12) | i for i in range(1, nwords)]


def seeds():
    """The directed scenarios; with MEGAGW_FUZZ_OOC=1 in the environment every seed allows the out-of-contract knobs
    (flag latency 3, small watermarks, READY glitches): a margin study, its findings prefixed ooc_."""
    import os
    ooc = os.environ.get("MEGAGW_FUZZ_OOC") == "1"
    rng = random.Random(3)
    S = {}

    def T(name, ops, knobs=None, fhalf=5000, flags=0):
        S[name] = {"fhalf": fhalf, "seed": rng.getrandbits(31), "flags": flags | int(ooc), "knobs": dict(knobs or {}), "ops": ops}

    sizes = [1, 2, 3, 255, 256, 257, 4095, 4096]
    T("in_sizes", [["inpkt", 0, 0, chdr(n, 1, i)] for i, n in enumerate(sizes)] +
      [["inpkt", 1, 0, chdr(n, 3, i)] for i, n in enumerate(sizes)] + [["drain"]])
    T("out_sizes", [["outx", 0, 1, chdr(n, 0, i)] for i, n in enumerate(sizes)] +
      [["outx", 1, 1, chdr(n, 2, i)] for i, n in enumerate(sizes[:6])] + [["drain"]])
    T("out_three_in_one", [["outx", 0, 1, chdr(3, 0, 1) + chdr(5, 0, 2) + chdr(1, 0, 3)], ["drain"]])
    T("out_bad_header", [["outx", 0, 1, [0x00000000] + list(range(10))], ["outx", 0, 1, chdr(4, 0, 9)],
                         ["outx", 1, 1, [0x0000FFFF, 1, 2]], ["outx", 1, 1, chdr(2, 2, 3)], ["drain"]])
    T("out_held_1k", [["outx", 0, 1, chdr(256, 0, 1)], ["idle", 3000], ["outx", 0, 1, chdr(10, 0, 2)], ["drain"]])
    T("out_straddle", [["outx", 0, 1, chdr(3000, 0, 1) + chdr(2000, 0, 2)], ["drain"]])
    T("all_threads_backpressure", [["tready", 0, 80], ["tready", 1, 40]] +
      [["inpkt", i % 2, 30, chdr(rng.choice([1, 7, 64, 300]), 1 + 2 * (i % 2), i)] for i in range(12)] +
      [["outx", i % 2, 1, chdr(rng.choice([1, 7, 64, 300]), 2 * (i % 2), i)] for i in range(12)] + [["drain"]])
    T("enb_toggle", [["inpkt", 0, 0, chdr(500, 1, 1)], ["outx", 0, 1, chdr(500, 0, 1)], ["idle", 300], ["enb", 7],
                     ["idle", 200], ["enb", 30], ["inpkt", 1, 0, chdr(33, 3, 2)], ["enb", 3], ["drain"]])
    T("odd_lengths", [["inpkt", 0, 0, chdr(5, 1, 1, extra_bytes=3)], ["inpkt", 0, 0, chdr(4, 1, 2)[:3]],
                      ["inpkt", 1, 0, chdr(9, 3, 3)], ["drain"]])
    T("slow_fifo_clock", [["inpkt", 0, 0, chdr(300, 1, 1)], ["outx", 1, 1, chdr(100, 2, 1)], ["drain"]], fhalf=16000)
    T("fast_fifo_clock", [["inpkt", 0, 0, chdr(300, 1, 1)], ["outx", 0, 1, chdr(1000, 0, 1)], ["drain"]], fhalf=2000)
    T("one_buffer_slow_host", [["inpkt", 0, 0, chdr(n, 1, i)] for i, n in enumerate([100, 3, 256, 600])] + [["drain"]],
      knobs=dict(nbuf=1, host_delay=3000))
    T("tssd_range", [["outx", 0, 1, chdr(40, 0, i)] for i in range(10)] + [["inpkt", 0, 0, chdr(40, 1, i)] for i in range(10)]
      + [["drain"]], knobs=dict(sw_min=2, sw_max=68))
    return S


def _words(rng, n, tag):
    return chdr(n, tag, rng.randrange(4096))


def rand_op(rng):
    k = rng.random()
    n = rng.choice([1, 2, 3, 4, 5, 6, 7, 8, 63, 64, 65, 127, 128, 129, 255, 256, 257, 511, 512, 1023, 1024, 2047,
                    2048, 4093, 4094, 4095, 4096, 4097])
    if k < 0.3:
        w = _words(rng, n, 0)
        if rng.random() < 0.3:                        # several packets in one transfer
            w = w + _words(rng, rng.choice([1, 2, 3, 250]), 0)
        if rng.random() < 0.08: w[0] = rng.choice([0, 0xFFFF, 0x4004 << 2, rng.getrandbits(32)])   # bad / odd header
        return ["outx", rng.randrange(2), int(rng.random() < 0.9), w]
    if k < 0.6:
        w = _words(rng, min(n, rng.choice([n, 600])), 1)
        if rng.random() < 0.15:                       # header disagrees with the packet length
            w[0] = (w[0] & 0xFFFF0000) | rng.randrange(65536)
        return ["inpkt", rng.randrange(2), rng.choice([0, 0, 30, 200]), w]
    if k < 0.72: return ["idle", rng.choice([1, 10, 100, 1000, 10000])]
    if k < 0.8: return ["tready", rng.randrange(2), rng.choice([0, 10, 128, 255])]
    if k < 0.87: return ["enb", rng.choice([1, 2, 5, 40, 300])]
    if k < 0.92: return ["fper", rng.choice([1500, 2000, 3333, 5000, 5001, 8000, 16000, 40000])]
    if k < 0.94: return ["rst", rng.randrange(1, 4), rng.choice([2, 10])]
    return ["drain"]


def mutate(tr, rng, pool=()):
    tr = json.loads(json.dumps(tr))
    ops = tr["ops"]
    for _ in range(rng.choice([1, 1, 2, 3, 5])):
        k = rng.random()
        if k < 0.3 or not ops:
            ops.insert(rng.randrange(len(ops) + 1), rand_op(rng))
        elif k < 0.4:
            i = rng.randrange(len(ops)); del ops[i:i + rng.choice([1, 1, 2])]
        elif k < 0.47:
            i = rng.randrange(len(ops)); ops[i:i] = json.loads(json.dumps(ops[i:i + 1])) * rng.choice([1, 3])
        elif k < 0.52 and len(ops) > 1:
            i, j = rng.randrange(len(ops)), rng.randrange(len(ops)); ops[i], ops[j] = ops[j], ops[i]
        elif k < 0.68:
            cand = [i for i, o in enumerate(ops) if o[0] in ("outx", "inpkt")]
            if cand:
                o = ops[rng.choice(cand)]; w = o[3]
                r = rng.random()
                if r < 0.3 and len(w) > 1: del w[rng.randrange(1, len(w)):]
                elif r < 0.5: w.extend(rng.getrandbits(32) for _ in range(rng.choice([1, 2, 255, 256])))
                elif r < 0.7: w[0] = (w[0] & 0xFFFF0000) | rng.choice([0, 1, 4, 5, 1020, 1024, 1028, 16384, 16388, rng.randrange(65536)])
                elif r < 0.85: o[2] = rng.choice([0, 1, 30, 200]) if o[0] == "inpkt" else int(not o[2])
                else: o[1] ^= 1
        elif k < 0.85:
            kn = tr.setdefault("knobs", {})
            r = rng.random()
            if r < 0.3: kn["sw_min"] = rng.randrange(2, 69); kn["sw_max"] = rng.randrange(kn["sw_min"], 69)
            elif r < 0.5: kn["nbuf"] = rng.randrange(1, 5)
            elif r < 0.65: kn["host_delay"] = rng.choice([0, 1, 50, 400, 2000, 10000])
            elif tr.get("flags", 0) & 1:              # out of contract only when the trace allows it
                kk = rng.choice(["flag_lat", "wm_rd", "wm_wr", "glitch_p", "adr_lat"])
                kn[kk] = {"flag_lat": rng.choice([2, 3]), "wm_rd": rng.randrange(2, 9), "wm_wr": rng.randrange(2, 9),
                          "glitch_p": rng.choice([0, 1, 4, 20]), "adr_lat": rng.choice([2, 3])}[kk]
        elif k < 0.92 and pool:
            other = rng.choice(pool)["ops"]
            if other:
                i = rng.randrange(len(other)); ops[rng.randrange(len(ops) + 1):0] = json.loads(json.dumps(other[i:i + 3]))
        else:
            tr["fhalf"] = rng.choice([1500, 2000, 3000, 4999, 5000, 5001, 7000, 10000, 20000, 40000])
        if rng.random() < 0.3: tr["seed"] = rng.getrandbits(31)
    del ops[MAX_OPS:]
    tot = sum(len(o[3]) for o in ops if o[0] in ("outx", "inpkt"))
    while tot > 60000 and ops:
        big = max(range(len(ops)), key=lambda i: len(ops[i][3]) if ops[i][0] in ("outx", "inpkt") else 0)
        tot -= len(ops[big][3]) // 2; ops[big][3] = ops[big][3][:max(1, len(ops[big][3]) // 2)]
    for o in ops:
        if o[0] == "idle": o[1] = min(o[1], 100000)
    return tr


def save(tr, path):
    with open(path, "w") as f:
        json.dump(tr, f)


def load(path):
    """A trace, or the trace inside a repro/ record ({"target", "signature", "trace", ...})."""
    with open(path) as f:
        tr = json.load(f)
    return tr["trace"] if "trace" in tr and "ops" not in tr else tr
