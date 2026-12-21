# SPDX-License-Identifier: MIT
"""RFUZZ-style coverage-guided fuzzing driver for FlatSlaveFifo32 against a C++ FX3 model. README.md has the method.

    python fuzz/fuzz.py --minutes 30 --jobs 8                       # fuzz, then minimise and report
    python fuzz/fuzz.py --replay repro/g2_in_beat_at_reset_release.json -v
    python fuzz/fuzz.py --coverage                                  # seeds vs corpus coverage table
"""
import argparse, collections, hashlib, json, multiprocessing as mp, os, random, re, shutil, subprocess, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build as B      # noqa: E402
import traces as T     # noqa: E402


def target_mod(target):
    return T.encode, T.seeds, T.mutate, getattr(T, "describe", None)


class Harness:
    def __init__(self, exe, tmpdir):
        self.p = subprocess.Popen([str(exe), "serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.tmp = Path(tmpdir); self.tmp.mkdir(parents=True, exist_ok=True)
        self.n = 0

    def run(self, data, cov=None):
        path = self.tmp / ("t%d.bin" % (self.n % 4)); self.n += 1
        path.write_bytes(data)
        self.p.stdin.write("RUN %s%s\n" % (path, (" " + str(cov)) if cov else ""))
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            return {"verdict": "CRASH", "newp": 0, "newb": 0, "cycles": 0, "points": 0, "find": ["harness_crash: no reply"]}
        return parse_res(line)

    def close(self):
        try:
            self.p.stdin.close(); self.p.wait(5)
        except Exception:
            self.p.kill()


def parse_res(line):
    parts = line.rstrip("\n").split(" | ")
    f = parts[0].split()
    r = {"verdict": f[1], "newp": int(f[2]), "newb": int(f[3]), "cycles": int(f[4]), "points": int(f[5]),
         "find": parts[1:]}
    return r


def signature(find):
    kinds = sorted({x.split(":", 1)[0].strip() for x in find})
    return "+".join(kinds) if kinds else ""


def sig_dir(root, sig):
    return root / (re.sub(r"[^A-Za-z0-9_+]", "_", sig)[:80] + "-" + hashlib.sha1(sig.encode()).hexdigest()[:6])


# --------------------------------------------------------------------------------------------------- worker
def worker(wid, target, exe, corpus, findings, deadline, seed, stats_q):
    enc, seeds, mutate = target_mod(target)[:3]
    rng = random.Random(seed)
    h = Harness(exe, B.BUILD / target / "tmp" / ("w%d" % wid))
    queue = []          # [(name, trace, score)]
    seen_files = set()
    fsigs = {}
    execs = 0; t_sync = 0; last_stat = time.time(); cov_points = 0

    def consider(name, tr, res, save_new):
        nonlocal cov_points
        cov_points = max(cov_points, res["points"])
        if res["verdict"] in ("FAIL", "CRASH"):
            sig = signature(res["find"])
            d = sig_dir(findings, sig)
            if sig not in fsigs:
                fsigs[sig] = 0
                d.mkdir(parents=True, exist_ok=True)
                p = d / ("w%d-%d.json" % (wid, execs))
                if not any(d.glob("*.json")) or len(list(d.glob("w*.json"))) < 3:
                    T.save(tr, p); (d / (p.stem + ".txt")).write_text("\n".join(res["find"]) + "\n")
            fsigs[sig] += 1
        if res["newp"] or res["newb"]:
            score = 1 + 4 * res["newp"] + res["newb"]
            queue.append([name, tr, score])
            if save_new:
                T.save(tr, corpus / ("w%d-%06d-p%d.json" % (wid, execs, res["newp"])))
                seen_files.add("w%d-%06d-p%d.json" % (wid, execs, res["newp"]))

    # seeds first, then whatever is already in the corpus
    for n, tr in seeds().items():
        consider(n, tr, h.run(enc(tr)), save_new=False); execs += 1
        if not any(q[0] == n for q in queue): queue.append([n, tr, 1])
    while time.time() < deadline:
        if time.time() - t_sync > 60:
            t_sync = time.time()
            for p in sorted(corpus.glob("*.json")):
                if p.name in seen_files: continue
                seen_files.add(p.name)
                try:
                    tr = T.load(p)
                except Exception:
                    continue
                consider(p.name, tr, h.run(enc(tr)), save_new=False); execs += 1
        # pick a parent: favour high-score and recent entries
        if rng.random() < 0.5:
            parent = queue[-1 - min(len(queue) - 1, int(rng.expovariate(1 / 20)))]
        else:
            parent = max(rng.sample(queue, min(4, len(queue))), key=lambda q: q[2])
        pool = [q[1] for q in rng.sample(queue, min(8, len(queue)))]
        child = mutate(parent[1], rng, pool)
        res = h.run(enc(child)); execs += 1
        consider("w%d-%d" % (wid, execs), child, res, save_new=True)
        if time.time() - last_stat > 20:
            last_stat = time.time()
            stats_q.put((wid, execs, len(queue), cov_points, dict(fsigs)))
    stats_q.put((wid, execs, len(queue), cov_points, dict(fsigs)))
    h.close()


# --------------------------------------------------------------------------------------------------- minimise
def minimise(target, exe, tr, sig, budget_s=240):
    """Delta debugging: keep the trace producing the same signature."""
    enc = target_mod(target)[0]
    h = Harness(exe, B.BUILD / target / "tmp" / "min")
    t_end = time.time() + budget_s
    runs = 0

    def same(t):
        nonlocal runs
        runs += 1
        r = h.run(enc(t))
        return signature(r["find"]) == sig, r

    ok, r0 = same(tr)
    if not ok:
        h.close(); return tr, r0, runs, False
    ops = list(tr["ops"])
    n = 2
    while len(ops) >= 2 and time.time() < t_end:
        chunk = max(1, len(ops) // n); removed = False
        for i in range(0, len(ops), chunk):
            cand = ops[:i] + ops[i + chunk:]
            if same(dict(tr, ops=cand))[0]:
                ops = cand; n = max(n - 1, 2); removed = True; break
        if not removed:
            if chunk == 1: break
            n = min(len(ops), n * 2)
    # shrink each op
    def shrink_op(i):
        nonlocal ops
        o = ops[i]
        cands = []
        if o[0] in ("idle", "rstop", "seam", "busrst", "radiorst") and isinstance(o[-1], int) and o[1] > 1:
            cands = [[o[0], o[1] // 2] + o[2:], [o[0], max(1, o[1] // 10)] + o[2:]]
        elif o[0] == "words" and len(o[1]) > 1:
            cands = [[o[0], o[1][:len(o[1]) // 2], o[2]], [o[0], o[1][len(o[1]) // 2:], o[2]], [o[0], o[1], 0]]
        elif o[0] in ("outx", "inpkt") and len(o[3]) > 1:
            cands = [o[:3] + [o[3][:max(1, len(o[3]) // 2)]], o[:3] + [o[3][:1]]]
        elif o[0] == "pkt":
            b = bytes.fromhex(o[1])
            cands = [[o[0], o[1], 0]] if o[2] else []
            if len(b) > 16:
                cands.append([o[0], b[:len(b) - 4 * max(1, (len(b) - 12) // 8)].hex(), o[2]])
        for c in cands:
            cand = ops[:i] + [c] + ops[i + 1:]
            if time.time() < t_end and same(dict(tr, ops=cand))[0]:
                ops = cand; return True
        return False
    progress = True
    while progress and time.time() < t_end:
        progress = False
        for i in range(len(ops)):
            if i < len(ops) and shrink_op(i): progress = True
    out = dict(tr, ops=ops)
    ok, r = same(out)
    h.close()
    return out, r, runs, ok


# --------------------------------------------------------------------------------------------------- coverage
def read_cov(path):
    """verilated coverage .dat -> {key: count}"""
    d = {}
    with open(path, "rb") as f:
        for line in f:
            if not line.startswith(b"C '"): continue
            k, _, c = line.rstrip().rpartition(b"' ")
            d[k[3:]] = d.get(k[3:], 0) + int(c)
    return d


def cov_classes(d):
    """-> {class: (hit, total)} where class is line or toggle (from the page field)"""
    out = collections.defaultdict(lambda: [0, 0])
    for k, c in d.items():
        fields = dict(x.split(b"\x02", 1) for x in k.split(b"\x01") if b"\x02" in x)
        page = fields.get(b"page", b"?").decode()
        cls = "toggle" if "toggle" in page else ("line" if "line" in page or "block" in page or "branch" in page else page)
        out[cls][1] += 1
        if c: out[cls][0] += 1
    return {k: tuple(v) for k, v in out.items()}


def coverage_of(target, exe, traces, tag):
    enc = target_mod(target)[0]
    h = Harness(exe, B.BUILD / target / "tmp" / ("cov-" + tag))
    total = {}
    cd = B.BUILD / target / "tmp" / ("cov-" + tag)
    for i, tr in enumerate(traces):
        p = cd / ("c%d.dat" % (i % 2))
        h.run(enc(tr), cov=p)
        for k, c in read_cov(p).items():
            total[k] = total.get(k, 0) + c
    h.close()
    return total


def unhit_report(total, n=60):
    names = []
    for k, c in total.items():
        if c: continue
        fields = dict(x.split(b"\x02", 1) for x in k.split(b"\x01") if b"\x02" in x)
        names.append((fields.get(b"page", b"").decode(), fields.get(b"o", b"").decode(), fields.get(b"h", b"").decode(),
                      fields.get(b"l", b"").decode()))
    return names


# --------------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--target", default="gpif", choices=list(B.TARGETS))
    ap.add_argument("--minutes", type=float, default=1.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--out", default=None, help="state dir (default build/fuzz/<target>)")
    ap.add_argument("--fresh", action="store_true", help="start with an empty corpus and findings dir")
    ap.add_argument("--replay", default=None)
    ap.add_argument("--log", default=None, help="with --replay: the harness's frame log")
    ap.add_argument("-v", action="store_true")
    ap.add_argument("--coverage", action="store_true", help="coverage of the seeds vs the corpus, no fuzzing")
    ap.add_argument("--no-minimise", action="store_true")
    ap.add_argument("--no-coverage", action="store_true", help="skip the coverage report at the end")
    ap.add_argument("--min-budget", type=float, default=180)
    ap.add_argument("--minimise", default=None, metavar="TRACE", help="minimise one trace (same signature), print it")
    a = ap.parse_args(argv)
    exe = B.build(a.target)
    root = Path(a.out) if a.out else B.BUILD / a.target
    corpus, findings = root / "corpus", root / "findings"
    enc, seeds = target_mod(a.target)[:2]
    if a.replay:
        tr = T.load(a.replay)
        p = root / "tmp" / "replay.bin"; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(enc(tr))
        cmd = [str(exe), "run", str(p)] + (["-v"] if a.v else []) + (["--log", a.log] if a.log else [])
        r = subprocess.run(cmd, capture_output=True, text=True)
        print(r.stdout.replace(" | ", "\n  "), end=""); return r.returncode
    if a.minimise:
        tr = T.load(a.minimise)
        p = root / "tmp" / "m0.bin"; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(enc(tr))
        r0 = parse_res(subprocess.run([str(exe), "run", str(p)], capture_output=True, text=True).stdout.strip())
        m, r, runs, ok = minimise(a.target, exe, tr, signature(r0["find"]), a.min_budget)
        out = Path(a.minimise).with_suffix(".min.json"); T.save(m, out)
        print("signature %s reproduces %s runs %d ops %d -> %d -> %s" % (signature(r0["find"]), ok, runs,
              len(tr["ops"]), len(m["ops"]), out))
        mod = target_mod(a.target)
        if len(mod) > 3 and mod[3]: print(mod[3](m))
        print("\n".join(r["find"])); return 0
    if a.coverage:
        report_coverage(a.target, exe, corpus, seeds); return 0
    if a.fresh:
        shutil.rmtree(corpus, ignore_errors=True); shutil.rmtree(findings, ignore_errors=True)
    corpus.mkdir(parents=True, exist_ok=True); findings.mkdir(parents=True, exist_ok=True)
    deadline = time.time() + a.minutes * 60
    base = a.seed if a.seed is not None else int(time.time())
    q = mp.Queue()
    procs = [mp.Process(target=worker, args=(w, a.target, exe, corpus, findings, deadline, base * 1000 + w, q))
             for w in range(a.jobs)]
    for p in procs: p.start()
    stats = {}
    t0 = time.time()
    while any(p.is_alive() for p in procs):
        try:
            wid, ex, ql, pts, fs = q.get(timeout=5)
            stats[wid] = (ex, ql, pts, fs)
            tot = sum(s[0] for s in stats.values())
            allf = collections.Counter()
            for s in stats.values(): allf.update(s[3])
            print("[fuzz %s] %4.0f s  execs %d (%.1f/s)  corpus %d  points %d  findings %s" % (
                a.target, time.time() - t0, tot, tot / max(1, time.time() - t0), len(list(corpus.glob("*.json"))),
                max(s[2] for s in stats.values()), dict(allf)), flush=True)
        except Exception:
            pass
    for p in procs: p.join()
    summary = {"target": a.target, "seconds": round(time.time() - t0), "jobs": a.jobs,
               "execs": sum(s[0] for s in stats.values()), "corpus": len(list(corpus.glob("*.json")))}
    # minimise one reproducer per signature
    sigs = {}
    for d in sorted(findings.iterdir()):
        if not d.is_dir(): continue
        files = sorted(d.glob("w*.json"))
        if not files: continue
        sig = signature((d / (files[0].stem + ".txt")).read_text().splitlines())
        sigs[sig] = d
        if a.no_minimise or (d / "min.json").exists(): continue
        tr = T.load(files[0])
        m, r, runs, ok = minimise(a.target, exe, tr, sig, a.min_budget)
        T.save(m, d / "min.json")
        (d / "min.txt").write_text("signature: %s\nreproduces: %s\nminimiser runs: %d\nops: %d -> %d\n%s\n" % (
            sig, ok, runs, len(tr["ops"]), len(m["ops"]), "\n".join(r["find"])))
        print("[fuzz] minimised %s: %d -> %d ops (%s)" % (d.name, len(tr["ops"]), len(m["ops"]), "ok" if ok else "lost"))
    summary["signatures"] = sorted(sigs)
    (root / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    if not a.no_coverage:
        report_coverage(a.target, exe, corpus, seeds)
    return 0


def report_coverage(target, exe, corpus, seeds):
    S = list(seeds().values())
    C = [T.load(p) for p in sorted(corpus.glob("*.json"))]
    cs = cov_classes(coverage_of(target, exe, S, "seeds"))
    tall = coverage_of(target, exe, S + C, "all")
    ca = cov_classes(tall)
    rows = []
    for cls in sorted(set(cs) | set(ca)):
        s, a_ = cs.get(cls, (0, 0)), ca.get(cls, (0, 0))
        rows.append("%-8s seeds %6d / %6d (%5.1f%%)   seeds+corpus %6d / %6d (%5.1f%%)" % (
            cls, s[0], s[1], 100 * s[0] / max(1, s[1]), a_[0], a_[1], 100 * a_[0] / max(1, a_[1])))
    text = "coverage, %s: %d seed traces, %d corpus traces\n" % (target, len(S), len(C)) + "\n".join(rows) + "\n"
    un = unhit_report(tall)
    lines = [u for u in un if "line" in u[0] or "block" in u[0] or "branch" in u[0]]
    text += "never-hit line/branch points (%d):\n" % len(lines) + "".join("  %s %s\n" % (u[1], u[3]) for u in lines[:80])
    tg = collections.Counter(u[1].split(":")[0] for u in un if "toggle" in u[0])
    text += "never-toggled signals (bits x directions), top 60:\n" + "".join("  %5d %s\n" % (n, s) for s, n in tg.most_common(60))
    out = B.BUILD / target / "coverage.txt"; out.write_text(text)
    print(text[:3000])


if __name__ == "__main__":
    sys.exit(main())
