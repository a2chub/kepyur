"""Filter sweep harness: same yardstick as ev.py (its functions are loaded unchanged), plus filter stats and sharpness.
usage: sweep.py <cache.json> <conds: comma list or 'all' or 'static'> <cnr list or '-'> -- cfgname=flags ; cfgname=flags ...
"""
import glob, json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np

src = open("/tmp/scratchpad/ev.py").read()
src = src[: src.rindex("\nmain()")]
exec(src)  # box, corners, jitter, ROOT, W, H, SKIP, NOISE_ONLY

KP = "~/repos/kepyur-aq-filter/build/desktop/kp_replay"
REF = {}

def sharp(luma):
    out = []
    for parity in (0, 1):
        ref = luma[parity::2].astype(np.float32).mean(axis=0)
        gy, gx = np.gradient(ref)
        out.append((float(np.abs(gx).mean()), float(np.hypot(gx, gy).mean()), ref))
    return out

def run1(session, extra):
    raw = f"{session}/raw"
    argv = [KP, f"{raw}/iq.cs16", "--b", f"{raw}/iq-b.cs16", "--frames", *extra]
    p = subprocess.run(argv, capture_output=True)
    frames = np.frombuffer(p.stdout, dtype=np.uint8)
    n = len(frames) // (W * H * 4)
    err = p.stderr.decode(errors="replace").splitlines()
    done = [l for l in err if l.startswith("done:")]
    filt = [l for l in err if l.startswith("filter:")]
    out = {"frames": n}
    if done:
        for key, pat in (("losses", r"losses (\d+)"), ("rephases", r"re-phases (\d+)"), ("level_jumps", r"level jumps (\d+)"),
                         ("coasted", r"fields coasted (\d+)"), ("holds", r"holds (\d+)"), ("locked_pct", r"lines locked ([\d.]+)%"),
                         ("filter_changes", r"filter changes (\d+)")):
            m = re.search(pat, done[0]); out[key] = float(m.group(1)) if m else None
    if filt:
        out["snr"] = float(re.search(r"mean sync snr ([\d.]+)", filt[0]).group(1))
        out["widths"] = {a: float(b) for a, b in re.findall(r"(\d+) MHz (\d+)%", filt[0])}
    if n > SKIP + 60:
        rgb = frames[: n * W * H * 4].reshape(n, H, W, 4)[SKIP:]
        luma = ((rgb[..., 0].astype(np.uint16) * 77 + rgb[..., 1].astype(np.uint16) * 150 + rgb[..., 2].astype(np.uint16) * 29) >> 8).astype(np.uint8)
        del rgb, frames
        out.update(jitter(luma))
        sh = sharp(luma)
        out["sharp_x"] = round(float(np.mean([s[0] for s in sh])), 4)
        out["sharp"] = round(float(np.mean([s[1] for s in sh])), 4)
        out["_refs"] = [s[2] for s in sh]
        out["_luma"] = luma
    return out

def main():
    cache_path, conds, cnrs = sys.argv[1], sys.argv[2], sys.argv[3]
    cfgs = [c.strip() for c in " ".join(sys.argv[5:]).split(";") if c.strip()]
    cfgs = [(c.split("=", 1)[0], c.split("=", 1)[1].split()) for c in cfgs]
    cache = json.load(open(cache_path)) if os.path.exists(cache_path) else {}
    sessions = [s for s in sorted(glob.glob(f"{ROOT}/*analog-iq-*")) if not any(t in os.path.basename(s) for t in NOISE_ONLY)]
    name = lambda s: os.path.basename(s)[30:-5]
    if conds == "static": sessions = [s for s in sessions if "walk" not in s]
    elif conds == "walk": sessions = [s for s in sessions if "walk" in s]
    elif conds != "all": sessions = [s for s in sessions if name(s) in conds.split(",")]
    jobs = []
    for s in sessions:
        for cnr in ([None] if cnrs == "-" else [float(c) for c in cnrs.split(",")]):
            for cn, fl in cfgs:
                key = f"{name(s)}{'' if cnr is None else '@%g' % cnr}|{cn}"
                if key not in cache: jobs.append((key, s, fl + ([] if cnr is None else ["--cnr", str(cnr)])))
    def work(j):
        key, s, fl = j
        r = run1(s, fl)
        luma = r.pop("_luma", None); r.pop("_refs", None)
        # error against the clean picture of the same recording (only meaningful with --cnr): rms of frame - clean mean
        if "@" in key and luma is not None:
            base = name(s)
            if base not in REF:
                rr = run1(s, ["--filter-mhz", "0"]); REF[base] = rr["_refs"]
            e = [float(np.sqrt(((luma[p::2].astype(np.float32) - REF[base][p]) ** 2).mean())) for p in (0, 1)]
            r["err_clean"] = round(float(np.mean(e)), 3)
        r["flags"] = fl
        print(key, {k: v for k, v in r.items() if k in ("locked_pct", "snr", "widths", "filter_changes", "noise_t", "row_shift_px", "corner_x_px", "sharp_x", "err_clean")}, flush=True)
        return key, r
    with ThreadPoolExecutor(int(os.environ.get("J", "3"))) as pool:
        for key, r in pool.map(work, jobs):
            cache[key] = r
            json.dump(cache, open(cache_path, "w"), indent=1)

main()
