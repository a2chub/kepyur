import glob, os, json, sys
import numpy as np
ROOT = "/Volumes/ext/fpvbot_data/sessions"
out = {}
for s in sorted(glob.glob(f"{ROOT}/*analog-iq-*")):
    name = os.path.basename(s)[30:-5] + "@" + os.path.basename(s)[9:15]
    r = {}
    for tag, f in (("a", "iq.cs16"), ("b", "iq-b.cs16")):
        p = f"{s}/raw/{f}"
        if not os.path.exists(p): continue
        n = os.path.getsize(p) // 4
        m = np.memmap(p, dtype=np.int16, mode="r")
        mid = (n // 2) * 2
        x = np.asarray(m[mid - 2000000: mid + 2000000]).astype(np.float64) / 16  # middle 0.1 s (2M samples)
        x = x.reshape(-1, 2)
        dc = x.mean(axis=0)
        rms = float(np.sqrt(((x - dc) ** 2).sum(axis=1).mean()))
        peak = float(np.abs(x).max())
        p999 = float(np.percentile(np.abs(x), 99.9))
        clip = float((np.abs(x) >= 1080).mean())
        # per 10 ms rms over the whole file, subsampled
        w = np.asarray(m[: (n // 200000) * 400000]).reshape(-1, 200000, 2)[:, ::16].astype(np.float32) / 16
        rr = np.sqrt((w ** 2).sum(axis=2).mean(axis=1))
        r[tag] = dict(rms=round(rms, 1), peak=peak, p999=p999, clip_frac=round(clip, 5), secs=round(n / 20e6, 2),
                      rms10ms_min=round(float(rr.min()), 1), rms10ms_max=round(float(rr.max()), 1))
    out[name] = r
    print(name, " ".join(f"{t}: rms {v['rms']} peak {v['peak']:.0f} p99.9 {v['p999']:.0f} clip {v['clip_frac']} 10ms[{v['rms10ms_min']}..{v['rms10ms_max']}] {v['secs']}s" for t, v in r.items()), flush=True)
json.dump(out, open(sys.argv[1], "w"), indent=1)
