"""ev.py for kp_replay --fields (720 x 242 field pictures): pass --fields among the extra arguments.
Same yardstick as ev.py with EV_FIELD=0 on the default 720 x 484 output; only W, H and the row step of colour() differ.

録った IQ を kp_replay で絵に戻し、同じ物差しで数える（試しのスクリプト）。

使い方: ev.py <kp_replay の場所> <結果の JSON> [kp_replay に足す引数...]
  環境変数 EV_ONLY=名前の一部,... で条件を絞る。EV_HALVES=1 で前半と後半に分けて数える（ばらつきの幅）。
"""

import glob
import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

ROOT = "/Volumes/ext/fpvbot_data/sessions"
W, H = 720, 242  # kp_replay --fields: a field a picture (NTSC)
SKIP = 90  # 最初の 1.5 秒（取り込みと落ち着くまで）は数えない
NOISE_ONLY = ("234049", "234201", "234216", "234227", "234237")  # 電波が入っていない記録


def box(a, r):
    """(2r+1) 角の平均。端は縮めずに 0 詰め。"""
    k = 2 * r + 1
    c = np.cumsum(np.cumsum(np.pad(a, ((r + 1, r), (r + 1, r))), axis=0), axis=1)
    return (c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]) / (k * k)


def corners(ref, count=60, spacing=14, margin=16):
    gy, gx = np.gradient(ref)
    a, b, c = box(gx * gx, 3), box(gy * gy, 3), box(gx * gy, 3)
    harris = a * b - c * c - 0.05 * (a + b) ** 2
    harris[:margin] = harris[-margin:] = 0
    harris[:, :margin] = harris[:, -margin:] = 0
    out = []
    work = harris.copy()
    floor = work.max() * 0.02
    while len(out) < count:
        y, x = np.unravel_index(np.argmax(work), work.shape)
        if work[y, x] <= floor:
            break
        out.append((y, x))
        work[max(0, y - spacing) : y + spacing + 1, max(0, x - spacing) : x + spacing + 1] = 0
    return out


def jitter(frames):
    """同じ場（1 枚おき）の平均を基準に、角ごとの位置の揺れ（px の標準偏差）と、行ごとの横ずれを出す。"""
    res = {"corner_x": [], "corner_y": [], "row": [], "noise_t": [], "corners": 0}
    for parity in (0, 1):
        f = frames[parity::2].astype(np.float32)
        if len(f) < 20:
            continue
        ref = f.mean(axis=0)
        gy, gx = np.gradient(ref)
        pts = corners(ref)
        res["corners"] += len(pts)
        r = 6
        for y, x in pts:
            sl = (slice(y - r, y + r + 1), slice(x - r, x + r + 1))
            ix, iy = gx[sl].ravel(), gy[sl].ravel()
            g = np.array([[ix @ ix, ix @ iy], [ix @ iy, iy @ iy]])
            if np.linalg.cond(g) > 1e4:
                continue
            it = (f[:, sl[0], sl[1]] - ref[sl]).reshape(len(f), -1)
            d = -np.linalg.solve(g, np.stack([it @ ix, it @ iy]))  # [2, frames]
            res["corner_x"].append(float(d[0].std()))
            res["corner_y"].append(float(d[1].std()))
        # 行の横ずれ: 行ごとに 1 次元で合わせ、絵全体の動きと、ゆっくりした変化（上下 8 行の中央値）を引く
        den = (gx * gx).sum(axis=1)
        ok = den > np.percentile(den, 40)
        dx = -((f - ref) * gx).sum(axis=2) / np.maximum(den, 1e-6)  # [frames, rows]
        dx = dx[:, ok]
        k = 8
        pad = np.pad(dx, ((0, 0), (k, k)), mode="edge")
        local = np.median(np.stack([pad[:, i : i + dx.shape[1]] for i in range(2 * k + 1)]), axis=0)
        res["row"].append(float((dx - local).std()))
        res["noise_t"].append(float(np.abs(f[1:] - f[:-1]).mean()))
    med = lambda v: round(float(np.median(v)), 4) if v else None  # noqa: E731
    return {
        "corner_x_px": med(res["corner_x"]), "corner_y_px": med(res["corner_y"]),
        "row_shift_px": med(res["row"]), "noise_t": med(res["noise_t"]), "corners": res["corners"],
    }


def colour(rgb):
    """色の安定。色差 2 本（R-G、B-G）を 4 画素おきに取り、同じ場（2 枚前）と比べる。

    colour_noise: 色差の時間方向のゆらぎ（全体）。false_colour: 本来は無彩色の場所（平均の色差が小さい下位半分）に
    毎枚のっている色差の大きさ（色のにじみ）。colour_snr: 色のついた場所（上位 5 %）の色差の大きさ / そこのゆらぎ。
    """
    c = rgb[:, ::2, ::4, :3].astype(np.float32)  # field rows 0, 2, ..: the frame rows 0, 4, .. that ev.py reads
    ch = np.stack([c[..., 0] - c[..., 1], c[..., 2] - c[..., 1]], axis=-1)  # [t, y, x, 2]
    res = {"colour_noise": [], "false_colour": [], "colour_snr": []}
    for parity in (0, 1):
        f = ch[parity::2]
        mean = f.mean(axis=0)
        mag = np.linalg.norm(mean, axis=-1)
        sd = np.sqrt(((f - mean) ** 2).sum(axis=-1).mean(axis=0))
        grey, vivid = mag <= np.percentile(mag, 50), mag >= np.percentile(mag, 95)
        res["colour_noise"].append(float(sd.mean()))
        res["false_colour"].append(float(np.linalg.norm(f, axis=-1)[:, grey].mean()))
        res["colour_snr"].append(float(mag[vivid].mean() / sd[vivid].mean()))
    return {k: round(float(np.mean(v)), 3) for k, v in res.items()}


def run(kp, session, extra):
    raw = f"{session}/raw"
    argv = [kp, f"{raw}/iq.cs16", "--b", f"{raw}/iq-b.cs16", "--frames", *extra]
    if os.environ.get("EV_ANT") == "a":  # アンテナ A だけ（比較用）
        argv = [kp, f"{raw}/iq.cs16", "--frames", *extra]
    p = subprocess.run(argv, capture_output=True, cwd=os.path.dirname(os.path.dirname(os.path.dirname(kp))))
    frames = np.frombuffer(p.stdout, dtype=np.uint8)
    n = len(frames) // (W * H * 4)
    done = [line for line in p.stderr.decode(errors="replace").splitlines() if line.startswith("done:")]
    stats = {}
    if done:
        for key, pat in (("losses", r"losses (\d+)"), ("rephases", r"re-phases (\d+)"), ("level_jumps", r"level jumps (\d+)"),
                         ("coasted", r"fields coasted (\d+)"), ("holds", r"holds (\d+)"), ("locked_pct", r"lines locked ([\d.]+)%")):
            m = re.search(pat, done[0])
            stats[key] = float(m.group(1)) if m else None
    out = {"frames": n, **stats}
    if n > SKIP + 60:
        rgb = frames[: n * W * H * 4].reshape(n, H, W, 4)[SKIP:]
        luma = (rgb[..., 0].astype(np.uint16) * 77 + rgb[..., 1].astype(np.uint16) * 150 + rgb[..., 2].astype(np.uint16) * 29) >> 8
        luma = luma.astype(np.uint8)
        out.update(colour(rgb))
        out["rows_doubled"] = bool((rgb[0, 0:-1:2] == rgb[0, 1::2]).mean() > 0.99)
        if os.environ.get("EV_HALVES"):
            h = len(luma) // 2
            out["halves"] = [jitter(luma[:h]), jitter(luma[h:])]
        out.update(jitter(luma))
    return out


def main():
    kp, dest, extra = sys.argv[1], sys.argv[2], sys.argv[3:]
    only = [s for s in os.environ.get("EV_ONLY", "").split(",") if s]
    sessions = [s for s in sorted(glob.glob(f"{ROOT}/*analog-iq-*"))
                if not any(t in os.path.basename(s) for t in NOISE_ONLY) and (not only or any(o in s for o in only))]
    with ThreadPoolExecutor(3) as pool:
        results = list(pool.map(lambda s: run(kp, s, extra), sessions))
    table = {os.path.basename(s)[30:-5]: r for s, r in zip(sessions, results)}
    json.dump({"kp_replay": kp, "extra": extra, "results": table}, open(dest, "w"), indent=1)
    for name, r in table.items():
        print(f"{name:16s} frames {r['frames']:5d} lock {r.get('locked_pct')} loss {r.get('losses'):.0f} reph {r.get('rephases'):.0f} "
              f"jump {r.get('level_jumps'):.0f} hold {r.get('holds'):.0f} | noise_t {r.get('noise_t')} row {r.get('row_shift_px')} "
              f"corner x {r.get('corner_x_px')} y {r.get('corner_y_px')} (n {r.get('corners')}) | colour noise {r.get('colour_noise')} false {r.get('false_colour')} snr {r.get('colour_snr')} dbl {r.get('rows_doubled')}"
              + (f" | halves x {[h['corner_x_px'] for h in r['halves']]} noise {[h['noise_t'] for h in r['halves']]}" if "halves" in r else ""))


main()
