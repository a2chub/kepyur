import json, sys
d = json.load(open(sys.argv[1])); metrics = sys.argv[2].split(","); 
conds = []; cfgs = []
for k in d:
    c, f = k.split("|")
    if c not in conds: conds.append(c)
    if f not in cfgs: cfgs.append(f)
if len(sys.argv) > 3: cfgs = sys.argv[3].split(",")
for m in metrics:
    print(f"## {m}"); print("cond".ljust(18) + "snr0  " + "".join(f.rjust(8) for f in cfgs))
    for c in conds:
        row = [d.get(f"{c}|{f}", {}).get(m) for f in cfgs]
        vals = [v for v in row if isinstance(v, (int, float))]
        best = min(vals) if vals else None
        s0 = d.get(f"{c}|w0", {}).get("snr", 0)
        print(c.ljust(18) + f"{s0:5.1f} " + "".join((("%.4g" % v) + ("*" if v == best and m not in ("locked_pct","sharp_x","sharp","snr") else "")).rjust(8) if v is not None else "       -" for v in row))
