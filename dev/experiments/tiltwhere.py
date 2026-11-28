"""Offline: where and when each robot first goes over 11 deg, what it was
doing, and distance to the nearest flyover estimate / true victim.
usage: tiltwhere.py <glob-of-run-dirs>"""
import glob, json, math, os, re, sys
TEL = re.compile(r"\[(robot\d)\] t=\s*([\d.]+) (\w+)\s+pos=\(\s*([-\d.]+),\s*([-\d.]+)\) wp(\d+)\s*=\(\s*([-\d.]+),\s*([-\d.]+)\).*tilt=(\d+)")
for pat in sys.argv[1:]:
    for d in sorted(glob.glob(pat)):
        for tee in sorted(glob.glob(os.path.join(d, "*_tee"))):
            try:
                s = json.load(open(tee[:-4] + "_supervisor.json"))
                vs = [(k, v["position"][0], v["position"][1]) for k, v in s["victims"].items()]
            except Exception:
                vs = []
            for lf in sorted(glob.glob(os.path.join(tee, "proposed_solution_*.log"))):
                rows = [m.groups() for m in map(TEL.search, open(lf, encoding="utf-8", errors="replace")) if m]
                if not rows:
                    continue
                rid = rows[0][0]
                tilted = sum(0.5 for r in rows if int(r[8]) >= 11)
                ev, prev = [], False
                for r in rows:
                    hi = int(r[8]) >= 11
                    if hi and not prev:
                        x, y = float(r[3]), float(r[4])
                        wx, wy = float(r[6]), float(r[7])
                        dv = min((math.hypot(x - a, y - b), k) for k, a, b in vs) if vs else (float("nan"), "?")
                        ev.append(f"t{float(r[1]):.0f} {r[2]} ({x:.1f},{y:.1f}) wp{r[5]} d_wp {math.hypot(x-wx,y-wy):.1f} d_vic {dv[0]:.1f}({dv[1][-1]})")
                    prev = hi
                if tilted >= 5:
                    print(f"{os.path.basename(d)} {rid} tilted {tilted:.0f}s: " + " | ".join(ev[:4]))
