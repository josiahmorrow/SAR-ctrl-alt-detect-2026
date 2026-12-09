"""Offline: what is the robot DOING while it fails to reach a flyover target?
usage: navstate.py <exp> [seed_max]
Per target (video waypoints that end in a timeout), over the telemetry rows
logged while that waypoint was current: share of time tilted >= 11 deg,
share in HOME / SCAN, share nearly stationary (< 0.05 m per 0.5 s row),
distance travelled, and Trapped (wall-follow) events."""
import collections, glob, math, os, re, sys
R = os.path.join(os.path.expanduser("~"), "projects", "sar", "sar-env", "controllers",
                 "proposed_solution", "dev", "eval", "runs")
e = sys.argv[1]
smax = int(sys.argv[2]) if len(sys.argv) > 2 else 12
TEL = re.compile(r"\[robot\d\] t=\s*([\d.]+) (\w+)\s+pos=\(\s*([-\d.]+),\s*([-\d.]+)\) wp\d+\s*=\(\s*([-\d.]+),\s*([-\d.]+)\).*tilt=(\d+)")
TO = re.compile(r"Waypoint \(([-\d.]+),([-\d.]+)\) timeout")
for W in "SML":
    agg = collections.defaultdict(list)
    for k in range(smax):
        for lf in glob.glob(os.path.join(R, f"{e}_{W}{k}", "*_tee", "proposed_solution_*.log")):
            rows = collections.defaultdict(list)
            timed = set()
            for line in open(lf, encoding="utf-8", errors="replace"):
                m = TEL.search(line)
                if m:
                    rows[(m.group(5), m.group(6))].append(
                        (m.group(2), float(m.group(3)), float(m.group(4)), int(m.group(7))))
                    continue
                t = TO.search(line)
                if t:
                    timed.add((t.group(1), t.group(2)))
            for key, rs in rows.items():
                kk = (f"{float(key[0]):.1f}", f"{float(key[1]):.1f}")
                if kk not in timed or len(rs) < 20:
                    continue
                n = len(rs)
                tilt = sum(r[3] >= 11 for r in rs) / n
                home = sum(r[0] == "HOME" for r in rs) / n
                scan = sum(r[0] == "SCAN" for r in rs) / n
                steps = [math.hypot(rs[i][1] - rs[i-1][1], rs[i][2] - rs[i-1][2]) for i in range(1, n)]
                still = sum(s < 0.05 for s in steps) / max(len(steps), 1)
                agg[kk].append((n * 0.5, tilt, home, scan, still, sum(steps)))
    print(W)
    for kk, v in sorted(agg.items(), key=lambda a: -len(a[1]))[:4]:
        med = lambda i: sorted(x[i] for x in v)[len(v) // 2]
        print(f"   target ({kk[0]},{kk[1]}) x{len(v)}: median {med(0):.0f} s on it; tilted {100*med(1):.0f}% "
              f"(runs >50% tilted: {sum(x[1] > 0.5 for x in v)}); HOME {100*med(2):.0f}%, SCAN {100*med(3):.0f}%; "
              f"stationary {100*med(4):.0f}%; travelled {med(5):.1f} m")
