"""Offline: navigation outcomes for flyover (video) waypoints, per world.
usage: navfail.py exp [seed_max]
For each run and robot: video waypoints assigned, how many ended in
'timeout - skipping', 'Trapped' events, and time of first arrival scan/report."""
import collections, glob, os, re, sys
R = os.path.join(os.path.expanduser("~"), "projects", "sar", "sar-env", "controllers",
                 "proposed_solution", "dev", "eval", "runs")
e = sys.argv[1]
smax = int(sys.argv[2]) if len(sys.argv) > 2 else 12
ASG = re.compile(r"Video waypoints assigned: (.*)")
for W in "SML":
    c = collections.Counter()
    skipped = collections.Counter()
    for k in range(smax):
        for lf in glob.glob(os.path.join(R, f"{e}_{W}{k}", "*_tee", "proposed_solution_*.log")):
            txt = open(lf, encoding="utf-8", errors="replace").read()
            m = ASG.search(txt)
            n = 0 if not m or "none" in m.group(1) else m.group(1).count("(")
            c["robots"] += 1
            c["video wps"] += n
            c["trapped events"] += txt.count("Trapped ")
            c["requeued"] += len(re.findall(r"timeout .{1,4} requeued", txt))
            for g in re.findall(r"Waypoint \(([-\d.]+),([-\d.]+)\) timeout .{1,4} skipping", txt):
                c["skipped"] += 1
                skipped[g] += 1
            c["reports"] += txt.count("Victim reported @")
            c["partner assists"] += txt.count("Partner assist: adopted")
    print(W, dict(c))
    print("   skipped waypoints:", dict(skipped.most_common(8)))
