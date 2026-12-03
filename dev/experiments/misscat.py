"""Tally missed.py output into loss categories per world.
usage: misscat.py <missed output file>
A never-near : no robot within 3 m (navigation / time)
B near-blind : a robot within 3 m, no vision candidate logged there
C in-radius  : a robot within 1.0 m WITH candidates, yet no true report (policy / gating)
D seen-far   : candidates logged, closest approach 1.0-3 m (did not close in)
For C and D the blocking reasons logged are counted."""
import collections, re, sys
L = re.compile(r"^(\w+?)_([SML])(\d+) (victim\d) .*?: (.*)$")
R = re.compile(r"robot\d min ([\d.]+)m@\d+s near3m \d+s cand (\d+)\s*([\w,\-]*)")
cat = collections.defaultdict(collections.Counter)
why = collections.defaultdict(collections.Counter)
per = collections.defaultdict(collections.Counter)
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    m = L.match(line.strip())
    if not m or int(m.group(3)) > 11:
        continue
    W = m.group(2)
    rs = [(float(a), int(b), c) for a, b, c in R.findall(m.group(5))]
    if not rs:
        continue
    dmin = min(r[0] for r in rs)
    seen = [r for r in rs if r[1] > 0]
    if dmin > 3.0:
        c = "A never-near"
    elif not seen:
        c = "B near-blind"
    elif min(r[0] for r in seen) <= 1.0:
        c = "C in-radius"
    else:
        c = "D seen-far"
    cat[W][c] += 1
    per[W][m.group(4) + " " + c[0]] += 1
    if c[0] in "CD":
        for r in seen:
            for t in r[2].split(","):
                if t and t != "-":
                    why[W][t] += 1
for W in "SML":
    tot = sum(cat[W].values())
    print(W, "missed victim-runs (seeds 0-11):", tot, dict(cat[W]))
    print("   by victim:", dict(sorted(per[W].items())))
    print("   blocks in C/D:", dict(why[W]))
