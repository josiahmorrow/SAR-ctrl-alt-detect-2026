"""Offline: why are flyover targets abandoned? Ground truth for scoring only.
usage (from controllers/proposed_solution, venv python):
    python -X utf8 navwhy.py <exp> <world> <tx> <ty> [seed_max]
For each robot-run that timed out on the target (tx, ty): where the robot was
at the 'skipping'/'requeued' line and at its closest approach, the straight
line from there to the target counted against the TRUE walls (how many wall
slabs it crosses), and the true-wall clearance at the robot. Also prints the
true wall slabs within 3 m of the target with their gaps, so the doorway
can be read off."""
import glob, math, os, re, sys
sys.path.insert(0, "."); sys.path.insert(0, "dev/tools")
import numpy as np
import eval_harness as eh

exp, world, tx, ty = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
smax = int(sys.argv[5]) if len(sys.argv) > 5 else 12
REPO = os.path.abspath("../..")
gt = eh.load_world(os.path.join(REPO, "worlds", f"{world}_world.wbt"))
o = gt["origin"]
polys = []
for w in gt["walls"]:
    if w["pos"][2] > 1.0:
        continue
    c = np.array(eh.wall_corners(w)) - np.array([o[0], o[1]])
    polys.append(c)


def seg_hits(p, q):
    """number of wall polygons the segment p-q intersects"""
    n = 0
    for c in polys:
        hit = False
        for i in range(len(c)):
            a, b = c[i], c[(i + 1) % len(c)]
            d1 = (q[0]-p[0])*(a[1]-p[1]) - (q[1]-p[1])*(a[0]-p[0])
            d2 = (q[0]-p[0])*(b[1]-p[1]) - (q[1]-p[1])*(b[0]-p[0])
            d3 = (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
            d4 = (b[0]-a[0])*(q[1]-a[1]) - (b[1]-a[1])*(q[0]-a[0])
            if d1 * d2 < 0 and d3 * d4 < 0:
                hit = True
                break
        n += hit
    return n


def clearance(p):
    best = 9.9
    for c in polys:
        for i in range(len(c)):
            a, b = c[i], c[(i + 1) % len(c)]
            ab = b - a
            t = max(0.0, min(1.0, float(np.dot(np.array(p) - a, ab) / max(np.dot(ab, ab), 1e-9))))
            best = min(best, float(np.hypot(*(np.array(p) - (a + t * ab)))))
    return best


print(f"{world} target ({tx},{ty}): true clearance at target {clearance((tx, ty)):.2f} m")
near = []
for c in polys:
    ctr = c.mean(0)
    if math.hypot(ctr[0] - tx, ctr[1] - ty) < 4.0:
        ext = c.max(0) - c.min(0)
        near.append(f"({ctr[0]:.1f},{ctr[1]:.1f}) {ext[0]:.1f}x{ext[1]:.1f}")
print("  wall slabs within 4 m (centre, extent):", "; ".join(near))

TEL = re.compile(r"\[robot\d\] t=\s*([\d.]+) (\w+)\s+pos=\(\s*([-\d.]+),\s*([-\d.]+)\) wp\d+\s*=\(\s*([-\d.]+),\s*([-\d.]+)\)")
W = world[0].upper()
rows = []
for k in range(smax):
    for lf in glob.glob(os.path.join("dev", "eval", "runs", f"{exp}_{W}{k}", "*_tee", "proposed_solution_*.log")):
        best, last, tsum, trap = None, None, 0.0, 0
        for line in open(lf, encoding="utf-8", errors="replace"):
            m = TEL.search(line)
            if m and abs(float(m.group(5)) - tx) < 0.06 and abs(float(m.group(6)) - ty) < 0.06:
                x, y = float(m.group(3)), float(m.group(4))
                d = math.hypot(x - tx, y - ty)
                tsum += 0.5
                last = (x, y, d, float(m.group(1)))
                if best is None or d < best[2]:
                    best = (x, y, d, float(m.group(1)))
            elif "Trapped" in line and f"({tx:.1f},{ty:.1f})" in line:
                trap += 1
        if best is None:
            continue
        rows.append((k, tsum, trap, best, last))
        print(f"  s{k:<2d} {tsum:5.0f}s on target, trapped x{trap}: closest {best[2]:.1f} m at ({best[0]:.1f},{best[1]:.1f}) "
              f"t={best[3]:.0f}, walls between {seg_hits(best[:2], (tx, ty))}, clearance {clearance(best[:2]):.2f} | "
              f"last ({last[0]:.1f},{last[1]:.1f}) {last[2]:.1f} m, walls between {seg_hits(last[:2], (tx, ty))}")
if rows:
    cl = [r[3][2] for r in rows]
    wb = [seg_hits(r[3][:2], (tx, ty)) for r in rows]
    print(f"  SUMMARY {len(rows)} robot-runs: median closest {sorted(cl)[len(cl)//2]:.1f} m; "
          f"reached within 0.6 m in {sum(c <= 0.6 for c in cl)}; closest point had a wall between in "
          f"{sum(w > 0 for w in wb)}; median time on target {sorted(r[1] for r in rows)[len(rows)//2]:.0f} s")
