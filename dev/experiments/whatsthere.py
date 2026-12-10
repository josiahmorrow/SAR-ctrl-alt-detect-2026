"""Offline (ground truth, diagnosis only): what objects are in the world file
near a point given in the controller frame?
usage (from controllers/proposed_solution, venv python): whatsthere.py <world> <x> <y> [radius]"""
import math, os, sys
sys.path.insert(0, "dev/tools")
import eval_harness as eh
world, x, y = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
rad = float(sys.argv[4]) if len(sys.argv) > 4 else 1.6
p = os.path.join(os.path.abspath("../.."), "worlds", f"{world}_world.wbt")
nodes = eh.Parser(open(p, encoding="utf-8").read()).parse_world()
gt = eh.load_world(p)
o = gt["origin"]
out = []
for node, wt, wR in eh.walk(nodes):
    dx, dy = wt[0] - o[0] - x, wt[1] - o[1] - y
    d = math.hypot(dx, dy)
    if d <= rad and node.type not in ("Robot", "Solid", "Pose", "Transform", "Shape", "Group"):
        size = node.get("size")
        out.append((d, f"{node.type} '{node.get('name')}' at ({wt[0]-o[0]:.1f},{wt[1]-o[1]:.1f}) z={wt[2]:.2f}"
                       + (f" size {[round(float(s), 2) for s in size]}" if size else "")))
print(f"{world} near ({x},{y}) r={rad}:")
for d, t in sorted(out)[:14]:
    print(f"   {d:.1f} m  {t}")
