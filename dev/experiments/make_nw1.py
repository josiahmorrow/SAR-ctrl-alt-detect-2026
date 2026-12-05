"""nw1: do not plan through walls the lidar has already seen.
usage: make_nw1.py <ps_rp1.py> <out>

navwhy.py, 05/12 (rp1, 180 s, 12 seeds): on the six flyover targets the robots
abandon most, the closest point they reach has a true wall between robot and
target in 93 of 117 robot-runs, and they sit there: large (15.74,-6.98) at
(15.7,-2.8) against the 10 m wall along y = -4.5; large (8.82,2.42) at
(4.2,2.7) against the 10 m wall along x = 5.0; small (2.13,5.91) in the pocket
at (0.5,3.2) under the wall along y = 4.0. In the runs that do get in, the
robot went round the END of the wall.

The planner is soft-cost only (HARD_WALL_FIRST False): a wall cell costs 30,
so crossing a 0.2 m wall costs about as much as a 7 m detour, and for a long
wall A* prefers to go straight through a wall it has already mapped. The
controller then pushes at the wall until the waypoint times out.

HARD_WALL_FIRST = True: known walls are impassable on the first attempt; the
soft search remains the fallback when no wall-free route exists (goal in an
unexplored room behind phantom walls). exp01 (25/11) tried this on the old
estimates at 600 s and reverted it; it is re-measured here on rp1.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()
a = "HARD_WALL_FIRST     = False"
assert s.count(a) == 1, s.count(a)
s = s.replace(a, "HARD_WALL_FIRST     = True ")
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
