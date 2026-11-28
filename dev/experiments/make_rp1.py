"""rp1: never reposition toward a flyover estimate before reporting.
usage: make_rp1.py <in> <out>

ar1 large L3/L5: robot1 confirmed victim4 on camera at 0.75 m, started
"repositioning toward estimate", beached on a low obstacle and never
reported. A camera-confirmed victim at stop distance is reported from there.
"""
import io, sys
s = io.open(sys.argv[1], encoding="utf-8").read()
a = "REPOSITION_MAX_M    = 2.2"
assert s.count(a) == 1
s = s.replace(a, "REPOSITION_MAX_M    = 0.0")
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
