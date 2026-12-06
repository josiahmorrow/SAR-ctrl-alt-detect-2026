"""gs1: plan to open floor beside an estimate that sits in or against a wall.
usage: make_gs1.py <ps_rp1.py> <out>

navwhy.py 05/12: both medium flyover estimates lie 0.06 m and 0.21 m from a
true wall; once the lidar maps that wall, the goal cell IS a wall cell and A*
has no reachable goal (soft search ends in the wall, hard search fails).
nw1 (hard walls) did not change how often these targets are abandoned
(06/12), consistent with the goal, not the route, being the problem.

The planning goal (not the waypoint, not the arrival test) is moved to the
nearest cell that is neither wall nor within NAV_INFLATE_M of one, searching
out to 1.5 m. Geometric, applies to any estimate in any world.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep('''        s, g = self._w2c(self.x, self.y), self._w2c(gx, gy)
''', '''        s, g = self._w2c(self.x, self.y), self._w2c(gx, gy)
        g = self._free_goal(self._clamp_rc(g))            # gs1
''')
rep('''    def _plan_path(self, gx, gy):''',
    '''    def _free_goal(self, g):
        """gs1: nearest cell to g clear of walls by NAV_INFLATE_M (g itself if
        already clear, or if nothing is clear within 1.5 m)."""
        wall = self._nav_wall
        n = self._nav_N
        k = max(1, int(round(NAV_INFLATE_M / NAV_RES)))

        def clear(r, c):
            r0, r1, c0, c1 = max(0, r - k), min(n, r + k + 1), max(0, c - k), min(n, c + k + 1)
            return not wall[r0:r1, c0:c1].any()

        if clear(*g):
            return g
        for rad in range(1, 16):
            best, bd = None, None
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    if max(abs(dr), abs(dc)) != rad:
                        continue
                    r, c = g[0] + dr, g[1] + dc
                    if 0 <= r < n and 0 <= c < n and clear(r, c):
                        d = dr * dr + dc * dc
                        if bd is None or d < bd:
                            best, bd = (r, c), d
            if best is not None:
                return best
        return g

    def _plan_path(self, gx, gy):''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
