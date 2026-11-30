"""bd3: make the body keep-out safe for the planner.
usage: make_bd3.py <ps_bd1.py> <out> <ARRIVE_VIDEO_M>

bd1/bd2 medium: every run stalled at sim t = 17 s. The flyover estimate
(the route goal) sits inside the keep-out, whose cells cost 30. With a
unit-cost heuristic A* then expands everything within about 90 cells of
slack; on medium's 20 m routes that exceeds NAV_ASTAR_BUDGET, _plan_path
returns None, and navigate_step re-plans on EVERY tick at full budget, so
the simulation crawls (the degenerate case the planner's own comment warns
about). Small and large routes are short enough to stay under the budget.

1. A goal inside the low-obstacle layer is snapped to the nearest cell that
   is neither low nor wall, so the search target is ordinary floor beside
   the body.
2. A failed plan is not retried for 1 s (pre-existing hazard, any world).
3. ARRIVE_VIDEO_M is a parameter (0.75: stop beside the capsule; 0.6).
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("ARRIVE_VIDEO_M      = 0.9", "ARRIVE_VIDEO_M      = " + sys.argv[3])
rep('''        s, g = self._w2c(self.x, self.y), self._w2c(gx, gy)
''', '''        s, g = self._w2c(self.x, self.y), self._w2c(gx, gy)
        g = self._open_goal(self._clamp_rc(g))            # bd3
''')
rep('''    def _plan_path(self, gx, gy):''',
    '''    def _open_goal(self, g):
        """bd3: nearest cell to g that is neither low obstacle nor wall
        (g itself when it already is, or when nothing is free within 1.5 m)."""
        low = getattr(self, "_nav_low", None)
        if low is None or not low[g[0], g[1]]:
            return g
        n = self._nav_N
        for rad in range(1, 16):
            best, bd = None, None
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    if max(abs(dr), abs(dc)) != rad:
                        continue
                    r, c = g[0] + dr, g[1] + dc
                    if not (0 <= r < n and 0 <= c < n):
                        continue
                    if low[r, c] or self._nav_wall[r, c]:
                        continue
                    d = dr * dr + dc * dc
                    if bd is None or d < bd:
                        best, bd = (r, c), d
            if best is not None:
                return best
        return g

    def _plan_path(self, gx, gy):''')
rep('''            if (self._planned_goal != (tx, ty) or self._path is None
                    or now - self._last_plan_time > NAV_REPLAN_S):
                self._path           = self._plan_path(tx, ty)
''', '''            if (self._planned_goal != (tx, ty)
                    or (self._path is None
                        and now >= getattr(self, "_plan_fail_until", 0.0))
                    or now - self._last_plan_time > NAV_REPLAN_S):
                self._path           = self._plan_path(tx, ty)
                if self._path is None:                    # bd3: no tick-rate retry
                    self._plan_fail_until = now + 1.0
''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
