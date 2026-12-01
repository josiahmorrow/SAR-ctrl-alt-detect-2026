"""bd5: body keep-out for every flyover body EXCEPT the one being approached.
usage: make_bd5.py <ps_bd4.py> <out>

Measured 01/12 (12 seeds, 180 s): bd3/bd4 (keep-out round every body, the
target included) are the best on large (2.67 / 2.50 vs rp1 2.42) but lose
about 0.6-0.75 victims on small and medium, with 0.6-0.9 false reports per
run: held off by its own target's keep-out, the robot confirms on camera and
reports from just over 1 m. rp1, which drives to 0.6 m of the estimate,
reports true but beaches on bodies it passes or has just reported.

So: the capsule of the body the robot is currently driving to is left out of
the cost layer (approach and report exactly as rp1); every other body, and
this one again once the target moves on, is kept out. Geometric, not keyed to
a world: a robot must get close to the victim it is confirming and has no
reason to cross any other.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


# 1. _paint_flyover_bodies stores cells per body instead of low-marking them.
rep('''        if not BODY_KEEPOUT or self._nav_wall is None:
            return
        try:
            import prepare_mission as pm''',
    '''        self._bodies = []          # bd5: (x, y, [(r, c), ...]) per flyover body
        if not BODY_KEEPOUT or self._nav_wall is None:
            return
        try:
            import prepare_mission as pm''')
rep('''            ca, sa = math.cos(ang), math.sin(ang)
            a = -hl
''', '''            ca, sa = math.cos(ang), math.sin(ang)
            cells = []
            a = -hl
''')
rep('''                        self._low_mark(r, r + 1, c, c + 1)
                    l += NAV_RES / 2.0''',
    '''                        if 0 <= r < self._nav_N and 0 <= c < self._nav_N:
                            cells.append((r, c))
                    l += NAV_RES / 2.0''')
rep('''            n += 1
        print(f"[{self.robot_id}] bd1 body keep-out painted''',
    '''            self._bodies.append((x, y, cells))
            n += 1
        print(f"[{self.robot_id}] bd1 body keep-out painted''')

# 2. The layer the planner sees: persistent low obstacles + non-target bodies.
rep('''    def _open_goal(self, g):''',
    '''    def _body_exempt(self):
        """bd5: index of the flyover body this robot is driving to, or -1."""
        b = getattr(self, "_bodies", None)
        wps = getattr(self, "_my_waypoints", None)
        if not b or wps is None:
            return -1
        i = getattr(self, "target_idx", 0)
        if i >= min(getattr(self, "_n_video_wps", 0), len(wps)):
            return -1
        tx, ty = wps[i]
        d, k = min((math.hypot(x - tx, y - ty), k) for k, (x, y, _) in enumerate(b))
        return k if d <= 1.0 else -1

    def _low_layer(self):
        """bd5: low-obstacle cells for planning (see make_bd5.py)."""
        low = getattr(self, "_nav_low", None)
        b = getattr(self, "_bodies", None)
        if not b or self._nav_wall is None:
            return low
        ex = self._body_exempt()
        if getattr(self, "_body_layer", None) is None \\
                or getattr(self, "_body_layer_ex", None) != ex:
            lay = np.zeros_like(self._nav_wall)
            for k, (_, _, cells) in enumerate(b):
                if k == ex:
                    continue
                for r, c in cells:
                    lay[r, c] = 1
            self._body_layer, self._body_layer_ex = lay, ex
            self._cost_dirty = True
            if ex != -2:
                print(f"[{self.robot_id}] bd5 keep-out exempt body {ex}")
        if low is None or low.shape != self._body_layer.shape:
            return self._body_layer
        return np.maximum(low, self._body_layer)

    def _open_goal(self, g):''')
rep('''        low = getattr(self, "_nav_low", None)
        if low is None or not low[g[0], g[1]]:
            return g''',
    '''        low = self._low_layer()
        if low is None or not low[g[0], g[1]]:
            return g''')
rep('''        if self._nav_wall is None:
            return None
        if self._nav_cost is None or self._cost_dirty:''',
    '''        if self._nav_wall is None:
            return None
        _bd5_low = self._low_layer()          # may mark the cost grid dirty
        if self._nav_cost is None or self._cost_dirty:''')
rep('''            low    = getattr(self, "_nav_low", None)
            if LOW_PERSIST and low is not None and low.shape == wall.shape:''',
    '''            low    = _bd5_low
            if LOW_PERSIST and low is not None and low.shape == wall.shape:''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
