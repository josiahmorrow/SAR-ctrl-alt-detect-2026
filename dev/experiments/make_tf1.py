"""tf1: when stalled on a flyover target, commit to a route through KNOWN free
space: to the target if it is reachable there, else to the frontier (edge of
what the lidar has seen) that best leads toward it.
usage: make_tf1.py <ps_rp1.py> <out> [--extend]

Joe approved option 2 (target-directed exploration) on 09/12.
Evidence (navstate.py / trajline.py, rp1, 09/12): on the abandoned targets the
robots are not parked, they travel 20-37 m in 80 s inside a pocket about 1 m
across (small (2.1,5.9): 40 s around (-0.5,3.3); large (15.7,-7.0): 90 s
around (14.5,-1.8)), i.e. the 5 s re-plan through unknown space keeps
changing its mind and the local avoidance undoes it.

Stall = no progress toward the target for TF_STALL_S while further than
TF_MIN_DIST_M. Then: breadth-first search over cells the lidar has SEEN free
(0.2 m grid, walls and low obstacles inflated one cell). The route is followed
for TF_COMMIT_S without re-planning. Visited frontiers are not chosen again.
--extend (tf2): the first detour on a waypoint restarts its timeout once.
No flyover map and no world knowledge are used.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()
EXT = "--extend" in sys.argv


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("TILT_ESCAPE_S      = 1.2",
    "TF_ENABLE          = True   # tf1\n"
    "TF_STALL_S         = 6.0    # tf1\n"
    "TF_COMMIT_S        = 12.0   # tf1\n"
    "TF_MIN_DIST_M      = 1.5    # tf1\n"
    f"TF_EXTEND          = {EXT}   # tf2\n"
    "TILT_ESCAPE_S      = 1.2")
rep('''            if (self._planned_goal != (tx, ty) or self._path is None
                    or now - self._last_plan_time > NAV_REPLAN_S):''',
    '''            self._tf_step(tx, ty, dist, now)                 # tf1
            if now >= getattr(self, "_tf_until", 0.0) and (
                    self._planned_goal != (tx, ty) or self._path is None
                    or now - self._last_plan_time > NAV_REPLAN_S):''')
rep('''    def _plan_path(self, gx, gy):''',
    '''    def _tf_step(self, tx, ty, dist, now):
        """tf1: see make_tf1.py."""
        if not TF_ENABLE or self._nav_wall is None or self._nav_seen is None:
            return
        if now < getattr(self, "_tf_until", 0.0):
            if self._tf_target != (tx, ty):
                self._tf_until, self._path = 0.0, None
                return
            self._wp_best_t = now                 # committed: not "stalled"
            if not self._path and getattr(self, "_tf_pts", None):
                i = min(range(len(self._tf_pts)), key=lambda k: math.hypot(
                    self.x - self._tf_pts[k][0], self.y - self._tf_pts[k][1]))
                self._path, self._path_idx = list(self._tf_pts), min(i + 1, len(self._tf_pts) - 1)
            if self._path and math.hypot(self.x - self._path[-1][0],
                                         self.y - self._path[-1][1]) < 0.5:
                self._tf_until, self._path = 0.0, None     # there: plan afresh
            return
        if (self.target_idx >= self._n_video_wps or dist < TF_MIN_DIST_M
                or now - self._wp_best_t < TF_STALL_S
                or now < getattr(self, "_tf_next", 0.0)
                or self._tilt_deg_now > 6.0):
            return
        self._tf_next = now + TF_STALL_S
        pts, kind = self._tf_route(tx, ty)
        if not pts:
            return
        self._path, self._path_idx = pts, 0
        self._tf_pts = list(pts)
        self._planned_goal, self._last_plan_time = (tx, ty), now
        self._tf_until, self._tf_target = now + TF_COMMIT_S, (tx, ty)
        self._wp_best_t = now
        if not hasattr(self, "_tf_done"):
            self._tf_done, self._tf_ext = [], set()
        self._tf_done.append(pts[-1])
        if TF_EXTEND and (tx, ty) not in self._tf_ext:
            self._tf_ext.add((tx, ty))
            self._wp_start_time = now
        print(f"[{self.robot_id}] tf1 {kind} route to ({pts[-1][0]:.1f},{pts[-1][1]:.1f}) "
              f"for target ({tx:.1f},{ty:.1f}), {len(pts)} pts")

    def _tf_route(self, tx, ty):
        """tf1: (points, kind) through seen-free space; kind 'known' when the
        target itself is reachable there, 'frontier' otherwise."""
        from collections import deque
        h = self._nav_N // 2
        wall = self._nav_wall
        low = getattr(self, "_nav_low", None)
        if low is not None and low.shape == wall.shape:
            wall = np.maximum(wall, low)
        w2 = wall[:2 * h, :2 * h].reshape(h, 2, h, 2).max(axis=(1, 3)) > 0
        s2 = self._nav_seen[:2 * h, :2 * h].reshape(h, 2, h, 2).max(axis=(1, 3)) > 0
        blk = cv2.dilate(w2.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        r0, c0 = self._w2c(self.x, self.y)
        r0, c0 = min(max(r0 // 2, 1), h - 2), min(max(c0 // 2, 1), h - 2)
        free = s2 & ~blk
        free[r0 - 1:r0 + 2, c0 - 1:c0 + 2] = True
        unk = ~s2
        nb = np.zeros_like(unk)
        nb[1:, :] |= unk[:-1, :]
        nb[:-1, :] |= unk[1:, :]
        nb[:, 1:] |= unk[:, :-1]
        nb[:, :-1] |= unk[:, 1:]
        fr = (free & nb).tolist()
        fl = free.tolist()
        par, d = {(r0, c0): None}, {(r0, c0): 0}
        dq = deque([(r0, c0)])
        while dq:
            r, c = dq.popleft()
            dn = d[(r, c)] + 1
            for q in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= q[0] < h and 0 <= q[1] < h and q not in d and fl[q[0]][q[1]]:
                    d[q], par[q] = dn, (r, c)
                    dq.append(q)
        rt, ct = self._w2c(tx, ty)
        rt, ct = rt // 2, ct // 2
        goal, kind, best = None, "known", None
        for dr in range(-2, 3):
            for dc in range(-2, 3):
                q = (rt + dr, ct + dc)
                if q in d and (best is None or dr * dr + dc * dc < best):
                    goal, best = q, dr * dr + dc * dc
        if goal is None:
            kind = "frontier"
            env = self._envelope() if self._bbox_reliable() else None
            done = getattr(self, "_tf_done", [])
            for q, g in d.items():
                if g < 4 or not fr[q[0]][q[1]]:
                    continue
                x, y = self._c2w(2 * q[0] + 1, 2 * q[1] + 1)
                if env and not (env[0] <= x <= env[1] and env[2] <= y <= env[3]):
                    continue
                if any(math.hypot(x - a, y - b) < 1.0 for a, b in done):
                    continue
                f = 0.2 * g + math.hypot(x - tx, y - ty)
                if best is None or f < best:
                    goal, best = q, f
        if goal is None:
            return None, kind
        cells = []
        q = goal
        while q is not None:
            cells.append(q)
            q = par[q]
        cells.reverse()
        pts = [self._c2w(2 * r + 1, 2 * c + 1) for r, c in cells[3::3]]
        end = self._c2w(2 * goal[0] + 1, 2 * goal[1] + 1)
        if not pts or pts[-1] != end:
            pts.append(end)
        return pts, kind

    def _plan_path(self, gx, gy):''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
