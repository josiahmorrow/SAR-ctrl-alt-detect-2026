"""tf1 bug (found 10/12): the lidar painter, the stuck-escape and the low-obstacle painter all set
self._path = None to force a re-plan. During a tf1 commitment re-planning is suppressed, so the
robot then had NO path and drove straight at the target (into the wall) for the rest of the 12 s.
Fix: keep the committed route and restore it (from the nearest point onward) whenever it is wiped."""
import io
p = "make_tf1.py"
s = io.open(p, encoding="utf-8").read()
a = '''            self._wp_best_t = now                 # committed: not "stalled"
'''
assert s.count(a) == 1
s = s.replace(a, a + '''            if not self._path and getattr(self, "_tf_pts", None):
                i = min(range(len(self._tf_pts)), key=lambda k: math.hypot(
                    self.x - self._tf_pts[k][0], self.y - self._tf_pts[k][1]))
                self._path, self._path_idx = list(self._tf_pts), min(i + 1, len(self._tf_pts) - 1)
''')
b = '''        self._path, self._path_idx = pts, 0
'''
assert s.count(b) == 1
s = s.replace(b, b + '''        self._tf_pts = list(pts)
''')
io.open(p, "w", encoding="utf-8", newline="").write(s)
print("patched")
