"""tg1: react to tilt sooner where the flyover says a body lies.
usage: make_tg1.py <ps_rp1.py> <out> <deg> <sustain_s>

Measured 01-02/12: rp1 has a robot tilted for 60 s or more in 6 of 12 small
and 7 of 12 large runs at 180 s (10 of 10 on large at 600 s), almost always on
or beside the victim it is driving to; keeping the target's own keep-out
(bd3/bd4) costs finds, exempting it (bd5) leaves the beaching in place. The
tilt guard fires at 11 deg after a 0.4 s low-pass and 0.35 s sustain; logs
show 17-19 deg by the time it reverses, i.e. already high-centred.

Within TILT_NEAR_BODY_R_M of a flyover victim estimate a small pitch means a
wheel is on the body: use a lower threshold and shorter sustain there. The
normal thresholds apply everywhere else (rubble, ramps, braking pitch).
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("TILT_ESCAPE_S      = 1.2",
    f"TILT_NEAR_BODY_DEG = {sys.argv[3]}    # tg1\n"
    f"TILT_NEAR_BODY_SUSTAIN_S = {sys.argv[4]}   # tg1\n"
    "TILT_NEAR_BODY_R_M = 1.5    # tg1\n"
    "TILT_ESCAPE_S      = 1.2")
rep('''            if (self._tilt_deg_now > TILT_ABORT_DEG
                    and now_g > STARTUP_SPIN_S + 1.0):
                if self._tilt_hi_since is None:
                    self._tilt_hi_since = now_g
                if now_g - self._tilt_hi_since >= TILT_SUSTAIN_S:''',
    '''            _nb = any(math.hypot(_e[0] - self.x, _e[1] - self.y) <= TILT_NEAR_BODY_R_M
                      for _e in getattr(self, "_video_estimates", []))      # tg1
            if (self._tilt_deg_now > (TILT_NEAR_BODY_DEG if _nb else TILT_ABORT_DEG)
                    and now_g > STARTUP_SPIN_S + 1.0):
                if self._tilt_hi_since is None:
                    self._tilt_hi_since = now_g
                if now_g - self._tilt_hi_since >= (TILT_NEAR_BODY_SUSTAIN_S if _nb
                                                   else TILT_SUSTAIN_S):''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
