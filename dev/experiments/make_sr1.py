"""sr1: a stuck robot that can see a victim reports it.
usage: make_sr1.py <ps_rp1.py> <out>

Loss accounting 03/12 (misscat.py over rp1, 180 s, seeds 0-11): of 76 missed
victim-runs, 20 (small 8, medium 4, large 8) had a robot within 1.0 m of the
victim with camera candidates logged and still no true report. Typically the
robot is beached beside the body: the tilt guard `continue`s before the homing
logic, so the sighting is never acted on (block shows cooldown /
near-prior-report for the rest of the mission).

While the tilt guard has held the robot for SR_AFTER_S or more, sample the
camera every SR_EVERY_S; SR_STREAK consecutive candidates within SR_DEPTH_M
are reported from where the robot is, unless that would be an exact double
(0.5 m) or the robot is in the false-positive zone. Camera-confirmed, no
world knowledge; a stuck robot cannot reposition, so the usual 1.0 m dedup
would only suppress the one report it can still make.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("TILT_ESCAPE_S      = 1.2",
    "SR_AFTER_S         = 3.0    # sr1\n"
    "SR_EVERY_S         = 0.5    # sr1\n"
    "SR_STREAK          = 3      # sr1\n"
    "SR_DEPTH_M         = 1.0    # sr1\n"
    "TILT_ESCAPE_S      = 1.2")
rep('''            self._vision_telemetry()
            if SEEN_BODY:''',
    '''            self._vision_telemetry()
            self._stuck_report_step()                     # sr1
            if SEEN_BODY:''')
rep('''    def _victim_false_positive_zone(self):''',
    '''    def _stuck_report_step(self):
        """sr1: see make_sr1.py."""
        now = self.robot.getTime()
        held = (self._tilt_deg_now > TILT_ABORT_DEG
                or now < self._tilt_escape_until
                or self._recover_start is not None)
        if not held or now < STARTUP_SPIN_S + 1.0:
            self._sr_since, self._sr_streak = None, 0
            return
        if getattr(self, "_sr_since", None) is None:
            self._sr_since, self._sr_streak, self._sr_next = now, 0, now
        if now - self._sr_since < SR_AFTER_S or now < self._sr_next:
            return
        self._sr_next = now + SR_EVERY_S
        conf, depth, _ = self._camera_victim_confidence()
        if conf >= 0.5 and math.isfinite(depth) and depth <= SR_DEPTH_M:
            self._sr_streak += 1
        else:
            self._sr_streak = 0
        if self._sr_streak < SR_STREAK:
            return
        self._sr_streak = 0
        if self._victim_false_positive_zone() \\
                or self._already_reported_nearby(self.x, self.y, radius=0.5):
            return
        print(f"[{self.robot_id}] sr1 stuck report: candidate at {depth:.2f} m "
              f"after {now - self._sr_since:.0f} s held")
        self.report_victim()

    def _victim_false_positive_zone(self):''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)
print("ok")
