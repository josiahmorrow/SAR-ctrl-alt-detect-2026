"""bd1: keep the robots off the bodies the flyover saw.
usage: make_bd1.py <flyover_dr in> <flyover_dr out> <controller in> <controller out>

Measured 29/11 (tiltwhere.py): with ARRIVE_VIDEO_M 0.6 the robots drive onto
the victim and beach (large robot1 in 5 of 6 seeds). The flyover estimate is
the centre of the denim patch; the lidar cannot see a lying body.
Measured offline (check_body.py, 13 victims): the scored marker lies within
0.39 m of the long axis of the blue-green object (median 0.09 m) and within
-0.80..+1.00 m along it, end unknown.

flyover_dr: also records, per kept cluster, the object's centroid, axis,
length and width in LAST_SHAPES (return value unchanged).
controller: preflight writes sim_logs/victim_shapes.json (the graded CSV is
untouched); at start each shape is painted into the persistent low-obstacle
layer as a capsule along the axis (a disc when the patch is near round), and
the robot stops ARRIVE_VIDEO_M 0.9 from the estimate to look, instead of 0.6.
Reports stay camera-confirmed.
"""
import io
import sys

s = io.open(sys.argv[1], encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("def locate_victims(video_path, imu_path, fx, log=print):",
    '''LAST_SHAPES = []    # bd1: (cx, cy, axis angle, length, width) per kept cluster


def _pca(mask, scale):
    """(unit major axis (x, y), length, width, centroid (x, y)) of a mask."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 8:
        return None
    P = np.column_stack([xs, ys]).astype(float)
    c = P.mean(0)
    w, V = np.linalg.eigh(np.cov((P - c).T))
    return (V[:, 1], 4.0 * np.sqrt(max(w[1], 0)) * scale,
            4.0 * np.sqrt(max(w[0], 0)) * scale, c)


def locate_victims(video_path, imu_path, fx, log=print):''')
rep('''    """Return [(x, y, votes)] in the origin-mat frame, strongest first."""
''', '''    """Return [(x, y, votes)] in the origin-mat frame, strongest first."""
    del LAST_SHAPES[:]
''')
rep("            obs.append((g[0], g[1], p[i][0], p[i][1], thick))",
    '''            po = _pca(reg, m_per_cpx)
            if po is None:
                po = (np.array([1.0, 0.0]), 0.0, 0.0, np.array([half_px, half_px]))
            ao = Oi @ po[0]
            go = g + Oi @ ((po[3] - half_px) * m_per_cpx)
            obs.append((g[0], g[1], p[i][0], p[i][1], thick,
                        np.arctan2(ao[1], ao[0]), po[1], po[2], go[0], go[1]))''')
rep("            out.append((x, y, len(mem)))",
    '''            out.append((x, y, len(mem)))
            LAST_SHAPES.append((
                float(np.median(M[:, 8])), float(np.median(M[:, 9])),
                float(np.angle(np.exp(2j * M[:, 5]).mean()) / 2.0),
                float(np.median(M[:, 6])), float(np.median(M[:, 7]))))''')
io.open(sys.argv[2], "w", encoding="utf-8", newline="").write(s)

s = io.open(sys.argv[3], encoding="utf-8").read()
rep('''                print(f"[preflight] victim estimates from flyover_dr: {len(_dv)}")''',
    '''                try:
                    import json as _json   # the hook is also run lifted, without module globals
                    with open(os.path.join(pm.SIM_LOGS, "victim_shapes.json"), "w") as _f:
                        _json.dump([[float(_q) for _q in _s] for _s in
                                   getattr(flyover_dr, "LAST_SHAPES", [])], _f)
                except Exception as e:
                    print(f"[preflight] note: no body shapes written ({e})")
                print(f"[preflight] victim estimates from flyover_dr: {len(_dv)}")''')
rep("ARRIVE_VIDEO_M      = 0.6", "ARRIVE_VIDEO_M      = 0.9")
rep("ARRIVAL_R_M         = 0.7    # dr5",
    '''ARRIVAL_R_M         = 0.7    # dr5
BODY_KEEPOUT        = True   # bd1: flyover body shapes are low obstacles
BODY_HALF_LEN_M     = 1.1    # bd1: along the object's axis, either way
BODY_HALF_WID_M     = 0.3    # bd1
BODY_DISC_R_M       = 0.5    # bd1: near-round patch, axis not defined
BODY_ROUND_RATIO    = 1.5    # bd1: length / width below this = round''')
rep('''        all_waypoints      = load_victim_waypoints()
''', '''        self._paint_flyover_bodies()
        all_waypoints      = load_victim_waypoints()
''')
rep('''    def _low_mark(self, r0, r1, c0, c1):''',
    '''    def _paint_flyover_bodies(self):
        """bd1: paint each body the flyover saw into the persistent
        low-obstacle layer, so routes to and past an estimate go round the
        body instead of over it (see make_bd1.py for the measurements)."""
        if not BODY_KEEPOUT or self._nav_wall is None:
            return
        try:
            import prepare_mission as pm
            with open(os.path.join(pm.SIM_LOGS, "victim_shapes.json")) as f:
                shapes = json.load(f)
        except Exception:
            return
        n = 0
        for sh in shapes:
            try:
                x, y, ang, ln, wd = [float(q) for q in sh[:5]]
            except (TypeError, ValueError):
                continue
            disc = not (wd > 1e-6 and ln / wd >= BODY_ROUND_RATIO)
            hl = BODY_DISC_R_M if disc else BODY_HALF_LEN_M
            hw = BODY_DISC_R_M if disc else BODY_HALF_WID_M
            ca, sa = math.cos(ang), math.sin(ang)
            a = -hl
            while a <= hl + 1e-9:
                l = -hw
                while l <= hw + 1e-9:
                    if not disc or a * a + l * l <= hl * hl:
                        r, c = self._w2c(x + a * ca - l * sa, y + a * sa + l * ca)
                        self._low_mark(r, r + 1, c, c + 1)
                    l += NAV_RES / 2.0
                a += NAV_RES / 2.0
            n += 1
        print(f"[{self.robot_id}] bd1 body keep-out painted for {n} flyover shapes")

    def _low_mark(self, r0, r1, c0, c1):''')
io.open(sys.argv[4], "w", encoding="utf-8", newline="").write(s)
print("ok")
