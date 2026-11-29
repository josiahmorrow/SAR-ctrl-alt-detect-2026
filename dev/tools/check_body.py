"""Offline: how well does the flyover's denim / blue-object shape describe
where the body and the scored marker are? Ground truth for scoring only.
Run from controllers/proposed_solution: python -X utf8 dev/tools/check_body.py
For each matched victim, in the frame of the object axis (a = along, p = across):
  marker and body origin relative to the denim centroid and to the object centroid."""
import os
import sys

import numpy as np

sys.path.insert(0, ".")
sys.path.insert(0, "dev/tools")
import eval_harness as eh            # noqa: E402
import flyover_body as fb            # noqa: E402
import flyover_extraction as fx      # noqa: E402

REPO = os.path.abspath("../..")
for w in sys.argv[1:] or ("small", "medium", "large"):
    est = fb.locate_victims(os.path.join(REPO, "recordings", f"{w}_world_flyover.mp4"),
                            os.path.join(REPO, "recordings", f"{w}_world_flyover.csv"),
                            fx, log=lambda *a: None)
    gt = eh.load_world(os.path.join(REPO, "worlds", f"{w}_world.wbt"))
    o = gt["origin"]
    xy = np.array([[e[0], e[1]] for e in est])
    mk = np.array([[v["marker_world"][0] - o[0], v["marker_world"][1] - o[1]] for v in gt["victims"]])
    bd = np.array([[v["body_world"][0] - o[0], v["body_world"][1] - o[1]] for v in gt["victims"]])
    for ei, gi, d in sorted(eh.match_victims(xy, mk), key=lambda t: t[1]):
        e = est[ei]
        v = gt["victims"][gi]
        for nm, ang, ln, wd, c in (("denim ", e[3], e[4], e[5], xy[ei]),
                                   ("object", e[6], e[7], e[8], np.array(e[9:11]))):
            ax = np.array([np.cos(ang), np.sin(ang)])
            pr = np.array([-ax[1], ax[0]])
            m, b = mk[gi] - c, bd[gi] - c
            print(f"{w:6s} {v['name']:8s} {v['model']:6s} {nm} len {ln:.2f} wid {wd:.2f} "
                  f"axis {np.degrees(ang):+6.1f} | marker a {m @ ax:+.2f} p {m @ pr:+.2f} "
                  f"({np.hypot(*m):.2f} m) | body a {b @ ax:+.2f} p {b @ pr:+.2f} "
                  f"({np.hypot(*b):.2f} m)", flush=True)
