"""Build dev/tools/flyover_body.py from the solution's flyover_dr.py: same
localiser, but every kept cluster also carries the shape of what was seen.
Offline prototype only. Run from controllers/proposed_solution:
    python -X utf8 dev/tools/make_flyover_body.py

Per denim view, PCA of (a) the denim patch and (b) the connected blue-green
object it belongs to, both turned into the origin-mat frame:
    axis angle (mod pi), length and width (4 sigma), object centroid.
Per kept cluster the medians are returned after (x, y, votes):
    (x, y, votes, d_ang, d_len, d_wid, o_ang, o_len, o_wid, ox, oy)
"""
import io

s = io.open("flyover_dr.py", encoding="utf-8").read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old, s.count(old))
    s = s.replace(old, new)


rep("def locate_victims(video_path, imu_path, fx, log=print):",
    '''def _pca(mask, scale):
    """(unit major axis (x, y), length, width, centroid (x, y)) of a mask."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 8:
        return None
    P = np.column_stack([xs, ys]).astype(float)
    c = P.mean(0)
    w, V = np.linalg.eigh(np.cov((P - c).T))
    return V[:, 1], 4.0 * np.sqrt(max(w[1], 0)) * scale, 4.0 * np.sqrt(max(w[0], 0)) * scale, c


def _amed(a):
    """Median direction of axis angles (mod pi)."""
    z = np.exp(2j * np.asarray(a)).mean()
    return float(np.angle(z) / 2.0)


def locate_victims(video_path, imu_path, fx, log=print):''')
rep("            obs.append((g[0], g[1], p[i][0], p[i][1], thick))",
    '''            pd = _pca(comp, s_r)
            po = _pca(reg, m_per_cpx)
            if pd is None or po is None:
                continue
            ad = Oi @ pd[0]
            ao = Oi @ po[0]
            go = g + Oi @ ((po[3] - half_px) * m_per_cpx)
            obs.append((g[0], g[1], p[i][0], p[i][1], thick,
                        np.arctan2(ad[1], ad[0]), pd[1], pd[2],
                        np.arctan2(ao[1], ao[0]), po[1], po[2], go[0], go[1]))''')
rep("            out.append((x, y, len(mem)))",
    '''            out.append((x, y, len(mem), _amed(M[:, 5]), float(np.median(M[:, 6])),
                        float(np.median(M[:, 7])), _amed(M[:, 8]),
                        float(np.median(M[:, 9])), float(np.median(M[:, 10])),
                        float(np.median(M[:, 11])), float(np.median(M[:, 12]))))''')
io.open("dev/tools/flyover_body.py", "w", encoding="utf-8", newline="").write(s)
print("ok")
