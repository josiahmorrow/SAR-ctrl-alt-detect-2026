"""make_pristine.restore: stamp .last_recording with THIS environment's
recording path. The snapshot is built in sar-env and mirrored to sar-env2/3,
where the stored path did not match, so the controller re-analysed the
flyover inside every small/medium run there (minutes of wall clock; with
flyover_dr v3 the medium run hit the wall-clock timeout: bd1 medium 18/18).
usage: fix_pristine_path.py <make_pristine.py>   (edits in place)
       fix_pristine_path.py --bd2 <ps_bd1.py> <ps_bd2.py>"""
import io
import sys

if sys.argv[1] == "--bd2":
    s = io.open(sys.argv[2], encoding="utf-8").read()
    a = "ARRIVE_VIDEO_M      = 0.9"
    assert s.count(a) == 1
    s = s.replace(a, "ARRIVE_VIDEO_M      = 0.6")
    io.open(sys.argv[3], "w", encoding="utf-8", newline="").write(s)
else:
    s = io.open(sys.argv[1], encoding="utf-8").read()
    a = '''    first = open(rec).read().splitlines()[0]
'''
    assert s.count(a) == 1
    s = s.replace(a, a + '''    first = os.path.join(REPO, "recordings", os.path.basename(first.strip()))
''')
    io.open(sys.argv[1], "w", encoding="utf-8", newline="").write(s)
print("ok")
