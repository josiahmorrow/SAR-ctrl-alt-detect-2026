"""usage: trajline.py <run dir name> <tx> <ty> : position every 4 s while that waypoint is current, plus event lines."""
import glob, os, re, sys
R = os.path.join(os.path.expanduser("~"), "projects", "sar", "sar-env", "controllers",
                 "proposed_solution", "dev", "eval", "runs")
tx, ty = float(sys.argv[2]), float(sys.argv[3])
TEL = re.compile(r"\[(robot\d)\] t=\s*([\d.]+) (\w+)\s+pos=\(\s*([-\d.]+),\s*([-\d.]+)\) wp\d+\s*=\(\s*([-\d.]+),\s*([-\d.]+)\)")
for lf in glob.glob(os.path.join(R, sys.argv[1], "*_tee", "proposed_solution_*.log")):
    out, nxt, on = [], 0.0, False
    for line in open(lf, encoding="utf-8", errors="replace"):
        m = TEL.search(line)
        if m:
            on = abs(float(m.group(6)) - tx) < 0.06 and abs(float(m.group(7)) - ty) < 0.06
            if on and float(m.group(2)) >= nxt:
                out.append(f"{float(m.group(2)):.0f}:({float(m.group(4)):.1f},{float(m.group(5)):.1f})")
                nxt = float(m.group(2)) + 4.0
        elif on and " t=" not in line and "learned" not in line.lower() and line.startswith("[robot"):
            out.append("<" + line.strip()[9:60] + ">")
    if out:
        print(os.path.basename(lf)[-10:], " ".join(out))
