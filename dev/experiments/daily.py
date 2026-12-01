"""Daily summary. usage: daily.py <seed_max> exp [exp ...]
Per experiment and world: n, mean found, sd, false/run over seeds 0..seed_max-1,
and how many runs had a robot tilted (>= 11 deg) for 60 s or more."""
import csv, glob, os, re, statistics as st, sys
R = os.path.join(os.path.expanduser("~"), "projects", "sar", "sar-env",
                 "controllers", "proposed_solution", "dev", "eval", "runs")
TEL = re.compile(r"\[(robot\d)\] t=\s*[\d.]+ \w+.*tilt=(\d+)")
smax = int(sys.argv[1])
for e in sys.argv[2:]:
    for w, W in (("small", "S"), ("medium", "M"), ("large", "L")):
        v, f, long_tilt, nrun, tmo = [], [], 0, 0, 0
        for k in range(smax):
            p = os.path.join(R, f"{e}_{W}{k}.csv")
            if not os.path.exists(p):
                continue
            rows = list(csv.DictReader(open(p)))
            if not rows:
                continue
            r = rows[-1]
            if r["victims_found"] == "":
                tmo += 1
                continue
            v.append(int(r["victims_found"])); f.append(int(r["false_reports"] or 0))
            nrun += 1
            worst = 0
            for lf in glob.glob(os.path.join(R, f"{e}_{W}{k}", "*_tee", "proposed_solution_*.log")):
                n = sum(1 for line in open(lf, encoding="utf-8", errors="replace")
                        if (m := TEL.search(line)) and int(m.group(2)) >= 11)
                worst = max(worst, n * 0.5)
            long_tilt += worst >= 60
        if v:
            print(f"{e:7s} {w:6s} n={len(v):2d} found {st.mean(v):.2f} sd {st.pstdev(v):.2f} "
                  f"false {st.mean(f):.2f} long-tilt runs {long_tilt}/{nrun} timeouts {tmo}", flush=True)
        elif tmo:
            print(f"{e:7s} {w:6s} no results, timeouts {tmo}", flush=True)
