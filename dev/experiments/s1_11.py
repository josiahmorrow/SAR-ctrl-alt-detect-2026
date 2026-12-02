import csv, os, statistics as st
R = os.path.join(os.path.expanduser("~"), "projects", "sar", "sar-env", "controllers",
                 "proposed_solution", "dev", "eval", "runs")
for e in ("rp1", "bd5"):
    out = []
    for W in "SML":
        v = []
        for k in range(1, 12):
            try:
                r = list(csv.DictReader(open(os.path.join(R, f"{e}_{W}{k}.csv"))))[-1]
                if r["victims_found"] != "":
                    v.append(int(r["victims_found"]))
            except Exception:
                pass
        out.append(f"{W} {st.mean(v):.2f} (n={len(v)})")
    print(e, "seeds 1-11:", ", ".join(out))
