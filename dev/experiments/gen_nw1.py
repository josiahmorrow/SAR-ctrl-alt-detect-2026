import os
W = ("medium", "small", "large")
exps = ["nw1"] + (["nw2"] if os.path.exists("ps_nw2.py") else [])
j = [f"{e} ps_{e}.py {w} {k}" for k in range(12) for e in exps for w in W]
open("jobs47.txt", "w").write("\n".join(j) + "\n")
k6 = [f"x6nw1 ps_nw1.py {w} {k}" for k in range(12) for w in W]
open("jobs48.txt", "w").write("\n".join(k6) + "\n")
print(exps, len(j), len(k6))
