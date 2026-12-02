W = ("medium", "small", "large")
j = [f"{e} ps_{e}.py {w} {k}" for k in range(12) for e in ("tg1", "tg2") for w in W]
open("jobs43.txt", "w").write("\n".join(j) + "\n")
j = [f"x6{e} ps_{e}.py {w} {k}" for k in range(6) for e in ("tg1", "tg2") for w in W]
open("jobs44.txt", "w").write("\n".join(j) + "\n")
print(len(open("jobs43.txt").read().split("\n")) - 1, len(j))
