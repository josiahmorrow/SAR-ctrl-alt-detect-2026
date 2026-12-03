W = ("medium", "small", "large")
j = [f"sr1 ps_sr1.py {w} {k}" for k in range(12) for w in W]
open("jobs45.txt", "w").write("\n".join(j) + "\n")
k6 = [f"x6sr1 ps_sr1.py {w} {k}" for k in range(12) for w in W]
open("jobs46.txt", "w").write("\n".join(k6) + "\n")
print(len(j), len(k6))
