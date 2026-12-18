import controller3 as C, numpy as np, itertools, sys
P = C.parts(); D = C.dummies()
A = {**P, **D}
names = list(A)
for a, b in itertools.combinations(names, 2):
    v = (A[a] ^ A[b]).volume()
    if v > 0.05:
        bb = np.round(np.array((A[a] ^ A[b]).bounding_box()), 1)
        print(f"{a:18s} {b:18s} {v:8.2f}  {bb}")
for k, m in P.items():
    print("Teile", k, len(m.decompose()))
