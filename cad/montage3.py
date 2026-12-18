import numpy as np, controller3 as C
from manifold3d import Manifold
C.Manifold = Manifold
P = C.parts(); D = C.dummies()
phc, php = map(float, open("phases2.txt").read().split())
zr = C.zwischenrad().translate([-C.I[0], -C.I[1], 0]).rotate([0, 0, phc]).translate([C.I[0], C.I[1], 0])
ri = C.ritzel().translate([-C.M[0], -C.M[1], 0]).rotate([0, 0, php]).translate([C.M[0], C.M[1], 0])
def sweep(name, mov, fixed, d, dists=np.linspace(0.5, 60, 120)):
    bad = [(round(s, 1), round((mov.translate([s*d[0], s*d[1], s*d[2]]) ^ fixed).volume(), 2)) for s in dists]
    bad = [b for b in bad if b[1] > 0.05]
    print(f"{name:52s}", "OK" if not bad else f"BLOCKIERT {bad[:3]}")
ks, gp, kb, ls, lr, lk, ab, gr, bd, sl = (P[k] for k in ["kopfschale", "getriebeplatte", "kopfboden", "lenksaeule", "lagerring", "lenkrad", "abzug", "griff", "bodendeckel", "schlitten"])
tb = P["tpu_block"]
mot = D["motor"]; pl = D["poti_lenk"] + D["poti_lenk_achse"] + D["poti_lenk_mutter"]
pa = D["poti_abzug"] + D["poti_abzug_achse"]
fed = sum((D[k] for k in D if k.startswith("griffschraube")), C.Manifold()) if False else C.Manifold()
gax = C.grip_local_to_global(Manifold.cube([0.001]*3).translate([0, 0, 1])).bounding_box()
g0 = C.grip_local_to_global(Manifold.cube([0.001]*3)).bounding_box()
gdir = np.array(gax[:3]) - np.array(g0[:3]); gdir /= np.linalg.norm(gdir)       # Griffachse nach oben
sweep("1 Zwischenrad in Kopfschale (von unten)", zr, ks, (0, 0, -1))
sweep("2 Lenksäule (von unten)", ls, ks + zr, (0, 0, -1))
sweep("3a Motor von unten an die Platte", mot, gp + pl, (0, 0, -1))
plate_asm = gp + mot + ri + pl + lr
sweep("3b Platte+Motor+Ritzel+Poti+Lagerring (von unten)", plate_asm, ks + ls + zr, (0, 0, -1))
sweep("4 Abzug mit Flügel durch Schlitz (von unten)", ab, kb, (0, 0, -1))
sweep("5 TPU-Block von oben in die Tasche (ohne Flügel)", tb, kb.translate([0,0,0]) - C.box(-50,50,-50,50,-50,50).translate([0,0,0]) + kb, (0, 0, 1))
sweep("5b TPU-Block von oben: nur Zapfen-Vorspannung am Flügel", tb, ab, (0, 0, 1))
sweep("6 Abzug-Poti von links einschieben", pa, kb + ab, (-1, 0, 0))
sweep("7 Griff von unten an Kopfboden", gr, kb + ab + tb + mot, (0, 0, -1))
sweep("8 Schlitten von unten in den Griff (Griffachse)", sl, gr, -gdir)
sweep("9 Bodendeckel von unten (Griffachse)", bd, gr + sl, -gdir)
sweep("10 Kopfboden-Baugruppe an Kopf (von unten)", kb + ab + tb + pa + fed, ks + plate_asm + ls + zr, (0, 0, -1))
sweep("11 Lenkrad von oben", lk, ks + ls, (0, 0, 1))
