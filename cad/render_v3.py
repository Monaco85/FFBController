import numpy as np, subprocess, controller3 as C
from manifold3d import Manifold
from PIL import Image, ImageDraw, ImageFont
P = C.parts(); D = C.dummies()
phc, php = map(float, open("phases2.txt").read().split())
zr = C.zwischenrad().translate([-C.I[0], -C.I[1], 0]).rotate([0, 0, phc]).translate([C.I[0], C.I[1], 0])
ri = C.ritzel().translate([-C.M[0], -C.M[1], 0]).rotate([0, 0, php]).translate([C.M[0], C.M[1], 0])
DARK, DARK2, RED, ORA, YEL, WHT, BLU, GRY, GRN, MET = (45,45,52), (70,70,80), (210,40,35), (235,125,20), (235,190,40), (225,225,225), (40,120,220), (150,150,158), (60,170,90), (200,200,205)
def render(items, fname, az=-130, el=24):
    allm = Manifold()
    for m, c in items: allm += m
    b = np.array(allm.bounding_box()); ctr = (b[:3]+b[3:])/2; size = np.linalg.norm(b[3:]-b[:3])
    out = []
    for m, c in items:
        if m.is_empty(): continue
        t = C.to_tm(m.translate(list(-ctr)))
        for tri in t.triangles: out.append(list(tri.flatten()) + list(c))
    np.array(out, dtype=np.float32).tofile("tris.bin")
    subprocess.run(["./rast", str(az), str(el), "0", str(820.0/size)], check=True)
    Image.open("komplett.ppm").save(fname)
cutx = lambda m, x=0: m ^ C.box(-200, x, -200, 200, -300, 200)
imgs = []
# 1 Gesamt
render([(P["kopfschale"], DARK2), (P["kopfboden"], DARK), (P["griff"], DARK), (P["bodendeckel"], DARK2), (P["lenkrad"], RED), (P["abzug"], ORA)], "v3_1.png", az=-125, el=18)
imgs.append(("v3_1.png", "Gesamt: Griff 35×35, Kopf hinten +2,5 mm"))
# 2 Schnitt Mitte (Motor, Getriebe, Griff mit Schlitten)
render([(cutx(P["kopfschale"]), DARK2), (cutx(P["getriebeplatte"]), DARK2), (cutx(P["kopfboden"]), DARK), (cutx(P["griff"]), DARK),
        (cutx(P["bodendeckel"]), DARK2), (P["lenksaeule"], YEL), (zr, WHT), (ri, WHT), (P["lagerring"], BLU), (D["motor"], GRY),
        (D["poti_lenk"], GRY), (P["schlitten"], GRN), (P["lenkrad"], RED), (D["motorschraube_0"] + D["motorschraube_1"], MET)], "v3_2.png", az=-90, el=10)
imgs.append(("v3_2.png", "Schnitt: 280er unter der Platte, Schlitten im Griff"))
# 3 Motoraufnahme von unten
render([(P["getriebeplatte"], DARK2), (D["motor"].translate([0, 0, -25]), GRY), (ri, WHT),
        (D["motorschraube_0"].translate([0, 0, 12]) + D["motorschraube_1"].translate([0, 0, 12]), MET)], "v3_3.png", az=-150, el=-35)
imgs.append(("v3_3.png", "Motoraufnahme: Zentrierring + 2 Schrauben (14 mm)"))
# 4 Abzug + Federn
kbc = (P["kopfboden"] - C.zickzack_federn()) ^ C.box(-30, 30, 0, 32, -40, 0)
render([(kbc, DARK), (P["abzug"], ORA), (C.zickzack_federn(), BLU), (D["poti_abzug"], GRY)], "v3_4.png", az=-35, el=35)
imgs.append(("v3_4.png", "Abzug: Flügel zwischen 2 angedruckten Federn"))
# 5 Abzug ausgelenkt (Gas) – Seitenansicht
render([(kbc ^ C.box(-30, 30, 0, 32, -40, 0), DARK), (C.zickzack_federn(), BLU), (C.abzug(10.4), ORA)], "v3_5.png", az=0, el=89)
imgs.append(("v3_5.png", "Draufsicht: Zickzack-Federn (blau)"))
# 6 Griff kopfüber + Bodendeckel
sc = sum((D[k] for k in D if k.startswith("griffschraube")), Manifold())
render([(P["kopfboden"], DARK), (C.zickzack_federn(), BLU), (sc, MET), (D["motor"], GRY)], "v3_6.png", az=-150, el=55)
imgs.append(("v3_6.png", "Kopfboden: Kabelöffnung, Schrauben im 12°-Winkel"))
# Bogen
W, H = 1100, 760
sheet = Image.new("RGB", (W*3, H*2+70), (245, 245, 245)); dr = ImageDraw.Draw(sheet)
try: font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34); fbig = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 44)
except: font = fbig = ImageFont.load_default()
dr.text((30, 14), "Mini-Lenkrad v3 – Änderungen", fill=(28, 32, 48), font=fbig)
for i, (f, cap) in enumerate(imgs):
    im = Image.open(f).convert("RGB"); im.thumbnail((W-20, H-70))
    x = (i % 3)*W; y = 70 + (i//3)*H
    sheet.paste(im, (x + (W-im.width)//2, y + 50))
    dr.text((x+24, y+8), f"{i+1}  {cap}", fill=(28, 32, 48), font=font)
sheet.save("Controller-v3-Aenderungen.png")
print("ok")
