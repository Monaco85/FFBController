"""Nachrüst-Schuh für die Tasterhalter (passt an Getriebeplatte v3.0–v3.11). Von unten aufschieben und ankleben."""
import controller3 as C
from controller3 import box, Manifold, CrossSection, slab, M, MOT_D, Y_WI, BTN_Z, PLATE

GAP, T = 0.15, 1.4           # Klebespalt, Wandstärke

def schuh(x):
    z = BTN_Z
    hold = C.taster_halter(x)
    hb = hold.bounding_box()                       # x0,y0,z0,x1,y1,z1
    zb = hb[2]                                     # Unterkante Halter (-15,9)
    # Hüllkörper: Halter + Wand, unten Boden
    env = box(hb[0]-T, hb[3]+T, hb[1], hb[4]+T, zb-T, zb+6.5)
    # Halter-Außenkontur (gefüllt) mit Spalt abziehen
    solid = box(x-5.4, x+5.4, hb[1]-1, Y_WI+1.4, zb, PLATE[0]) + box(x-4.2, x+4.2, Y_WI+1.3, Y_WI+7.3, zb, PLATE[0])
    solid = solid ^ (hold.hull() if False else box(hb[0], hb[3], hb[1]-1, hb[4], zb, PLATE[0]))
    s = env - solid.offset(GAP) if hasattr(solid, "offset") else env
    s = env - box(x-5.4-GAP, x+5.4+GAP, hb[1]-1, Y_WI+1.4+GAP, zb-GAP*0+0.0, PLATE[0]) \
            - box(x-4.2-GAP, x+4.2+GAP, Y_WI+1.3-GAP, Y_WI+7.3+GAP, zb, PLATE[0])
    # Vorne Platz für die Taster-Beine/Litzen: Frontwand nur bis 1 mm unter die unteren Beine
    s -= box(x-6, x+6, Y_WI+7.3+GAP-0.01, hb[4]+T+1, z-2.25-1.6, PLATE[0])
    # Stöpsel von unten in die Schalterkammer bis an den Taster (hält ihn oben, schließt den Halter unten)
    s += box(x-2.9, x+2.9, Y_WI+1.35, Y_WI+5.95, zb-0.5, z-3.25)
    # wie der Halter: Luft zum Motor und innerhalb der Kopfschale bleiben
    s -= slab(CrossSection.circle(MOT_D/2+1.9, 96).translate(list(M)), zb-5, PLATE[0]+1)
    s = s ^ C.cavity_inset(0.3)
    return s

if __name__ == "__main__":
    P = C.parts(); D = C.dummies()
    for nm, x in (("rechts", C.BTN_X), ("links", -C.BTN_X)):
        s = schuh(x)
        print(nm, [round(v, 2) for v in s.bounding_box()], 'teile', len(C.to_tm(s).split(only_watertight=False)), 'vol', round(s.volume(), 1))
        for k in ["kopfschale", "getriebeplatte", "kopfboden", "abzug", "tpu_block", "griff", "lagerring"]:
            v = (s ^ P[k]).volume()
            if v > 0.01: print('  ^', k, round(v, 2))
        for k in D:
            v = (s ^ D[k]).volume()
            if v > 0.01: print('  ^', k, round(v, 2))
