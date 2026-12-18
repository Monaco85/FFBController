"""Mini-Lenkrad-Controller v3 (280er-Motor, WH148-Potis 6 mm, Federrückstellung Abzug, Griff kopfüber) – Lenkrad oben, Getriebe innen, druckfreundlich.
Koordinaten: x = rechts, y = vorne, z = oben. Lenkachse W senkrecht bei (0,0).
z = 0 ist die Oberseite der Getriebeplatte.
"""
import numpy as np, os, trimesh
from manifold3d import Manifold, CrossSection, JoinType, Mesh
from pistole_v10 import cyl, box, xcyl, polar, sector, gear2d, to_tm, yz_extrude

SEG = 96
Q = lambda r: max(24, int(r*8))

# ---------------- Hauptmaße ----------------
HX, HY0, HY1 = 26.0, -61.0, 30.0          # Kopf außen: x ±26, y -61..30 (hinten +2,5 für 280er)
HZ_TOP, HZ_SEAM, HZ_BOT = 15.6, -22.5, -25.5
WALL, TOP_T, R_V = 2.5, 3.0, 9.0          # Wand, Deckelstärke, Eckenradius senkrecht
CH_SIDE, CH_FRONT, CH_Z = 4.0, 8.0, 7.6   # Fasen oben (seitlich/hinten, vorne), Beginn bei z

# Getriebe (Modul 1): Ritzel 10 -> 30/10 -> 40  = 1:12
MOD = 1.0; Z_PIN, Z_BIG, Z_SM, Z_OUT = 10, 30, 10, 40
A1 = (Z_PIN + Z_BIG)/2 + 0.15             # Motor - Zwischenrad
A2 = (Z_SM + Z_OUT)/2 + 0.15              # Zwischenrad - Lenksäule
W = (0.0, 0.0)
I = (0.0, -A2)
M = (0.0, -A2 - A1)
LA = (0.8, 5.8)                           # Ebene A: 40Z + 10Z
LB = (6.6, 11.6)                          # Ebene B: 30Z + Ritzel
PLATE = (-3.0, 0.0)
TOP_IN = HZ_TOP - TOP_T                   # 12.6
MOTOR_FACE = -3.0; MOT_L, MOT_D = 30.5, 24.0      # 280er: Stirnseite unten an der Platte, Ø24 × 30,5
MOT_BOSS_D, MOT_BOSS_H, MOT_SHAFT_L, MOT_HOLES = 6.2, 1.6, 13.5, 14.0   # Lagerbund, Welle, Lochabstand
POT_BODY = (-12.0, -3.0)                  # Lenk-Poti WH148 unter der Platte (16,8 breit, 9 dick)
POT_R, POT_BUSH_L, POT_SHAFT_R = 8.4, 7.0, 3.0     # Gehäuse, M7-Gewinde 7 lang, Rändelwelle Ø6 (15 ab Gehäuse)
POT_SHAFT_TOP = 15.0                      # Wellenlänge ab Gehäuse

PILLARS = [(22.5, 12.5), (-22.5, 12.5), (20.0, -52.0), (-20.0, -52.0)]
LOWER_BOSSES = [(18.0, -6.0), (-18.0, -6.0), (21.5, -40.0), (-21.5, -40.0),   # hinten außerhalb des Griffs: von unten erreichbar
                (-15.0, 25.5)]                                                         # v3.17: vorne neben dem Abzug, vor dem Abzug-Poti
LB_R, LB_FOOT = 5.0, 4.0                      # Dom-Radius, Fußhöhe
LB_THREAD = None                              # Gewinde beginnt direkt an der Dom-Unterkante (HZ_SEAM), s. getriebeplatte()

# Abzug
TP = (15.0, -13.0)                        # Drehpunkt (y,z), Achse entlang x
TRIG_X = (-4.0, 4.0)
TPOT_FACE = -10.5                         # Anlagefläche Abzug-Poti (v3.7: 3 mm näher am Abzug)
HP_T, HP_FIL = 3.0, 3.0                   # Halteplatte 3 mm dick (v3.7, vorher 2), Rundung unten r 3

# Wheel
WHEEL_Z0 = HZ_TOP + 1.5                   # Unterkante Lenkrad 17.1
HEX_AF = 10.0

# ---------------- Hilfen ----------------
def screw_hole(x, y, z_entry, depth, d_core=2.5, d_entry=3.2, entry=3.0, up=True):
    """Schraubloch nach Nutzer-Regel: 3 mm Einführung mit Übermaß, danach Kernloch.
    up=True: Schraube kommt von unten (Eintritt bei z_entry, Loch geht nach oben)."""
    s = 1 if up else -1
    z0, z1 = sorted([z_entry - s*0.5, z_entry + s*entry])
    m = Manifold.cylinder(z1-z0, d_entry/2, d_entry/2, 32).translate([x, y, z0])
    z0, z1 = sorted([z_entry, z_entry + s*depth])
    return m + Manifold.cylinder(z1-z0, d_core/2, d_core/2, 32).translate([x, y, z0])

def rrect(x0, x1, y0, y1, r):
    r = min(r, (x1-x0)/2-0.01, (y1-y0)/2-0.01)
    return CrossSection.square([x1-x0-2*r, y1-y0-2*r]).translate([x0+r, y0+r]).offset(r, JoinType.Round, quality=Q(r))

def slab(cs, z0, z1):
    return cs.extrude(z1-z0).translate([0, 0, z0])

def hexagon(af, h, z=0.0, x=0.0, y=0.0, rot=0.0):
    return Manifold.cylinder(h, af/np.sqrt(3), af/np.sqrt(3), 6).rotate([0, 0, rot]).translate([x, y, z])

def zcyl(r, z0, z1, x=0.0, y=0.0, seg=None):
    return Manifold.cylinder(z1-z0, r, r, seg or Q(r)).translate([x, y, z0])

def perm_xyz(m, order, flip):
    me = m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].copy()[:, order]
    t = np.asarray(me.tri_verts).astype(np.uint32)
    if flip: t = t[:, ::-1]
    return Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=t.copy()))

# ---------------- Daumentaster hinten (6×6×5 mm) ----------------
BTN_X, BTN_Z = 15.5, -10.5                  # ±x, Höhe Mitte; Tasterkappe Ø7 durch die Rückwand
Y_WO, Y_WI = HY0, HY0 + WALL               # Rückwand außen/innen (-61 / -58,5)
def ycyl(y0, y1, r, x, z, seg=48):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])

def taster_halter(x):
    """Tasche an der Rückwand innen: Kragenkammer, Schalterkammer 6,3², Mittelsteg vorne (Beinchen links/rechts vorbei)."""
    z = BTN_Z
    zt = PLATE[0] + 0.01                                                      # hängt an der Platte
    y0 = HY0 + WALL + 0.4                                                     # Plattenkante
    outer = box(x-5.4, x+5.4, y0, Y_WI+1.4, z-5.4, zt) + box(x-4.2, x+4.2, Y_WI+1.3, Y_WI+7.3, z-5.4, zt)
    outer = outer - slab(CrossSection.circle(MOT_D/2+1.9, 96).translate(list(M)), z-6, zt+1)   # Luft zum Motor
    inner = box(x-4.5, x+4.5, Y_WI-0.1, Y_WI+1.3, z-10, PLATE[0]+1)      # Kragen Ø8,5, nach oben offen (Platte gleitet beim Einsetzen vorbei)
    inner += box(x-3.05, x+3.05, Y_WI+1.2, Y_WI+6.1, z-10, z+3.05)           # Schalter (Klemmsitz), von unten einschieben, oben Platte
    inner += box(x-4.3, x+4.3, Y_WI+6.0, Y_WI+7.5, z-10, z+10) - box(x-2.2, x+2.2, Y_WI+6.0, Y_WI+7.5, z-5.4, PLATE[0]+0.5)   # vorne nur Mittelsteg bis zur Platte
    return outer - inner

def taster_kappe_local():
    """Kappe entlang +y gedruckt stehend: außen Ø7 gewölbt, Schaft in der Wand, Kragen Ø8,5 innen."""
    c = Manifold.cylinder(1.0, 4.25, 4.25, 64)                               # Kragen (innen, liegt an der Wand)
    c += Manifold.cylinder(WALL + 1.0, 3.45, 3.45, 64).translate([0, 0, 1.0])   # Schaft durch die Wand
    c += Manifold.cylinder(0.8, 3.45, 2.6, 64).translate([0, 0, WALL + 2.0])    # Rundung außen
    return c

def taster_kappe(x):
    k = taster_kappe_local().rotate([90, 0, 0])                              # +z -> -y (nach außen)
    return k.translate([x, Y_WI + 1.0, BTN_Z])

# ---------------- Kopfschale ----------------
def head_outer():
    lo = slab(rrect(-HX, HX, HY0, HY1, R_V), HZ_SEAM, CH_Z)
    top = slab(rrect(-HX+CH_SIDE, HX-CH_SIDE, HY0+CH_SIDE, HY1-CH_FRONT, R_V-CH_SIDE+1), HZ_TOP-0.01, HZ_TOP)
    return Manifold.batch_hull([lo, top])

def head_cavity():
    w = WALL
    lo = slab(rrect(-HX+w, HX-w, HY0+w, HY1-w, R_V-w), HZ_SEAM-1, CH_Z)
    # Innenfläche der Fasen: ~gleiche Wandstärke
    zi = TOP_IN
    k = (zi - CH_Z)/(HZ_TOP - CH_Z)
    sx = HX - CH_SIDE*k - w/np.cos(np.arctan(CH_SIDE/(HZ_TOP-CH_Z)))
    yf = HY1 - CH_FRONT*k - w*np.sqrt(2)
    yb = HY0 + CH_SIDE*k + w/np.cos(np.arctan(CH_SIDE/(HZ_TOP-CH_Z)))
    top = slab(rrect(-sx, sx, yb, yf, max(R_V-w-CH_SIDE*k, 1.5)), zi-0.01, zi)
    return Manifold.batch_hull([lo, top])

def kopfschale():
    outer = head_outer()
    s = outer - head_cavity()
    for sx in (-1, 1):                                                       # Daumentaster
        s -= ycyl(Y_WO-1, Y_WI+0.1, 3.7, sx*BTN_X, BTN_Z, 64)
        s -= box(sx*BTN_X-4.5, sx*BTN_X+4.5, Y_WI-0.3, Y_WI+1.3, BTN_Z-4.5, BTN_Z+4.5)   # Kragenkammer auch in der Eckrundung
    # Lagerdom Lenksäule
    s += zcyl(8.0, 7.0, TOP_IN+0.5)
    s -= zcyl(6.2, 5.0, HZ_TOP+1)
    # Säulen
    for (x, y) in PILLARS:
        s += zcyl(4.0, PLATE[1]+0.0, TOP_IN+0.5, x, y) ^ outer
        s -= screw_hole(x, y, PLATE[1], 10.0, up=True)          # M3 von unten, 3 mm Einführung Ø3,2 dann Ø2,5
    # Achse Zwischenrad: Senkkopf M3 von oben
    s -= zcyl(1.7, LB[1], HZ_TOP+1, *I, 32)
    s -= Manifold.cylinder(1.75, 1.7, 3.3, 32).translate([I[0], I[1], HZ_TOP-1.74])
    # Rennstreifen oben
    for sx in (-7.0, 7.0):
        s -= slab(rrect(sx-2.5, sx+2.5, HY0+CH_SIDE+3, HY1-CH_FRONT-3, 2.4), HZ_TOP-0.8, HZ_TOP+1)
    # Lüftungsschlitze seitlich (hinten), schräg
    for side in (-1, 1):
        for k in range(4):
            yc = -46.0 + k*6.0
            g = box(-0.6, 1.2, -1.2, 1.2, -9, 9).rotate([30, 0, 0]).translate([side*(HX-0.6) - (0.6 if side > 0 else -0.6) + (0 if side > 0 else 0), yc, -6.0])
            g = box(-1.0, 1.0, -1.2, 1.2, -9, 9).rotate([30, 0, 0]).translate([side*HX, yc, -6.0])
            s -= g
    # Lichtleiste vorne
    s -= box(-14, 14, HY1-1.0, HY1+1, -9.0, -6.5)
    return s

# ---------------- Getriebeplatte ----------------
def plate_outline():
    return rrect(-HX+WALL+0.4, HX-WALL-0.4, HY0+WALL+0.4, HY1-WALL-0.4, R_V-WALL)

def motor_hole(clear=0.15):
    return CrossSection.circle(MOT_D/2+clear, 96)
MOT_SCREWS = [(M[0]-MOT_HOLES/2, M[1]), (M[0]+MOT_HOLES/2, M[1])]

def lb_keepout():
    """Was die Dome nicht berühren dürfen: Motor mit Ring, Potis, Abzug-Schwenkbereich, Taster."""
    k = zcyl(MOT_D/2+2.2, -40, 1, *M, 96)
    k += zcyl(POT_R+0.8, -40, 1, W[0], W[1], 64)
    pk = xcyl(TPOT_FACE-12.0, TPOT_FACE+0.5, POT_R+0.5, *TP, 64)
    k += Manifold.batch_hull([pk, pk.translate([0, 0, -30])])               # Abzug-Poti inkl. Einschubweg von unten (v3.17)
    return k

def cavity_inset(g=0.3):
    hc = head_cavity(); r = hc
    for d in ([g,0,0],[-g,0,0],[0,g,0],[0,-g,0],[0,0,g],[0,0,-g]):
        r = r ^ hc.translate(d)
    return r

def getriebeplatte():
    p = slab(plate_outline(), *PLATE)
    hc_in = cavity_inset(0.3)                                                  # 0,3 mm Luft zur Schale
    for sx in (-1, 1):
        p += taster_halter(sx*BTN_X) ^ hc_in                                    # Daumentaster-Taschen unter der Platte
        p -= box(sx*BTN_X-4.6, sx*BTN_X+4.6, Y_WI-1, Y_WI+1.3, -40, PLATE[1]+1)  # Schlitz: Platte gleitet an den Tasterkappen vorbei
    # Motor 280er: Zentrierkragen unten, Lagerbund-Loch, 2 Schrauben M2,5 von oben in den Motor
    p += slab(CrossSection.circle(MOT_D/2+1.6, 96).translate(list(M)) ^ plate_outline().offset(-0.3, JoinType.Round, quality=24), PLATE[0]-4.0, PLATE[0]+0.01)
    p -= slab(motor_hole().translate(list(M)), PLATE[0]-5, PLATE[0])
    p -= zcyl(MOT_BOSS_D/2+0.3, PLATE[0]-1, 1, *M, 48)
    for (x, y) in MOT_SCREWS:
        p -= zcyl(1.45, PLATE[0]-1, 1, x, y, 24)                       # Durchgang M2,5
        p -= zcyl(2.6, PLATE[1]-1.0, PLATE[1]+1, x, y, 32)              # Kopf versenkt
    # Lenk-Poti
    p -= zcyl(3.65, -4, 1, *W)
    for a in (30, 210):
        px, py = polar(7.0, a); p -= zcyl(0.95, -1.0, 0.5, px, py, 16)     # Dübel (Filament 1,75)
    # Zwischenrad-Achse: Dom + Mutternfalle unten
    p += zcyl(4.5, -8.5, PLATE[0]+0.01, *I)
    p -= zcyl(1.7, -10, 1, *I, 32)
    p -= hexagon(5.6, 2.8, -8.6, *I, rot=30)
    # Säulen-Schrauben (von unten)
    for (x, y) in PILLARS:
        p -= zcyl(1.7, -4, 1, x, y, 24)
    # Dome für Kopfboden (darunter)
    # Dicke Dome Ø10 mit Fuß Ø15 an der Platte. Schraube M3×20: unten nur Durchgang (Dom wird zusammengedrückt),
    # Gewinde erst oben im Fuß/in der Platte -> der Dom kann nicht mehr abreißen.
    for (x, y) in LOWER_BOSSES:
        d = zcyl(LB_R, HZ_SEAM, PLATE[0]+0.01, x, y, 64)
        d += Manifold.batch_hull([zcyl(LB_R, PLATE[0]-LB_FOOT, PLATE[0]-LB_FOOT+0.01, x, y, 64), zcyl(LB_R+2.5, PLATE[0], PLATE[0]+0.01, x, y, 64)])
        p += (d - lb_keepout()) ^ hc_in
        p -= zcyl(1.7, HZ_SEAM-1, HZ_SEAM, x, y, 32)
        p -= screw_hole(x, y, HZ_SEAM, -HZ_SEAM-0.5, d_core=GRIP_CORE, up=True)   # ab Dom-Unterkante: 3 mm Ø3,2, dann Ø2,7 bis 0,5 unter Plattenoberseite
    return p

# ---------------- Lagerring (über Poti-Mutter) ----------------
TAB = 90.0
def lagerring():
    h = zcyl(8.0, 0.0, 4.6)
    h -= hexagon(10.15, 2.5, -0.1, *W, rot=0)
    h -= zcyl(3.75, 2.3, 5.0)
    for a in (30, 210):
        px, py = polar(7.0, a); h -= zcyl(0.95, -0.1, 2.0, px, py, 16)
    h += sector(7.9, 9.6, TAB-10, TAB+10, 2.6, 4.4)
    return h

# ---------------- Lenksäule (40Z + Welle) ----------------
def lenksaeule():
    g = slab(gear2d(Z_OUT, MOD), *LA)
    g += zcyl(6.0, LA[1]-0.01, HZ_TOP+0.7)
    g += hexagon(HEX_AF, (WHEEL_Z0+7.4) - (HZ_TOP+0.7), HZ_TOP+0.7, rot=30)
    g += zcyl(10.0, LA[0], LA[1])                      # Nabe im Zahnrad
    g -= zcyl(8.15, LA[0]-0.1, 5.0)                    # läuft auf dem Lagerring
    g -= sector(7.9, 9.95, TAB-110, TAB+110, LA[0]-0.1, 4.8)  # Anschlag ±100°, nach unten offen (kein Hinterschnitt)
    g -= zcyl(3.0, 4.9, 17.3, seg=96)                  # 6-mm-Rändelwelle (Presssitz, druckt eng)
    g -= Manifold.cylinder(0.8, 3.4, 3.0, 96).translate([0, 0, 4.9])   # Einführfase
    g -= screw_hole(0, 0, WHEEL_Z0+7.4, 6.2, up=False)  # M3 von oben (Lenkrad)
    return g

# ---------------- Zwischenrad / Ritzel ----------------
def zwischenrad():
    g = slab(gear2d(Z_SM, MOD), LA[0], LB[0]) + slab(gear2d(Z_BIG, MOD), LB[0], LB[1])
    g -= zcyl(1.7, 0, 13, seg=32)
    return g.translate([I[0], I[1], 0])

def ritzel():
    p = slab(gear2d(Z_PIN, MOD), *LB)
    p -= zcyl(0.97, LB[0]-1, LB[1]+1, seg=32)
    return p.translate([M[0], M[1], 0])

# ---------------- Lenkrad (oben) ----------------
R_RIM, R_TUBE = 31.0, 6.0
def lenkrad_local():
    hc = R_TUBE*np.sqrt(2)
    prof = CrossSection.batch_hull([CrossSection.circle(R_TUBE, 64).translate([R_RIM, hc]),
                                    CrossSection.square([0.6, 0.3]).translate([R_RIM-0.3, 0.0])])
    w = prof.revolve(240)
    hub_h = hc + R_TUBE - 0.5
    w += zcyl(12.0, 0, hub_h)
    for a in (0, 180, 270):                            # rechts, links, unten (zum Fahrer)
        sp = rrect(10.0, R_RIM-2, -4.0, 4.0, 1.0)
        spk = slab(sp, 0, hc+1.5)
        # obere Kanten verrunden
        prof2 = CrossSection.square([8.0, hc+1.5]).translate([-4.0, 0]).offset(-2.2, JoinType.Round, quality=24).offset(2.2, JoinType.Round, quality=24)
        prof2 = prof2 ^ CrossSection.square([8.0, hc+1.5]).translate([-4.0, 0]) + CrossSection.square([8.0, 3]).translate([-4.0, 0])
        spk = perm_xyz(prof2.extrude(R_RIM-12.0).translate([0, 0, 10.0]), [2, 0, 1], False)
        w += spk.rotate([0, 0, a])
    w -= hexagon(HEX_AF+0.2, 7.6, -0.1, rot=30)       # Sechskant-Aufnahme unten
    w -= zcyl(1.7, 0, hub_h+1, seg=32)
    w -= Manifold.cylinder(1.8, 1.7, 3.4, 32).translate([0, 0, hub_h-1.79])
    # Hupen-Ring oben + Mittenmarke vorne
    w -= (zcyl(9.0, hub_h-0.6, hub_h+1) - zcyl(7.8, hub_h-1, hub_h+2))
    w -= box(-1.0, 1.0, R_RIM-1.5, R_RIM+R_TUBE+1, hc+R_TUBE-0.7, hc+R_TUBE+2)
    return w

def lenkrad():
    return lenkrad_local().translate([0, 0, WHEEL_Z0])

# ---------------- Kopfboden ----------------
SLOT = (-4.3, 4.6, TP[0]-6.6, TP[0]+6.6)
# Abzug-Rückstellung: zwei angedruckte Zickzack-Federn im Kopfboden (vorne/hinten am Flügel)
FIN_X = (4.0, 10.2); FIN_T = 2.4                       # Flügel am Abzug (x-Bereich, Dicke in y)
FIN_Z = (-24.0, -15.0)
ZZ_X = (5.0, 13.0)                                     # Federbalken in x (8 mm frei)
ZZ_T, ZZ_GAP, ZZ_N = 0.8, 0.8, 5                       # Balkendicke, Spalt, Anzahl Balken
ZZ_PAD = 1.2                                           # Druckplatte am Flügel
ZZ_PRE = 0.3                                           # Vorspannung je Seite
ZZ_TOP = HZ_SEAM + 3.5                                 # Federoberkante (-19), Federhöhe 6,5
TRAVEL = 10.4                                          # Abzugweg ±Grad (Anschlag im Fenster)
def grip_top_outline():
    return rrect(-16.0, 16.0, -58.0, -26.0, 9.0)

def _zz_one(face_y, direction):
    """Zickzack-Feder: Druckplatte bei face_y (Fläche zum Flügel), wächst in 'direction' (±1) weg vom Flügel."""
    d = direction; parts = Manifold()
    x0, x1 = ZZ_X
    y = face_y - d*ZZ_PRE                                # Vorspannung: Platte ragt etwas in den Flügel
    def yb(a, b): return (min(a, b), max(a, b))
    p0, p1 = yb(y, y + d*ZZ_PAD); parts += box(x0-0.6, x1+0.6, p0, p1, HZ_BOT, ZZ_TOP)
    y += d*ZZ_PAD
    side = 0
    for k in range(ZZ_N):
        g0, g1 = yb(y, y + d*ZZ_GAP)                    # Bogen über den Spalt
        bx = (x0-0.6, x0+0.2) if side == 0 else (x1-0.2, x1+0.6)
        parts += box(bx[0], bx[1], g0, g1 + (0.01 if d > 0 else 0) - (0.01 if d < 0 else 0), HZ_BOT, ZZ_TOP)
        y += d*ZZ_GAP
        b0, b1 = yb(y, y + d*ZZ_T); parts += box(x0-0.6, x1+0.6, b0, b1, HZ_BOT, ZZ_TOP)
        # Bogen muss Platte/Balken davor berühren
        parts += box(bx[0], bx[1], min(g0, g1)-0.01, max(g0, g1)+0.01, HZ_BOT, ZZ_TOP)
        y += d*ZZ_T; side ^= 1
    # letzter Bogen zum Anker
    g0, g1 = yb(y, y + d*ZZ_GAP)
    bx = (x0-0.6, x0+0.2) if side == 0 else (x1-0.2, x1+0.6)
    parts += box(bx[0], bx[1], g0-0.01, g1+0.01, HZ_BOT, ZZ_TOP)
    return parts, y + d*ZZ_GAP

def zz_span():
    ty = TP[0]
    _, yb_ = _zz_one(ty - FIN_T/2, -1); _, yf_ = _zz_one(ty + FIN_T/2, +1)
    return yb_, yf_

def zickzack_federn():
    ty = TP[0]
    a, _ = _zz_one(ty - FIN_T/2, -1); c, _ = _zz_one(ty + FIN_T/2, +1)
    return a + c

def kopfboden():
    b = slab(rrect(-HX, HX, HY0, HY1, R_V), HZ_BOT, HZ_SEAM)
    # Fase unten
    b = b ^ Manifold.batch_hull([slab(rrect(-HX+1.5, HX-1.5, HY0+1.5, HY1-1.5, R_V-1.5), HZ_BOT, HZ_BOT+0.01),
                                 slab(rrect(-HX, HX, HY0, HY1, R_V), HZ_BOT+1.5, HZ_SEAM)])
    # Öffnung zum Griff + Motor
    # Öffnung = ganzer Griff-Innenquerschnitt: Platz für Kabel neben und vor dem Motor
    gi = G_RX - G_WALL - 0.5
    op = rrect(-gi, gi, GRIP_TOP_C[1]-gi, GRIP_TOP_C[1]+gi, 6.0) + CrossSection.circle(MOT_D/2+0.6, 96).translate(list(M))
    _, Bk = fillet_cavity()
    op = op + rrect(-(FIL_W - G_WALL), FIL_W - G_WALL, GRIP_TOP_C[1] + gi - 4.0, Bk[0], 2.0)
    for (x, y) in GRIP_BOSSES:
        op = op - CrossSection.circle(4.6, 32).translate([x, y])
    b -= slab(op, HZ_BOT-1, HZ_SEAM+1)
    # Schrauben zur Getriebeplatte (von unten, Senkung)
    for (x, y) in LOWER_BOSSES:
        b -= zcyl(1.7, HZ_BOT-1, HZ_SEAM+1, x, y, 24)
        b -= zcyl(3.1, HZ_BOT-1, HZ_BOT+1.6, x, y, 32)
    # Schrauben zum Griff (von oben) – in Richtung der Griffachse (12°), Auflage senkrecht zur Schraube
    b -= grip_screw_cuts()
    # Schlitz für den Abzug (Nabe passt von unten durch)
    b -= box(SLOT[0], SLOT[1], SLOT[2], SLOT[3], HZ_BOT-1, HZ_SEAM+1)
    # Halteplatte Abzug-Poti (x TPOT_FACE .. +HP_T) mit U-Schlitz, unten beidseitig ausgerundet
    hp = box(TPOT_FACE, TPOT_FACE+HP_T, TP[0]-8.0, TP[0]+8.0, HZ_SEAM-0.01, TP[1]+5.0)
    for xe, sg in ((TPOT_FACE+HP_T, 1), (TPOT_FACE, -1)):
        f = box(min(xe, xe+sg*HP_FIL), max(xe, xe+sg*HP_FIL), TP[0]-8.0, TP[0]+8.0, HZ_SEAM-0.01, HZ_SEAM+HP_FIL)
        hp += f - ycyl(TP[0]-9.0, TP[0]+9.0, HP_FIL, xe+sg*HP_FIL, HZ_SEAM+HP_FIL, 48)
    hp -= box(TPOT_FACE-HP_FIL-1, TPOT_FACE+HP_T+HP_FIL+1, TP[0]-3.7, TP[0]+3.7, TP[1], TP[1]+10) + xcyl(TPOT_FACE-HP_FIL-1, TPOT_FACE+HP_T+HP_FIL+1, 3.7, *TP, 32)
    hp += box(TPOT_FACE-2.0, TPOT_FACE+HP_T, TP[0]-8.0, TP[0]+8.0, HZ_SEAM-0.01, HZ_SEAM+2.5)
    hp -= xcyl(TPOT_FACE-9.5, TPOT_FACE+0.1, POT_R+0.5, *TP)
    b += hp
    # Tasche für den TPU-Block (Flügel schwingt darin), Rahmenwände an den Enden
    ylo, yhi = TB_Y
    b -= box(ZZ_X[0]-0.6, ZZ_X[1]+0.6, ylo, yhi, HZ_BOT-1, HZ_SEAM+1)
    b += box(ZZ_X[0]-0.6, ZZ_X[1]+0.6, ylo-1.6, ylo, HZ_SEAM-0.01, ZZ_TOP)
    b += box(ZZ_X[0]-0.6, ZZ_X[1]+0.6, yhi, yhi+1.6, HZ_SEAM-0.01, ZZ_TOP)
    b += box(ZZ_X[0]-0.6, ZZ_X[1]+0.6, ylo-0.01, ylo+1.0, HZ_BOT, HZ_BOT+TB_LEDGE)   # Auflage-Leisten
    b += box(ZZ_X[0]-0.6, ZZ_X[1]+0.6, yhi-1.0, yhi+0.01, HZ_BOT, HZ_BOT+TB_LEDGE)
    return b

# ---------------- TPU-Rückstellblock (ersetzt die Zickzack-Federn) ----------------
TB_Y = (4.1, 25.9)                                     # Tasche im Kopfboden (y)
TB_WALL = {"weich": 0.8, "mittel": 1.0, "hart": 1.2}    # Biegewand-Stärke
TB_PRE = 0.2                                           # Vorspannung je Seite (kein Spiel in der Mitte)
TB_LEDGE = 1.0                                         # Auflage-Leiste im Kopfboden unter den Außenwänden
TB_NUB = 2.6                                           # Länge Druckzapfen (Wand bleibt > Abzugweg vom Flügel weg)
def tpu_block(t=1.0):
    """Ein Teil: zwei Biegerahmen vorn/hinten, Druckzapfen mittig am Flügel, Steg am +x-Ende.
    Liegt unten auf zwei Leisten im Kopfboden, wird von oben eingedrückt (Presssitz in y). Druck in TPU 85A, 100 % Füllung."""
    ty = TP[0]; x0, x1 = ZZ_X[0]-0.5, ZZ_X[1]+0.5           # 4.5..13.5 (0,1 Luft je Seite)
    z0, z1 = HZ_BOT+TB_LEDGE, ZZ_TOP
    col = 1.0; xc = (x0+col + x1-col)/2                     # Mitte der Biegewand
    blk = Manifold()
    for d, face, yend in ((-1, ty-FIN_T/2, TB_Y[0]), (+1, ty+FIN_T/2, TB_Y[1])):
        tip = face - d*TB_PRE                               # Zapfen drückt 0,2 in den Flügel
        wi = tip + d*TB_NUB                                 # Innenseite der Biegewand (zum Flügel)
        def yb(a, c): return min(a, c), max(a, c)
        # Rahmen: Außenwand an der Taschenwand, Biegewand innen, Säulen an den x-Enden
        a0, a1 = yb(yend, wi)
        frame = box(x0, x1, a0, a1, z0, z1)
        h0, h1 = yb(yend - d*1.2, wi + d*t)
        frame -= box(x0+col, x1-col, h0, h1, z0-1, z1+1)
        # Druckzapfen mit Fase unten (Einführen des Flügels)
        n0, n1 = yb(tip, wi + d*0.01)
        nub = Manifold.batch_hull([box(xc-1.0, xc+1.0, n0, n1, z0+2.0, z1),
                                    box(xc-1.0, xc+1.0, *yb(wi - d*0.8, wi + d*0.01), z0, z0+0.01)])
        blk += frame + nub
    # Steg am +x-Ende (über den Säulen) verbindet beide Rahmen
    blk += box(x1-col, x1, ty-FIN_T/2-TB_NUB, ty+FIN_T/2+TB_NUB, z0, z1)
    return blk

# ---------------- Stimmgabelfeder (Abzug-Rückstellung) ----------------
PIN_R = 5.0
def feder_profile():
    py = TP[0]; pz = TP[1] + PIN_R                     # Stift oberhalb der Achse
    base = rrect(py-6.3, py+6.3, HZ_SEAM-1.5, HZ_SEAM+2.5, 1.0)
    t = 1.6; gap = 1.05; free = 0.9                     # Zinkenstärke, halbe Stiftbreite, Federweg bis Anschlag
    zt = pz + 3.5
    back = rrect(py-gap-t, py-gap, HZ_SEAM+2.0, zt, 0.7)
    front = rrect(py+gap, py+gap+t, HZ_SEAM+2.0, zt, 0.7)
    sb = rrect(py-gap-t-free-2.5, py-gap-t-free, HZ_SEAM+2.0, pz+1.5, 0.7)    # Anschläge (starr)
    sf = rrect(py+gap+t+free, py+gap+t+free+2.5, HZ_SEAM+2.0, pz+1.5, 0.7)
    prof = base + back + front + sb + sf
    prof = prof.offset(0.8, JoinType.Round, quality=16).offset(-0.8, JoinType.Round, quality=16)
    return prof

def stimmgabelfeder():
    return yz_extrude(feder_profile(), *FB_X)

# ---------------- Abzug ----------------
def abzug(angle=0.0):
    ty, tz = TP
    x0, x1 = TRIG_X
    q = 48
    hub = CrossSection.circle(6.0, q).translate([ty, tz])
    cy, cz, RO, RI = ty-4.0, tz-29.0, 12.5, 8.3        # Fingerring 1 cm näher am Griff
    ring = CrossSection.circle(RO, q*2).translate([cy, cz]) - CrossSection.circle(RI, q*2).translate([cy, cz])
    a = np.radians(np.linspace(222, 318, 20))
    ring = ring - CrossSection([[(cy, cz)] + [(cy + 30*np.cos(t), cz + 30*np.sin(t)) for t in a]])
    arm = CrossSection([[(ty-4.0, tz), (ty+4.0, tz), (ty+4.0, HZ_BOT-1.5), (cy+5.5, cz+RO-1.5), (cy-7.0, cz+RO-1.5), (ty-4.0, HZ_BOT-1.5)][::-1]])
    prof = hub + arm + ring
    prof = prof.offset(1.8, JoinType.Round, quality=24).offset(-1.8, JoinType.Round, quality=24)
    prof = prof.offset(-1.2, JoinType.Round, quality=24).offset(1.2, JoinType.Round, quality=24)
    T = x1 - x0; t = Manifold()
    for a0, a1, off in [(0.0, 0.45, -1.1), (0.45, 1.0, -0.45), (1.0, T-1.0, 0.0), (T-1.0, T-0.45, -0.45), (T-0.45, T, -1.1)]:
        p = prof if off == 0 else prof.offset(off, JoinType.Round, quality=24)
        t += yz_extrude(p, x0+a0, x0+a1)
    t += yz_extrude(hub, x0, x1)
    # Flügel für die Federn (+x-Seite), oben mit Keil, damit er die Federn beim Einsetzen beiseite drückt
    fin = box(x1-0.5, FIN_X[1], ty-FIN_T/2, ty+FIN_T/2, FIN_Z[0], FIN_Z[1]-1.2)
    fin += Manifold.batch_hull([box(x1-0.5, FIN_X[1], ty-FIN_T/2, ty+FIN_T/2, FIN_Z[1]-1.21, FIN_Z[1]-1.2),
                                box(x1-0.5, FIN_X[1], ty-0.3, ty+0.3, FIN_Z[1]-0.01, FIN_Z[1])])
    t += fin
    t -= xcyl(x0-1, x1+1, POT_SHAFT_R, ty, tz, 96)     # 6-mm-Rändelwelle, Presssitz
    t -= Manifold.cylinder(0.8, 3.4, 3.0, 96).rotate([0, 90, 0]).translate([x0-0.01, ty, tz])   # Einführfase
    t -= xcyl(x0-1, TPOT_FACE+POT_BUSH_L+0.6, 3.9, ty, tz, 64)                               # v3.7: Freigang für das Poti-Gewinde
    for k in range(3):                                  # Griffrillen Gas-Seite
        ang = np.radians(160 + k*14)
        t -= xcyl(x0-1, x1+1, 0.7, cy + (RI+0.2)*np.cos(ang), cz + (RI+0.2)*np.sin(ang), 16)
    if angle:
        t = t.translate([0, -ty, -tz]).rotate([angle, 0, 0]).translate([0, ty, tz])
    return t

# ---------------- Griff ----------------
G_TILT, G_LEN = 12.0, 86.0
G_RX, G_RY, G_WALL = 17.5, 17.5, 2.2      # Griff 35 × 35, nur an den Schraubdomen verstärkt
GRIP_TOP_C = (0.0, -42.0)
def grip_xf(m):
    return m.rotate([-G_TILT, 0, 0]).translate([GRIP_TOP_C[0], GRIP_TOP_C[1], HZ_BOT]).translate([0, -G_LEN*np.sin(np.radians(G_TILT))*0, 0])

def grip_local_to_global(m):
    # lokales z=0 ist Griffboden; Oberkante (z=G_LEN) liegt bei HZ_BOT über GRIP_TOP_C
    a = np.radians(G_TILT)
    m = m.translate([0, 0, -G_LEN])                     # Oberkante auf z=0
    m = m.rotate([-G_TILT, 0, 0])
    return m.translate([GRIP_TOP_C[0], GRIP_TOP_C[1], HZ_BOT])

GRIP_BOSSES_L = [(14.0, 13.5), (-14.0, 13.5), (14.0, -13.5), (-14.0, -13.5)]
GRIP_TOP_R, GRIP_BLEND = 5.0, 24.0                  # Eckradius oben am Griff, Übergangslänge nach unten
GRIP_CORE = 2.7                                     # Kernloch Griff (2,5 war zu eng)
CAP_BOSSES_L = [(11.0, 12.0), (-11.0, -12.0)]       # Bodendeckel: 2 Schrauben M3 von unten
CAP_T = 2.2                                         # Bodendeckel-Stärke (= alter Griffboden)
def _gl(p, zl):
    m = Manifold.cube([0.01, 0.01, 0.01]).translate([p[0], p[1], zl])
    b = grip_local_to_global(m).bounding_box()
    return (b[0], b[1])
GRIP_BOSSES = None

GRIP_RAILS = True    # Führungsschienen für den Elektronik-Schlitten
SL_RAIL_TOP = 54.0
SL_STOP = 52.3                                       # Schienen oben zu: Schlitten-Kanten enden bei 52,0
SL_TOP = 76.0                                        # Griffleiste endet unter dem 280er
def schlitten():
    """Elektronik-Schlitten (Griff-lokal, wie griff() vor dem -6-Versatz).
    Vorderseite y=+1.4 (Druckseite unten). ESP in Tasche, DRV8833 vorne oben, Elko hinten."""
    z0 = 2.4
    # Seitenkanten (laufen in den Griffschienen)
    sl = box(-11.0, 11.0, -2.6, 1.4, z0, 27.0) - box(-9.15, 9.15, -0.6, 1.5, z0-1, 25.7)
    # Lippen über der Platinenkante (Platine 18 breit, y -0.6..0.6)
    for s_ in (-1, 1):
        sl += box(min(s_*8.6, s_*9.2), max(s_*8.6, s_*9.2), 0.75, 1.4, z0, 25.7)
        sl += box(min(s_*7.6, s_*7.9), max(s_*7.6, s_*7.9), -0.6, -0.35, 4.0, 7.0)   # Klemmnoppe
    # Fenster hinter dem ESP (Lötstellen stehen nach hinten über)
    sl -= box(-7.6, 7.6, -3, -0.5, 4.0, 24.0)
    # DRV-Feld: Platte y -0.6..1.4, Kanten weiter in den Schienen
    sl += box(-11.0, 11.0, -0.6, 1.4, 27.0, 52.0)
    sl += box(-11.0, -9.6, -2.6, 1.4, 27.0, 52.0) + box(9.6, 11.0, -2.6, 1.4, 27.0, 52.0)
    # Elko-Mulde hinten (stehend, bis Ø10)
    tr = box(-6.4, 6.4, -6.2, -0.5, 30.0, 50.0) - zcyl(5.2, 29, 51, 0, -5.9)
    sl += tr
    # Kabeldurchführung vorne <-> hinten
    sl -= box(-3.0, 3.0, -3, 2, 50.5, 51.8) 
    sl -= box(-8.6, -6.6, -3, 2, 29.0, 34.0)
    sl -= box(6.6, 8.6, -3, 2, 29.0, 34.0)
    # Griffleiste nach oben bis unter den Kopfboden
    sl += box(-3.0, 3.0, -0.6, 1.4, 51.0, SL_TOP)
    sl += box(-6.0, 6.0, -0.6, 1.4, SL_TOP-4, SL_TOP)
    return sl

def schlitten_global():
    return grip_local_to_global(schlitten().translate([0, 0, -6.0]))

def _grip_section():
    return rrect(-G_RX, G_RX, -G_RY, G_RY, 9.0)

ERGO_RIDGES, ERGO_RIDGE_H, ERGO_RIDGE_W = (64.0, 45.0, 26.0), 2.6, 6.5   # Fingerstege (lokal z), Höhe, halbe Breite
ERGO_PALM_Z, ERGO_PALM_L, ERGO_PALM_H = 46.0, 32.0, 2.4                     # Handballen-Wölbung hinten
def _grip_outer():
    rx, ry = G_RX, G_RY
    L = G_LEN + 6.0
    sec = _grip_section()
    outer = slab(sec, 0, L + 8.0)                                  # über die waagrechte Schnittebene hinaus
    outer += Manifold.batch_hull([slab(rrect(-rx-1.5, rx+1.5, -ry-1.5, ry+1.5, 10.0), 0, 1.5),
                                  slab(sec, 6.0, 6.01)])         # Knauf
    # Ergonomie: Fingerstege vorne (dazwischen Mulden für Mittel-, Ring- und kleinen Finger), Handballen-Wölbung hinten
    zs = np.arange(8.0, 80.01, 1.0)
    fr = lambda z: sum(ERGO_RIDGE_H*np.cos(np.clip((z-zr)/ERGO_RIDGE_W, -1, 1)*np.pi/2)**2 for zr in ERGO_RIDGES)
    pb = lambda z: ERGO_PALM_H*np.cos(np.clip((z-ERGO_PALM_Z)/ERGO_PALM_L, -1, 1)*np.pi/2)**2
    for z0, z1 in zip(zs[:-1], zs[1:]):
        for f, sgn in ((fr, 1), (pb, -1)):
            a0, a1 = f(z0), f(z1)
            if a0 < 0.02 and a1 < 0.02: continue
            outer += Manifold.batch_hull([slab(sec.translate([0, sgn*a0]), z0, z0+0.01), slab(sec.translate([0, sgn*a1]), z1-0.01, z1)])
    # Ecken oben runder auffüllen (Eckradius 9 -> GRIP_TOP_R), weich eingeblendet: Schrauben ganz im Material
    zb = L - 6.0 - 17.0
    zs2 = np.linspace(zb - GRIP_BLEND, zb, 23)
    rr = lambda z: 9.0 - (9.0 - GRIP_TOP_R)*(0.5 - 0.5*np.cos(np.pi*np.clip((z-(zb-GRIP_BLEND))/GRIP_BLEND, 0, 1)))
    for z0, z1 in zip(zs2[:-1], zs2[1:]):
        outer += Manifold.batch_hull([slab(rrect(-rx, rx, -ry, ry, rr(z0)), z0, z0+0.01), slab(rrect(-rx, rx, -ry, ry, rr(z1)), z1-0.01, z1)])
    outer += slab(rrect(-rx, rx, -ry, ry, GRIP_TOP_R), zb, L + 8.0)
    return outer

def _grip_cavity():
    rx, ry, w = G_RX, G_RY, G_WALL
    return slab(rrect(-rx+w, rx-w, -ry+w, ry-w, 9.0-w), -1, G_LEN + 12)

def griff_local():
    """Griff ohne Boden (lokal, vor dem -6-Versatz). Wird kopfüber gedruckt."""
    rx, ry, w = G_RX, G_RY, G_WALL
    L = G_LEN + 6.0
    outer = _grip_outer()
    g = outer - _grip_cavity()
    g -= slab(rrect(-rx-3, rx+3, -ry-3, ry+3, 10), -1, CAP_T)          # unten offen: Deckel separat
    # Schienen für den Elektronik-Schlitten
    for s in ((-1, 1) if GRIP_RAILS else ()):
        rail = box(min(s*10.0, s*(rx-0.5)), max(s*10.0, s*(rx-0.5)), -4.0, 2.8, CAP_T, SL_RAIL_TOP)
        rail -= box(min(s*9.0, s*11.3), max(s*9.0, s*11.3), -2.85, 1.65, CAP_T-1, SL_STOP)        # oben zu: Anschlag
        rail -= Manifold.batch_hull([box(min(s*9.0, s*11.3), max(s*9.0, s*11.3), -2.85, 1.65, CAP_T+1.0, CAP_T+1.01),
                                     box(min(s*9.0, s*11.9), max(s*9.0, s*11.9), -3.45, 2.25, CAP_T-0.5, CAP_T-0.49)])   # Einführschräge unten
        rail += Manifold.batch_hull([box(min(s*10.0, s*(rx-0.5)), max(s*10.0, s*(rx-0.5)), -4.0, 2.8, SL_RAIL_TOP-0.01, SL_RAIL_TOP),
                                     box(min(s*(rx-w), s*(rx-0.5)), max(s*(rx-w), s*(rx-0.5)), -4.0, 2.8, SL_RAIL_TOP+6.5, SL_RAIL_TOP+6.51)])
        g += rail ^ outer
    # Schraubdome oben (M3 von oben durch den Kopfboden), dick: Ø8, Loch nach Regel
    for (x, y) in GRIP_BOSSES_L:
        d = zcyl(4.0, L-6-16.0, L+8, x, y)
        d += Manifold.batch_hull([zcyl(4.0, L-6-16.0, L-6-15.99, x, y), zcyl(0.5, L-6-16.0-5.0, L-6-16.0-4.99, x*1.12, y*1.12)])
        g += d ^ outer
        pz = grip_local_to_global(Manifold.cube([0.001]*3).translate([x, y, L-6.0])).bounding_box()[2]
        zc = L - (pz - HZ_BOT)/np.cos(np.radians(G_TILT))          # Höhe der Schnittebene an diesem Dom (lokal)
        g -= screw_hole(x, y, zc, 14.0, d_core=GRIP_CORE, up=False)
        g -= zcyl(1.6, zc, L+9, x, y, 32)                            # oberhalb der Schnittebene frei
    # Dome unten für den Bodendeckel (M3 von unten), 45°-Übergang zur Wand
    for (x, y) in CAP_BOSSES_L:
        d = zcyl(3.6, CAP_T, CAP_T+12.0, x, y)
        d += Manifold.batch_hull([zcyl(3.6, CAP_T+11.99, CAP_T+12.0, x, y), zcyl(0.5, CAP_T+25.0, CAP_T+25.01, x*1.3, y*1.3)])
        g += d ^ outer
        g -= screw_hole(x, y, CAP_T, 11.0, d_core=GRIP_CORE, up=True)
    return g

FIL_R, FIL_H, FIL_W = 16.0, 7.0, 11.0        # Kabel-Rundung vorne: Radius, Kanaltiefe, halbe Breite
def _yz_prism(pts, x0, x1):
    P2 = [(float(y), float(z)) for (y, z) in pts]
    area = sum(P2[i][0]*P2[(i+1) % len(P2)][1] - P2[(i+1) % len(P2)][0]*P2[i][1] for i in range(len(P2)))
    if area < 0: P2 = P2[::-1]
    cs = CrossSection([P2])
    return perm_xyz(cs.extrude(x1 - x0).translate([0, 0, x0]), [2, 0, 1], False)

def _fillet_geom():
    t = np.radians(G_TILT); n = np.array([np.cos(t), -np.sin(t)])
    p0 = np.array([GRIP_TOP_C[1] + G_RY, HZ_BOT]); R = FIL_R
    c = np.array([p0[0] + R*(1 - np.sin(t))/np.cos(t), HZ_BOT - R])
    return t, n, p0, c, R

def fillet_solid():
    t, n, p0, c, R = _fillet_geom()
    T1 = np.array([c[0], HZ_BOT]); T2 = c - R*n
    tri = _yz_prism([p0 + np.array([0, 0.5]), T1 + np.array([0, 0.5]), T2, p0 - np.array([np.sin(t), np.cos(t)])*R*1.2 - n*3], -FIL_W, FIL_W)
    cyl = Manifold.cylinder(2*FIL_W + 2, R, R, 128).rotate([0, 90, 0]).translate([-FIL_W - 1, c[0], c[1]])
    # nur der Bereich vor der Griff-Außenfläche
    keep = _yz_prism([p0 + np.array([0, 1]), p0 + np.array([40, 1]), p0 + np.array([40, -40]), p0 + np.array([-40*np.tan(t), -40])], -FIL_W, FIL_W)
    return (tri - cyl) ^ keep

def fillet_cavity():
    t, n, p0, c, R = _fillet_geom(); w = G_WALL; h = FIL_H
    it = np.array([p0[0] - w/np.cos(t), HZ_BOT])
    A = np.array([it[0] - h*np.tan(t), HZ_BOT - h]); B = np.array([A[0] + h, HZ_BOT])
    back = np.array([-4.0, 0.0])
    return _yz_prism([A + back, A, B + np.array([0, 1.0]), it + back + np.array([0, 1.0])], -(FIL_W - w), FIL_W - w), B

def griff():
    gg = grip_local_to_global(griff_local().translate([0, 0, -6.0]))
    gg += fillet_solid()
    cav, _ = fillet_cavity()
    gg -= cav                                                     # Kabelkanal aus dem Griff nach vorne
    return gg ^ box(-60, 60, -150, 60, -200, HZ_BOT)             # oben waagrecht, plan auf dem Druckbett

def bodendeckel_local():
    """Boden mit Knauf-Rand, USB-C-Fenster und Steckrand; 2 Schrauben M3 von unten."""
    rx, ry, w = G_RX, G_RY, G_WALL
    c = _grip_outer() ^ slab(rrect(-rx-3, rx+3, -ry-3, ry+3, 10), 0, CAP_T)
    lip = slab(rrect(-rx+w+0.25, rx-w-0.25, -ry+w+0.25, ry-w-0.25, 9.0-w-0.25), CAP_T-0.01, CAP_T+2.0)
    lip -= slab(rrect(-rx+w+1.6, rx-w-1.6, -ry+w+1.6, ry-w-1.6, 9.0-w-1.6), CAP_T-1, CAP_T+3)
    for s in (-1, 1):                                              # Platz für Schienen
        lip -= box(min(s*9.5, s*(rx)), max(s*9.5, s*(rx)), -4.4, 3.2, CAP_T-1, CAP_T+3)
    for (x, y) in CAP_BOSSES_L:
        lip -= zcyl(4.1, CAP_T-1, CAP_T+3, x, y)
    c += lip
    c -= slab(rrect(-4.6, 4.6, 2.2-1.8, 2.2+1.8, 1.6), -1, CAP_T+3)     # USB-C-Fenster: nur Steckerhülse (9,2 × 3,6)
    for (x, y) in CAP_BOSSES_L:
        c -= zcyl(1.7, -1, CAP_T+1, x, y, 32)                          # Durchgang M3
        c -= Manifold.cylinder(1.6, 3.1, 1.7, 32).translate([x, y, -0.01])   # Senkung
    return c

def bodendeckel():
    return grip_local_to_global(bodendeckel_local().translate([0, 0, -6.0]))

def grip_screw_cuts():
    """Durchgang Ø3,4 und Kopfauflage Ø6,4 entlang der Griffachse, für den Kopfboden."""
    L = G_LEN + 6.0; cuts = Manifold()
    for (x, y) in GRIP_BOSSES_L:
        pz = grip_local_to_global(Manifold.cube([0.001]*3).translate([x, y, L-6.0])).bounding_box()[2]
        zc = L - (pz - HZ_BOT)/np.cos(np.radians(G_TILT))          # Griff-Oberkante an diesem Dom (lokal)
        t = (HZ_SEAM - HZ_BOT)/np.cos(np.radians(G_TILT))          # Kopfboden-Dicke entlang der Achse
        c = zcyl(1.7, zc-1, zc+t+1, x, y, 32)
        c += zcyl(3.2, zc+t-1.1, zc+t+12, x, y, 48)                  # Senkung 1,1 tief (Mitte) -> plane Auflage
        cuts += grip_local_to_global(c.translate([0, 0, -6.0]))
    return cuts

def _grip_boss_global():
    pts = []
    for (x, y) in GRIP_BOSSES_L:
        m = grip_local_to_global(Manifold.cube([0.001]*3).translate([x, y, G_LEN]))
        b = m.bounding_box(); pts.append((round(b[0], 2), round(b[1], 2)))
    return pts
GRIP_BOSSES = _grip_boss_global()

# ---------------- Dummies ----------------
def dummies():
    d = {}
    d["motor"] = (slab(motor_hole(0).translate(list(M)), MOTOR_FACE-MOT_L, MOTOR_FACE)
                  + zcyl(MOT_BOSS_D/2, MOTOR_FACE, MOTOR_FACE+MOT_BOSS_H, *M)
                  + zcyl(1.0, MOTOR_FACE, MOTOR_FACE+MOT_BOSS_H+MOT_SHAFT_L, *M)
                  + box(M[0]-5, M[0]+5, M[1]-1, M[1]+1, MOTOR_FACE-MOT_L-3.0, MOTOR_FACE-MOT_L))   # Lötfahnen
    d["poti_lenk"] = zcyl(POT_R, POT_BODY[0], POT_BODY[1]) + box(-3, 3, -15, -7, -12, -9)
    d["poti_lenk_achse"] = zcyl(3.4, -3, -3+POT_BUSH_L) + zcyl(2.95, -3, -3+POT_SHAFT_TOP)
    d["poti_lenk_mutter"] = hexagon(10.0, 2.0, 0.0, rot=0)
    d["poti_abzug"] = xcyl(TPOT_FACE-8.8, TPOT_FACE, POT_R, *TP) + box(TPOT_FACE-8, TPOT_FACE-5, TP[0]-15, TP[0]-7, TP[1]-3, TP[1]+3)
    d["poti_abzug_achse"] = xcyl(TPOT_FACE, TPOT_FACE+POT_BUSH_L, 3.4, *TP) + xcyl(TPOT_FACE, TPOT_FACE+POT_SHAFT_TOP, 2.95, *TP)
    d["poti_abzug_mutter"] = xcyl(TPOT_FACE+HP_T, TPOT_FACE+HP_T+2.0, 5.8, *TP, 6)
    for s_ in (-1, 1):
        x = s_*BTN_X
        d["taster_%d" % (s_ > 0)] = (box(x-3, x+3, Y_WI+1.0+1.5, Y_WI+1.0+5.0, BTN_Z-3, BTN_Z+3)
                                     + ycyl(Y_WI+1.0, Y_WI+2.5, 1.75, x, BTN_Z)
                                     + box(x-3.4, x-2.6, Y_WI+6.0, Y_WI+9.5, BTN_Z-3.4, BTN_Z+3.4) + box(x+2.6, x+3.4, Y_WI+6.0, Y_WI+9.5, BTN_Z-3.4, BTN_Z+3.4))
        d["kappe_%d" % (s_ > 0)] = taster_kappe(x)
    L = G_LEN + 6.0
    for i, (x, y) in enumerate(GRIP_BOSSES_L):                       # Griffschrauben M3x16 entlang der Achse
        pz = grip_local_to_global(Manifold.cube([0.001]*3).translate([x, y, L-6.0])).bounding_box()[2]
        zc = L - (pz - HZ_BOT)/np.cos(np.radians(G_TILT)); t = (HZ_SEAM - HZ_BOT)/np.cos(np.radians(G_TILT))
        seat = zc + t - 1.1
        sc = zcyl(2.75, seat, seat+3.0, x, y, 24) + zcyl(1.45, seat-16+3.0, seat, x, y, 16)
        d["griffschraube_%d" % i] = grip_local_to_global(sc.translate([0, 0, -6.0]))
    for (x, y) in MOT_SCREWS:
        d["motorschraube_%d" % (x > M[0])] = zcyl(1.25, PLATE[0]-3.0, PLATE[1], x, y, 16) + zcyl(2.25, PLATE[1]-1.0, PLATE[1]-0.01, x, y, 16)
    return d

def parts():
    return {"kopfschale": kopfschale(), "getriebeplatte": getriebeplatte(), "lagerring": lagerring(),
            "lenksaeule": lenksaeule(), "zwischenrad": zwischenrad(), "ritzel": ritzel(),
            "lenkrad": lenkrad(), "kopfboden": kopfboden(),
            "abzug": abzug(), "tpu_block": tpu_block(), "griff": griff(), "bodendeckel": bodendeckel(), "schlitten": schlitten_global()}

if __name__ == "__main__":
    print("I", np.round(I, 2), "M", M, "Griffdome", GRIP_BOSSES)
    P = parts()
    for k, m in P.items():
        print(k, m.status().name, np.round(np.array(m.bounding_box()), 1))
