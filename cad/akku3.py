"""Akku-Pack v3.16: von unten per USB-C einstecken, dann von hinten eine U-Klammer über Bodendeckel und Pack schieben.
Deren Rippen laufen in Nuten links und rechts in Deckel und Pack. Keine Senkkopfschrauben (Zylinderkopf M3)."""
import numpy as np
import controller3 as C
from controller3 import box, zcyl, xcyl, slab, rrect, Manifold, CrossSection, G_RX as RX, G_RY as RY

CAPX = 2.2                      # Bodendeckel wird nach unten um 2,2 mm dicker (z -2,2 .. 2,2)
Z0 = -CAPX                      # Oberkante Pack
H = 50.0                        # Pack-Höhe
W, TOP, BOT = 2.0, 2.2, 4.0
AK = (21.0, 8.5, 41.0)
MOD = (17.2, 28.0, 1.6)
USB_RC = (9.0, 3.3)
LED_X, LED_Z = 7.5, (8.6, 13.5) # LEDs: Abstand von der Platinenmitte, Höhe ab USB-Ende der Platine (aus Produktfoto)
PLUG_SHELL = (8.4, 2.6, 6.6)
PLUG_BODY = (11.0, 4.0, 6.0)    # bitte nachmessen
PLUG_Y, ESP_MOUTH = 2.2, 2.4
HEAD_D, HEAD_H = 6.6, 3.1       # Zylinderkopf M3 (Ø5,5 × 3) + Luft
PLATE_BOSSES = [(12.5, 2.5), (-12.5, 2.5)]
# U-Klammer und Nuten
BAND = 4.5                       # gerades Band oben am Pack
G_D, G_H = 1.3, 1.8               # Nuttiefe, Nuthöhe
G_CAP = (-1.4, 0.4)               # Nut im Bodendeckel (Griff-lokal z)
G_PACK = (Z0-3.2, Z0-1.4)          # Nut im Pack
G_END = 8.0                        # Nut endet vorne bei y = +8 (Anschlag)
U_T, U_GAP, RIB_D, RIB_H = 2.2, 0.2, 1.1, 1.5
# alt:
LV_W, LV_T, LV_GAP = 10.0, 2.6, 0.3
POCKET = (13.0, 1.3, -1.0, 0.8)  # Tasche im Deckel: Breite, Tiefe, z von..bis (Griff-lokal)
NOSE = 0.9

def rr(d, r=None):
    if r is None: r = 9.0 + d/1.5
    return rrect(-RX-d, RX+d, -RY-d, RY+d, max(0.5, r))

zb = Z0 - H                      # Unterkante Pack
def pack_outer():
    o = Manifold.batch_hull([slab(rr(1.5), zb, zb+1.5), slab(rr(0), zb+6.0, zb+6.01)])      # Knauf unten
    o += slab(rr(0), zb+6.0, Z0-9.0)
    o += Manifold.batch_hull([slab(rr(0), Z0-9.0, Z0-8.99), slab(rr(1.5), Z0-BAND, Z0-BAND+0.01)])
    o += slab(rr(1.5), Z0-BAND, Z0)                                                         # Band oben (Nut)
    return o

def lever(s):
    """Wippe an der Seite x=s: oben Nase in die Deckeltasche, Mitte Steg zur Wand, unten Drückfläche."""
    xo = RX + 1.5 + LV_GAP                       # Innenkante Wippe
    x0, x1 = sorted((s*xo, s*(xo+LV_T)))
    zt = POCKET[3] + 0.6                         # Oberkante Wippe
    zl = Z0 - 26.0                               # Unterkante
    lv = box(x0, x1, -LV_W/2, LV_W/2, zl+3.0, zt)
    lv += Manifold.batch_hull([box(x0, x1, -LV_W/2, LV_W/2, zl+3.0, zl+3.01),               # unten 45° zur Wand (druckbar)
                               box(*sorted((s*(RX+0.4), s*(RX+0.41))), -LV_W/2, LV_W/2, zl, zl+0.01)])
    # Nase nach innen: unten flach (hält gegen Abziehen), oben 45°-Rampe (gleitet beim Aufstecken über die Deckelkante)
    zn0 = POCKET[2] + 0.15
    xi = s*xo
    lv += Manifold.batch_hull([box(*sorted((xi, xi-s*NOSE)), -LV_W/2, LV_W/2, zn0, zn0+0.6),
                               box(*sorted((xi, xi+s*0.01)), -LV_W/2, LV_W/2, zn0+0.6+NOSE, zn0+0.6+NOSE+0.01)])
    # Abbrech-Steg nur für den Druck (unten an der Wand), nach dem Drucken mit dem Cutter abtrennen
    lv += box(*sorted((s*(RX-0.8), s*(RX+0.6))), -1.0, 1.0, zl, zl+0.4)
    # Steg (Drehpunkt) zur Packwand
    lv += box(*sorted((s*(RX-1.0), s*(xo+0.5))), -LV_W/2+1.0, LV_W/2-1.0, Z0-14.0, Z0-12.0)
    # Griffrillen unten
    for k in range(3):
        z = zl + 5.0 + k*2.4
        lv += box(*sorted((s*(xo+LV_T-0.01), s*(xo+LV_T+0.7))), -LV_W/2+1, LV_W/2-1, z, z+1.0)
    return lv

def body():
    b = pack_outer()
    b -= slab(rr(-W, 9.0-W), zb+BOT-0.01, Z0-TOP)
    b -= slab(rr(5), zb-1, zb+BOT)
    for sx in (1, -1):                                              # Nuten links/rechts, hinten offen, vorne Anschlag
        b -= box(*sorted((sx*(RX+1.5-G_D), sx*(RX+3))), -30, G_END, *G_PACK)
    # 45°-Schräge unter der Deckplatte (kurze Brücke), hinten frei für den Akku
    ch = Manifold.batch_hull([slab(rr(-W), Z0-TOP-4.0, Z0-TOP-3.99), slab(rr(-W), Z0-TOP-0.01, Z0-TOP)]) \
       - Manifold.batch_hull([slab(rr(-W), Z0-TOP-4.0, Z0-TOP-3.99), slab(rr(-W-4.0), Z0-TOP-0.01, Z0-TOP)])
    b += ch - box(-30, 30, -30, -RY+W+AK[1]+1.0, zb, 0)
    # USB-C-Stecker
    bx, by, bh = PLUG_BODY
    b += box(-bx/2-1.6, bx/2+1.6, PLUG_Y-by/2-1.6, PLUG_Y+by/2+1.6, Z0-TOP-4.5, Z0-TOP+0.01)
    b -= box(-bx/2-0.15, bx/2+0.15, PLUG_Y-by/2-0.15, PLUG_Y+by/2+0.15, Z0-TOP-5.0, Z0+0.5)
    # Dome Bodenplatte
    for (x, y) in PLATE_BOSSES:
        d = zcyl(3.6, zb+BOT, zb+BOT+10.0, x, y)
        d += Manifold.batch_hull([zcyl(3.6, zb+BOT+9.99, zb+BOT+10.0, x, y), zcyl(0.5, zb+BOT+20, zb+BOT+20.01, x*1.15, y)])
        b += d ^ slab(rr(-0.5), zb, Z0)
        b -= C.screw_hole(x, y, zb+BOT, 9.0, d_core=C.GRIP_CORE, up=True)
    # TP4056: Bauteilseite (LEDs, USB) nach vorne an die Wand, Platine in zwei Nuten
    mx, ml, mt = MOD
    yc1 = RY - W - 0.2; yp1 = yc1 - USB_RC[1]; yp0 = yp1 - mt
    for s in (1, -1):
        r = box(*sorted((s*8.0, s*10.6)), yp0-1.4, yp0-0.1, zb+BOT+8, zb+BOT+ml-6)                # hinter der Platine
        r += box(*sorted((s*8.45, s*10.6)), yp1+0.1, yp1+1.4, zb+BOT+8, zb+BOT+ml-6)              # davor (Bauteile frei)
        r += box(*sorted((s*9.0, s*10.6)), yp0-1.4, RY-W+0.5, zb+BOT+8, zb+BOT+ml-6)              # Nutgrund bis zur Wand
        b += r
    # zwei Löcher für die LEDs in der Vorderwand
    for zl in LED_Z:
        z = zb + BOT + 0.3 + zl
        b -= Manifold.cylinder(W+2, 1.0, 1.0, 24).rotate([-90, 0, 0]).translate([LED_X, RY-W-1, z])
    return b

def bodenplatte():
    p = Manifold.batch_hull([slab(rr(1.5), zb, zb+1.5), slab(rr(0), zb+6.0, zb+6.01)]) ^ slab(rr(3), zb-1, zb+BOT)
    lip = slab(rr(-W-0.25, 9.0-W-0.25), zb+BOT-0.01, zb+BOT+2.0) - slab(rr(-W-1.6, 9.0-W-1.6), zb, 0)
    for (x, y) in PLATE_BOSSES: lip -= zcyl(4.1, zb, 0, x, y)
    lip -= box(-AK[0]/2-1.0, AK[0]/2+1.0, -RY, -RY+W+AK[1]+1.5, zb, 0)
    lip -= box(-MOD[0]/2-3.0, MOD[0]/2+3.0, 6.0, RY, zb, 0)
    p += lip
    uy = RY - W - 0.2 - USB_RC[1]/2
    p -= slab(rrect(-USB_RC[0]/2-0.3, USB_RC[0]/2+0.3, uy-USB_RC[1]/2-0.3, uy+USB_RC[1]/2+0.3, 1.3), zb-1, 0)
    for (x, y) in PLATE_BOSSES:
        p -= zcyl(1.7, zb-1, 0, x, y, 32)
        p -= zcyl(HEAD_D/2, zb-1, zb+HEAD_H, x, y, 48)          # Zylinderkopf versenkt
    return p

def bodendeckel():
    """Bodendeckel Griff, 2,2 mm dicker nach unten, Taschen für die Klammern, Zylinderkopf-Senkungen, großes USB-Fenster."""
    c = C.bodendeckel_local()
    c += slab(rr(1.5), -CAPX, 0.01)
    bx, by, bh = PLUG_BODY
    c -= slab(rrect(-bx/2-0.4, bx/2+0.4, PLUG_Y-by/2-0.4, PLUG_Y+by/2+0.4, 1.0), -CAPX-1, C.CAP_T+3)
    for (x, y) in C.CAP_BOSSES_L:
        c -= zcyl(1.7, -CAPX-1, C.CAP_T+1, x, y, 32)
        c -= zcyl(HEAD_D/2, -CAPX-1, -CAPX+HEAD_H, x, y, 48)
    for s in (1, -1):
        c -= box(*sorted((s*(RX+1.5-G_D), s*(RX+3))), -30, G_END, *G_CAP)
        c -= zcyl(0.6, G_CAP[1]-0.01, G_CAP[1]+0.5, s*(RX+1.5-0.5), G_END-4.0, 16)          # Rastmulde für die Klammer
    return c

def dummies():
    d = {}
    ax, ad, ah = AK
    d["akku"] = box(-ax/2, ax/2, -RY+W+0.4, -RY+W+0.4+ad, zb+BOT+0.5, zb+BOT+0.5+ah)
    mx, ml, mt = MOD
    yc1 = RY - W - 0.2; yp1 = yc1 - USB_RC[1]; yp0 = yp1 - mt
    z0 = zb + BOT + 0.3
    m = box(-mx/2, mx/2, yp0, yp1, z0, z0+ml)
    m += box(-USB_RC[0]/2, USB_RC[0]/2, yp1, yc1, z0-0.6, z0+7.0)
    m += box(-mx/2+1, mx/2-1.0, yp1, yp1+1.6, z0+9, z0+ml-1)
    for zl in LED_Z: m += box(LED_X-0.8, LED_X+0.8, yp1, yp1+1.0, z0+zl-0.5, z0+zl+0.5)
    d["tp4056"] = m
    sx, sy, sl = PLUG_SHELL; bx, by, bh = PLUG_BODY
    d["stecker"] = box(-bx/2, bx/2, PLUG_Y-by/2, PLUG_Y+by/2, ESP_MOUTH-bh, ESP_MOUTH) + box(-sx/2, sx/2, PLUG_Y-sy/2, PLUG_Y+sy/2, ESP_MOUTH, ESP_MOUTH+sl)
    return d

def klammer():
    """U-Klammer: Rücken hinten, zwei Schenkel links/rechts mit je zwei Rippen (oben Deckel, unten Pack)."""
    xi = RX + 1.5 + U_GAP; xo = xi + U_T
    zt = G_CAP[1] + 1.2; zbk = G_PACK[0] - 1.2
    yb = -(RY + 1.5 + U_GAP); ybo = yb - U_T
    yf = G_END - 0.3                                   # Schenkel enden kurz vor dem Nutende
    u = Manifold()
    for s in (1, -1):
        u += box(*sorted((s*xi, s*xo)), ybo, yf, zbk, zt)
        for (g0, g1) in (G_CAP, G_PACK):
            zc = (g0 + g1)/2
            u += box(*sorted((s*(xi-RIB_D), s*xi+s*0.01)), ybo+U_T*0.5, yf, zc-RIB_H/2, zc+RIB_H/2)
        u += Manifold.sphere(0.45, 16).translate([s*(RX+1.5-0.5), G_END-4.0, G_CAP[1]+0.05]) ^ box(-50, 50, -50, 50, G_CAP[1]-0.5, 50)   # Rastnoppe
    u += box(-xo, xo, ybo, yb, zbk, zt)                # Rücken
    # Ecken außen rund
    for s in (1, -1):
        cut = box(*sorted((s*(xo-3), s*(xo+1))), ybo-1, ybo+3, zbk-1, zt+1) - xcyl(-50, 50, 0, 0, 0) if False else None
    u = u ^ slab(rrect(-xo, xo, ybo, yf+10, 3.0), zbk-1, zt+1)
    # Griffmulde hinten
    u -= Manifold.cylinder(U_T+2, 5.0, 5.0, 48).rotate([90, 0, 0]).translate([0, ybo-1, (zt+zbk)/2]) ^ box(-6, 6, ybo-1, ybo+0.8, -50, 50)
    return u

def klammer2():
    """v3.19: Klammer folgt der Griffkontur (gleiche Eckradien), 2,6 mm Wand, Kanten gerundet."""
    T = 2.6
    zt = G_CAP[1] + 1.2; zbk = G_PACK[0] - 1.2
    yf = G_END - 0.3
    inner = rr(1.5 + U_GAP)
    def ring(d0, d1, z0, z1):
        return slab(rr(1.5+U_GAP+d1), z0, z1) - slab(rr(1.5+U_GAP+d0), z0-1, z1+1)
    # Mantel mit gerundeten Ober-/Unterkanten (3 Stufen Fase-Annäherung)
    u = ring(0, T, zbk+0.8, zt-0.8)
    u += Manifold.batch_hull([slab(rr(1.5+U_GAP+T-0.8), zt-0.01, zt), slab(rr(1.5+U_GAP+T), zt-0.8, zt-0.79)]) - slab(inner, zbk-5, zt+5)
    u += Manifold.batch_hull([slab(rr(1.5+U_GAP+T-0.8), zbk, zbk+0.01), slab(rr(1.5+U_GAP+T), zbk+0.79, zbk+0.8)]) - slab(inner, zbk-5, zt+5)
    u = u ^ box(-50, 50, -50, yf, zbk-1, zt+1)                       # vorne offen
    # vordere Enden abrunden
    xi = RX + 1.5 + U_GAP
    for s in (1, -1):
        for (g0, g1) in (G_CAP, G_PACK):
            zc = (g0 + g1)/2
            u += box(*sorted((s*(xi-RIB_D), s*(xi+0.5))), -RY-6, yf, zc-RIB_H/2, zc+RIB_H/2) ^ slab(rr(1.5+U_GAP+1.0), zbk, zt)
        u += Manifold.sphere(0.45, 16).translate([s*(RX+1.5-0.5), G_END-4.0, G_CAP[1]+0.05]) ^ box(-50, 50, -50, 50, G_CAP[1]-0.5, 50)
    # Griffmulde hinten
    ybo = -(RY + 1.5 + U_GAP + T)
    u -= Manifold.cylinder(T+4, 6.0, 6.0, 48).rotate([90, 0, 0]).translate([0, ybo+0.9, (zt+zbk)/2]) ^ box(-7, 7, ybo-1, ybo+1.0, -50, 50)
    return u

def bodenplatte2(t=1.2):
    """v3.20: dünne Bodenplatte (t mm), damit der Ladestecker ganz in die Modulbuchse reicht. Schraubenköpfe stehen unten über."""
    z1 = zb + BOT; z0 = z1 - t
    knob = Manifold.batch_hull([slab(rr(1.5), zb, zb+1.5), slab(rr(0), zb+6.0, zb+6.01)])
    p = knob ^ slab(rr(3), z0, z1)
    lip = slab(rr(-W-0.25, 9.0-W-0.25), z1-0.01, z1+2.0) - slab(rr(-W-1.6, 9.0-W-1.6), zb, 0)
    for (x, y) in PLATE_BOSSES: lip -= zcyl(4.1, zb, 0, x, y)
    lip -= box(-AK[0]/2-1.0, AK[0]/2+1.0, -RY, -RY+W+AK[1]+1.5, zb, 0)
    lip -= box(-MOD[0]/2-3.0, MOD[0]/2+3.0, 6.0, RY, zb, 0)
    p += lip
    uy = RY - W - 0.2 - USB_RC[1]/2
    p -= slab(rrect(-USB_RC[0]/2-0.3, USB_RC[0]/2+0.3, uy-USB_RC[1]/2-0.3, uy+USB_RC[1]/2+0.3, 1.3), zb-1, 0)
    for (x, y) in PLATE_BOSSES: p -= zcyl(1.7, zb-1, 0, x, y, 32)
    return p

def bodenplatte3(t=1.2):
    """v3.21: wie v3.20, aber Tasche für den Steckerkörper (11x4 + Luft) durch die ganze Platte, mit Einführfase."""
    p = bodenplatte2(t)
    uy = RY - W - 0.2 - USB_RC[1]/2
    z1 = zb + BOT; z0 = z1 - t
    pocket = slab(rrect(-6.3, 6.3, uy-2.8, uy+2.8, 1.8), z0-1, z1+0.01)
    cham = Manifold.batch_hull([slab(rrect(-7.1, 7.1, uy-3.6, uy+3.6, 2.4), z0-0.01, z0), slab(rrect(-6.3, 6.3, uy-2.8, uy+2.8, 1.8), z0+0.8, z0+0.81)])
    return p - pocket - cham

def bodendeckel2():
    """v3.22: wie bodendeckel, plus 2 mm tiefe Vertiefung unten rund um das USB-Fenster (2 mm umlaufend, R2) für den Kabelstecker."""
    c = bodendeckel()
    bx, by, _ = PLUG_BODY
    r = slab(rrect(-bx/2-2.4, bx/2+2.4, PLUG_Y-by/2-2.4, PLUG_Y+by/2+2.4, 2.0), -CAPX-1, -CAPX+2.0)
    return c - r
