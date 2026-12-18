"""Mini-Lenkrad mit Pistolengriff (RC-Fernsteuerungs-Stil) – manifold3d.
x = rechts (Lenkrad-Seite), y = vorne, z = oben. Teilung der Gehäusehälften bei x = 0.
"""
import numpy as np, trimesh, os
from manifold3d import Manifold, CrossSection, JoinType

SEG = 96
# ---------------- Parameter ----------------
HEAD = dict(x0=-18.0, x1=15.0, y0=-19.0, y1=44.5, z0=72.0, z1=108.0, r=3.5)
WALL = 2.0
GRIP = dict(rx=13.0, ry=15.0, len=72.0, tilt=15.0, y=-14.0, z=10.0)
WHEEL_C = (20.0, 95.0)        # Lenkachse (y, z)
TRIG_C = (34.0, 84.0)         # Abzugsachse (y, z)
BUSH_D = 7.3                  # Poti M7
TRIG_X = (2.5, 10.5)          # Dicke des Abzugs
TRIG_ANG = 9.5               # Abzugsweg ±
REST = 270.0                  # Lenkrad-Zentrierstift zeigt nach hinten
STOP = 120.0

def cyl(h, r, r2=None, z=0.0, x=0.0, y=0.0, seg=SEG):
    return Manifold.cylinder(h, r, r if r2 is None else r2, seg).translate([x, y, z])
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1-x0, y1-y0, z1-z0]).translate([x0, y0, z0])
def xcyl(x0, x1, r, y, z, seg=SEG):          # Zylinder entlang x
    return Manifold.cylinder(x1-x0, r, r, seg).rotate([0, 90, 0]).translate([x0, y, z])
def polar(r, a):
    return r*np.cos(np.radians(a)), r*np.sin(np.radians(a))
def sector(r0, r1, a0, a1, z0, z1):
    a = np.linspace(a0, a1, 24)
    pts = [polar(r1, t) for t in a] + [polar(r0, t) for t in a[::-1]]
    return CrossSection([pts]).extrude(z1-z0).translate([0, 0, z0])
def to_tm(m):
    me = m.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(me.vert_properties)[:, :3], faces=np.asarray(me.tri_verts))

def yz_extrude(cs, x0, x1):
    """CrossSection in Koordinaten (u=y, v=z) entlang x von x0..x1 extrudieren."""
    m = cs.extrude(x1-x0)                     # (u,v,w) mit w=0..h
    # (u,v,w) -> (x=w, y=u, z=v)
    return _perm(m).translate([x0, 0, 0])
def _perm(m):
    me = m.to_mesh()
    v = np.asarray(me.vert_properties)[:, :3].copy()
    v = v[:, [2, 0, 1]]
    t = np.asarray(me.tri_verts)
    from manifold3d import Mesh
    return Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=t.astype(np.uint32)))

# ---------------- Außenform ----------------
def head_hull(inset=0.0):
    h = HEAD; r = h['r'] - inset
    pts = []
    for x in (h['x0'] + h['r'], h['x1'] - h['r']):
        for y in (h['y0'] + h['r'], h['y1'] - h['r']):
            for z in (h['z0'] + h['r'], h['z1'] - h['r']):
                pts.append(Manifold.sphere(max(r, 0.5), 48).translate([x, y, z]))
    return Manifold.batch_hull(pts)

def grip_xf(m):
    return m.rotate([-GRIP['tilt'], 0, 0]).translate([0, GRIP['y'], GRIP['z']])

def grip_solid(inset=0.0, z0=0.0, z1=None):
    g = GRIP; z1 = g['len'] if z1 is None else z1
    e = lambda z, k=1.0: Manifold.cylinder(0.01, 1, 1, SEG).scale([(g['rx']-inset)*k, (g['ry']-inset)*k, 1]).translate([0, 0, z])
    if inset == 0:
        loc = Manifold.batch_hull([e(0, 0.86), e(2.5), e(z1)])
        loc += Manifold.batch_hull([e(0, 0.97), e(1.5, 1.12), e(5.5, 1.12), e(11, 1.0)])   # Knauf
    else:
        loc = Manifold.batch_hull([e(z0), e(z1)])
    return grip_xf(loc)

def cheek():
    pts = [Manifold.sphere(3.0, 32).translate([x, y, z]) for x in (3.0, HEAD['x1']-3.0) for y in (-19.5, 12.0) for z in (62.0, 76.0)]
    return Manifold.batch_hull(pts)

def body_outer():
    return head_hull() + grip_solid() + cheek()

def body_cavity():
    return head_hull(WALL) + grip_solid(WALL, z0=WALL, z1=GRIP['len'] + 10)

# ---------------- Gehäuse ----------------
LOCAL_BOSSES = [(0.0, 40.0), (12.5, 10.0)]           # im Griff (y_local, z_local)
HEAD_BOSSES = [(-14.0, 77.0), (40.0, 103.0)]

def grip_point(yl, zl):
    a = np.radians(-GRIP['tilt'])
    y = yl*np.cos(a) - zl*np.sin(a) + GRIP['y']
    z = yl*np.sin(a) + zl*np.cos(a) + GRIP['z']
    return y, z

def boss_points():
    return [grip_point(*p) for p in LOCAL_BOSSES] + HEAD_BOSSES

NOSE = ((38.0, 72.0), (44.5, 80.0))          # Fase vorne unten (y,z)-Linie
def nose_keep(off=0.0):
    (y0, z0), (y1, z1) = NOSE
    d = np.array([y1-y0, z1-z0]); n = np.array([d[1], -d[0]])/np.hypot(*d)   # zeigt zur weggeschnittenen Ecke
    # Halbraum n·(p-p0) <= -off als großer Quader
    ang = np.degrees(np.arctan2(n[1], n[0]))
    big = box(-50, 50, -200, 0, -200, 200)            # y<=0 Halbraum (in lokaler Richtung n = +y)
    return big.rotate([ang - 90 if False else 0, 0, 0]).translate([0, 0, 0]) if False else _halfspace(n, (y0, z0), off)
def _halfspace(n, p0, off):
    a = np.degrees(np.arctan2(n[1], n[0]))           # Winkel von n in der y-z-Ebene
    hs = box(-60, 60, -300, 0, -300, 300)             # alles mit y<=0
    hs = hs.rotate([a, 0, 0])                         # +y -> Richtung n
    hs = hs.translate([0, p0[0] + n[0]*(-off), p0[1] + n[1]*(-off)])
    return hs + box(-60, 60, -300, 30, -300, 300) + box(-60, 60, -300, 300, 86, 300)   # nur vorne unten wirksam

def housing():
    outer = body_outer() ^ nose_keep(0.0)
    shell = outer - (body_cavity() ^ nose_keep(WALL))
    # Griffrippen vorne (zwischen den Fingern)
    for zl in (24.0, 41.0):
        g = GRIP
        clip = grip_xf(Manifold.batch_hull([Manifold.cylinder(0.01, 1, 1, SEG).scale([g['rx']*1.06, g['ry']*1.1, 1]).translate([0, 0, zl-4]),
                                            Manifold.cylinder(0.01, 1, 1, SEG).scale([g['rx']*1.06, g['ry']*1.1, 1]).translate([0, 0, zl+4])]))
        shell += (grip_xf(xcyl(-14, 14, 2.6, g['ry']-1.2, zl)) ^ clip) - body_cavity()
    # Lüftungsschlitze links (Deko)
    for i, yc in enumerate((2.0, 9.0, 16.0)):
        sl = box(-0.5, 2.0, -1.0, 1.0, -11, 11).rotate([-28, 0, 0]).translate([HEAD['x0']-0.1, yc, 92.0])
        shell -= sl
    # Schraubdome quer (entlang x)
    for (y, z) in boss_points():
        shell += xcyl(-20, 17, 3.2, y, z) ^ outer
    shell += motor_tunnel()
    shell -= xcyl(HEAD['x1']-WALL-1, HEAD['x1']+1, MOT_BUSH/2, *MOTOR_C)
    iy, iz = INTER_C; xi = HEAD['x1'] - WALL
    shell += xcyl(xi-6.0, xi+0.5, 3.8, iy, iz)                                   # Achs-Dom innen
    shell -= xcyl(xi-7.0, HEAD['x1']+1, 1.6, iy, iz, 32)                          # M3
    shell -= Manifold.cylinder(2.7, 3.25, 3.25, 6).rotate([0, 90, 0]).translate([xi-6.1, iy, iz])   # Mutter M3
    shell -= xcyl(HEAD['x1']-3.5, HEAD['x1']+1, 1.55, *PEG_C, 32)                  # Loch Deckel-Zapfen
    # Lenk-Poti durch rechte Wand
    shell -= xcyl(HEAD['x1']-WALL-1, HEAD['x1']+1, BUSH_D/2, *WHEEL_C)
    # Rippe für Abzug-Poti (linke Hälfte, an Trennebene)
    rib = box(-3.0, 0.0, 18.0, HEAD['y1'], HEAD['z0'], 92.0) ^ head_hull(WALL-0.01) ^ nose_keep(WALL-0.01)
    shell += rib - xcyl(-4, 1, BUSH_D/2, *TRIG_C)
    # Blattfedern für Abzug (rechte Hälfte, hängen von der Decke)
    ty = TRIG_C[0]
    for yc in (ty - 2.0 - 0.45, ty + 2.0 + 0.45):
        shell += box(0.0, 9.5, yc - 0.45, yc + 0.45, 92.0, HEAD['z1'] - 1.0) ^ head_hull()
    # Schlitz für Abzug im Kopfboden
    shell -= box(-0.5, TRIG_X[1]+1.0, 28.0, 40.0, HEAD['z0']-1, HEAD['z0']+WALL+3)   # bis zur Trennebene offen (Montage)
    # ESP32-C3-Halter im Griff (linke Hälfte) + USB-C-Fenster unten
    esp = box(-12.0, -2.2, -9.0, 9.0, 2.0, 26.0) - box(-9.0, -2.2, -6.0, 6.0, 4.0, 24.0)   # Rückenstütze (Rahmen)
    esp += box(-2.2, 0.0, -9.5, 9.5, 25.2, 27.0)                                            # Anschlag oben
    esp = grip_xf(esp) ^ grip_solid(WALL - 0.01, z0=0, z1=GRIP['len'])
    shell += esp
    win = CrossSection.square([7.5 - 2, 13.0 - 2], center=True).offset(1, JoinType.Round, quality=24)
    shell -= grip_xf(win.extrude(6).translate([0.6, 0, -2]))
    return shell

def halves():
    h = housing()
    big = 200
    left = h ^ box(-big, 0, -big, big, -big, big)
    right = h ^ box(0, big, -big, big, -big, big)
    for (y, z) in boss_points():
        left -= xcyl(-20, 0.1, 1.25, y, z, 32)                 # M3 selbstschneidend
        right -= xcyl(-0.1, 20, 1.7, y, z, 32)                 # Durchgang
        right -= xcyl(7.0, 25, 3.1, y, z, 32)                  # Senkung Schraubenkopf
    return left, right

# ---------------- Abzug ----------------
def trigger(angle=0.0):
    ty, tz = TRIG_C
    x0, x1 = TRIG_X
    Q = 48
    # --- 2D-Kontur (y,z) ---
    hub = CrossSection.circle(6.0, Q).translate([ty, tz])
    lever = CrossSection.square([4.0, 12.0]).translate([ty-2.0, tz])                 # Hebel oben (Federn)
    cy, cz, RO, RI = ty+6.0, 55.0, 12.5, 8.3                                          # Fingerbügel
    ring = CrossSection.circle(RO, Q*2).translate([cy, cz]) - CrossSection.circle(RI, Q*2).translate([cy, cz])
    a = np.radians(np.linspace(222, 318, 20))                                         # Öffnung unten
    gap = CrossSection([[(cy, cz)] + [(cy + 30*np.cos(t), cz + 30*np.sin(t)) for t in a]])
    ring = ring - gap
    # Arm: verjüngt von der Nabe zum Bügel (im Kopfschlitz 8 mm breit)
    arm = CrossSection([[(ty-4.0, tz), (ty+4.0, tz), (ty+4.0, 70.5), (cy+5.5, cz+RO-1.5), (cy-7.0, cz+RO-1.5), (ty-4.0, 70.5)][::-1]])
    prof = hub + lever + arm + ring
    prof = prof.offset(1.8, JoinType.Round, quality=24).offset(-1.8, JoinType.Round, quality=24)   # Kehlen
    prof = prof.offset(-1.2, JoinType.Round, quality=24).offset(1.2, JoinType.Round, quality=24)   # Kanten rund
    # --- 3D: Kanten seitlich verrundet (Stufen-Fase) ---
    T = x1 - x0
    t = Manifold()
    steps = [(0.0, 0.45, -1.1), (0.45, 1.0, -0.45), (1.0, T-1.0, 0.0), (T-1.0, T-0.45, -0.45), (T-0.45, T, -1.1)]
    for a0, a1, off in steps:
        p = prof if off == 0 else prof.offset(off, JoinType.Round, quality=24)
        t += yz_extrude(p, x0 + a0, x0 + a1)
    # Hebel/Nabe-Bereich voll breit lassen (Federkontakt, Achse)
    t += yz_extrude(hub + lever, x0, x1)
    t -= xcyl(x0-1, x1+2, 3.05, ty, tz)                                               # Achsbohrung 6 mm
    t -= Manifold.cylinder(8, 1.25, 1.25, 32).rotate([90, 0, 0]).translate([(x0+x1)/2, ty, tz])    # M3-Made nach hinten
    # Griffrillen auf der Gas-Seite (hinten innen)
    for k in range(3):
        ang = np.radians(160 + k*14)
        yy, zz = cy + (RI+0.2)*np.cos(ang), cz + (RI+0.2)*np.sin(ang)
        t -= xcyl(x0-1, x1+1, 0.7, yy, zz, 16)
    if angle:
        t = t.translate([0, -ty, -tz]).rotate([angle, 0, 0]).translate([0, ty, tz])
    return t

# ---------------- Lenkrad + Zentrier-Elemente ----------------
S_FACE = HEAD['x1']
S0 = S_FACE + 1.5                                          # Bezug (wie Mini-Version)

def to_side(m):                                            # lokales z -> +x, Mitte auf WHEEL_C
    return m.rotate([0, 90, 0]).translate([0, WHEEL_C[0], WHEEL_C[1]])

def face_features():
    f = Manifold()
    for (px, py) in SLEEVE_PEGS:
        f += cyl(1.9, 1.4, z=-0.5, x=px, y=py, seg=24)                       # Zapfen gegen Verdrehen der Hülse
    return to_side(f).translate([S_FACE, 0, 0])

SLEEVE_PEGS = [(10.0, 0.0), (-10.0, 0.0)]
TAB = 90.0                      # Lage der Anschlagnase (lokal)
def sleeve_local():
    h = cyl(1.5, 11.5) + cyl(13.0, 8.0)                                   # Flansch + Rohr Ø16
    h -= Manifold.cylinder(2.5, 5.9, 5.9, 6).translate([0, 0, -0.1])      # Sechskant-Tasche für Poti-Mutter
    h -= cyl(3.3, 3.7, z=2.3)                                             # Poti-Gewindebuchse
    h -= cyl(8.0, 3.35, z=5.5)                                            # Poti-Achse (frei)
    for (px, py) in SLEEVE_PEGS:
        h -= cyl(1.7, 1.55, z=-0.1, x=px, y=py, seg=24)
    h += sector(7.7, 9.6, TAB-10, TAB+10, 9.5, 12.5)                      # Anschlagnase
    return h

def wheel_local():
    s = lambda v: v + 1.5                                  # lokal: 0 = Seitenfläche
    w = cyl(17.0, 11.4, z=2.0)                                            # Nabe (läuft auf der Hülse)
    w += cyl(1.5, 18.5, z=6.0) + cyl(11.5, 18.5, 6.5, z=7.5)                 # Scheibe + Kegel (stützfrei)
    w += (gear2d(Z_RING, MOD).extrude(4.0) - CrossSection.circle(16.0, SEG).extrude(4.0)).translate([0, 0, L2])  # Zahnkranz 44 Z
    RC, RW, RH, RZ = 26.75, 6.5, 7.0, 12.5          # Kranz: Mittelradius, Breite, Höhe, Unterkante (lokal)
    rr = lambda x0, w, z0, h, k: CrossSection.square([w, h]).translate([x0, z0]) \
        .offset(-k, JoinType.Round, quality=24).offset(k, JoinType.Round, quality=24)
    BAR_X = 25.0
    rim = rr(RC-RW/2, RW, RZ, RH, 2.2).revolve(SEG*2) ^ box(-40, BAR_X, -40, 40, -1, 40)      # D-Form
    yb = float(np.sqrt(RC**2 - BAR_X**2)) + 3.5
    bar = _perm_bar(rr(BAR_X-RW/2, RW, RZ, RH, 2.2), yb)
    w += rim + bar
    # Griffzonen (Polster) bei 9 und 3 Uhr mit Fingermulden innen
    for a0 in (55.0, 235.0):
        pad = rr(RC-4.25, 8.5, RZ-0.5, RH+1.0, 2.8).revolve(SEG, 70.0).rotate([0, 0, a0])
        for k in range(9):
            ang = np.radians(a0 + 6 + k*7.25)
            pad -= cyl(RH+4, 1.6, z=RZ-2, x=(RC-4.4)*np.cos(ang), y=(RC-4.4)*np.sin(ang), seg=24)
        w += pad
    for a in (0, 120, 240):                                # Speiche 0° zeigt nach unten
        w += box(4.0, 24.5, -2.5, 2.5, s(14.5), s(17.5)).rotate([0, 0, a])
    w -= cyl(11.5, 8.2, z=1.9)                                            # Lagerbohrung auf Hülse Ø16
    w -= sector(7.9, 9.95, TAB-110, TAB+110, 9.2, 12.8)                   # Anschlag-Nut (±100°)
    w -= sector(7.9, 9.95, TAB-11, TAB+11, 1.8, 12.8)                     # Einführkanal für die Nase
    w -= cyl(5.0, 3.0, z=13.35) + cyl(0.6, 3.6, 3.0, z=13.3)              # Mitnehmer: Rändelachse 6 mm (Presssitz)
    return w

def _perm_bar(cs, half=10.0):
    m = cs.extrude(2*half).translate([0, 0, -half])        # (u=x, v=z_lokal, w=y)
    me = m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].copy()[:, [0, 2, 1]]
    from manifold3d import Mesh
    return Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=np.asarray(me.tri_verts)[:, ::-1].astype(np.uint32).copy()))

def wheel():
    return to_side(wheel_local()).translate([S_FACE, 0, 0])

# ---------------- Motor 130 + Zahnräder ----------------
MOD = 1.0; Z_PIN = 10; Z_BIG = 27; Z_SM = 10; Z_RING = 44   # Übersetzung 27/10 * 44/10 = 11,9
A1 = MOD*(Z_PIN+Z_BIG)/2.0 + 0.15                        # Motor -> Zwischenrad
A2 = MOD*(Z_SM+Z_RING)/2.0 + 0.15                        # Zwischenrad -> Lenkrad
A_DIST = A2
MOTOR_C = (-6.0, 97.0)
def _inter():
    W = np.array(WHEEL_C); M = np.array(MOTOR_C); d = np.linalg.norm(M - W)
    a = (A2**2 - A1**2 + d**2)/(2*d); h = np.sqrt(A2**2 - a**2)
    u = (M - W)/d; n = np.array([-u[1], u[0]])
    c = [W + a*u + h*n, W + a*u - h*n]
    return tuple(min(c, key=lambda p: p[1]))
INTER_C = _inter()
_u = (np.array(INTER_C) - np.array(WHEEL_C)); _u = _u/np.linalg.norm(_u)
PEG_C = tuple(np.array(INTER_C) + _u*19.5)
L1, L2 = 0.6, 5.2                                         # Ebenen (Abstand zur Seitenfläche)
def g2l(p):                                               # global (y,z) -> lokales Lenkrad-Koordinatensystem
    return (WHEEL_C[1] - p[1], p[0] - WHEEL_C[0])
MOT_D, MOT_FLAT, MOT_L = 19.8, 15.2, 28.5                # Gehäuse inkl. Endkappe/Lötfahnen
MOT_BUSH = 6.6                                            # Lagerbuchse vorne (Bohrung)

def gear2d(z, m, backlash=0.12, pa=20.0, steps=10):
    rp = m*z/2; rb = rp*np.cos(np.radians(pa)); ra = rp + m; rf = rp - 1.25*m
    inv = lambda a: np.tan(a) - a
    ap = np.radians(pa)
    half = np.pi/(2*z) - backlash/(2*rp) + inv(ap)         # halbe Zahndicke (Winkel) am Grundkreis-Bezug
    def flank(sign):
        pts = []
        for r in np.linspace(max(rb, rf), ra, steps):
            a = np.arccos(min(1.0, rb/r)); th = half - inv(a)
            pts.append((r, sign*th))
        return pts
    out = []
    for k in range(z):
        c = 2*np.pi*k/z
        tooth = [(rf, c - half - 0.02)] + [(r, c - t) for r, t in [(p[0], p[1]) for p in flank(1)]]
        tooth += [(r, c + t) for r, t in [(p[0], p[1]) for p in flank(1)][::-1]] + [(rf, c + half + 0.02)]
        out += tooth
    pts = [(r*np.cos(a), r*np.sin(a)) for r, a in out]
    return CrossSection([pts])

def compound():
    g = gear2d(Z_BIG, MOD).extrude(4.0) + gear2d(Z_SM, MOD).extrude(4.6).translate([0, 0, 4.0])
    return g - cyl(20, 1.7, z=-1, seg=32)                          # läuft auf M3-Schraube

def cover_local():
    ix, iy = g2l(INTER_C); mx, my = g2l(MOTOR_C); px, py = g2l(PEG_C)
    reg = CrossSection.circle(17.0, 96).translate([ix, iy]) + CrossSection.circle(8.5, 48).translate([mx, my]) \
        + CrossSection.circle(3.8, 32).translate([px, py])
    reg = CrossSection.batch_hull([CrossSection.circle(3.8, 32).translate([px, py]), CrossSection.circle(6.0, 32).translate([ix, iy])]) + reg
    reg = reg.offset(2.5, JoinType.Round, quality=32).offset(-2.5, JoinType.Round, quality=32)
    reg = reg - CrossSection.circle(24.0, 96)            # frei über dem Zahnkranz: Lenkrad nach dem Deckel montierbar
    plate = reg.extrude(2.0).translate([0, 0, 9.7])
    wall = ((reg - reg.offset(-1.5, JoinType.Round, quality=32)) - CrossSection.circle(26.0, 96)).extrude(9.7)
    d = plate + wall + cyl(9.7, 3.5, x=px, y=py) + cyl(3.0, 1.45, z=-3.0, x=px, y=py)   # Stütze + Steckzapfen
    d -= cyl(20, 1.65, z=-1, x=ix, y=iy, seg=32)                   # M3 Senkkopf
    d -= cyl(1.75, 1.65, 3.25, z=9.96, x=ix, y=iy, seg=32)
    return d

def pinion():
    p = gear2d(Z_PIN, MOD).extrude(4.0)
    p -= cyl(10, 0.97, z=-1, seg=32)                               # 2-mm-Welle, Presssitz
    return p

def motor_tunnel():
    """Motorhalter: Blöcke links/rechts der Trennebene mit Tunnel (Abflachungen gegen Verdrehen)."""
    y, z = MOTOR_C
    xr = HEAD['x1'] - WALL
    blk = box(-8.0, xr, y-13.0, y+12.5, z-13.0, z+13.0) ^ head_hull(WALL-0.01)
    tun = (xcyl(-30, xr+0.01, MOT_D/2+0.15, y, z) ^ box(-30, xr+0.01, y-20, y+20, z-MOT_FLAT/2-0.15, z+MOT_FLAT/2+0.15))
    return blk - tun

def motor_dummy():
    y, z = MOTOR_C; xr = HEAD['x1'] - WALL
    return (xcyl(xr-MOT_L, xr, MOT_D/2, y, z) ^ box(-30, 30, y-20, y+20, z-MOT_FLAT/2, z+MOT_FLAT/2))

# ---------------- Dummies für Kollisionsprüfung ----------------
def dummies():
    d = {}
    d["poti_lenk"] = xcyl(HEAD['x1']-WALL-9, HEAD['x1']-WALL-0.05, 8.0, *WHEEL_C)
    d["poti_abzug"] = xcyl(-12.0, -3.05, 8.0, *TRIG_C)
    d["mutter_abzug"] = xcyl(0.02, 2.0, 5.8, *TRIG_C, 6)
    d["motor"] = motor_dummy()
    d["poti_achse"] = to_side(cyl(18.0 + 2.0, 3.0, z=-2.0) + cyl(7.0, 3.5, z=-2.0)).translate([S_FACE, 0, 0])
    d["poti_mutter"] = to_side(Manifold.cylinder(2.0, 5.77, 5.77, 6)).translate([S_FACE, 0, 0])
    d["esp_board"] = grip_xf(box(-2.15, 2.4, -9.0, 9.0, 2.6, 25.1))
    return d

if __name__ == "__main__":
    print("Motor", MOTOR_C, "Zwischenrad", np.round(INTER_C, 2), "Zapfen", np.round(PEG_C, 2))
    os.makedirs("stl_v10", exist_ok=True)
    left, right = halves()
    feat = face_features()
    right = right + feat
    trg, whl = trigger(), wheel()
    mx, my = g2l(MOTOR_C); ix, iy = g2l(INTER_C)
    side = lambda m: to_side(m).translate([S_FACE, 0, 0])
    PHC, PHP = 15.6, 4.0                                   # Zahn-Phasen für die Montageansicht
    pin_asm = side(pinion().rotate([0, 0, PHP]).translate([mx, my, L1]))
    cmp_asm = side(compound().rotate([0, 0, PHC]).translate([ix, iy, L1]))
    cov_asm = side(cover_local())
    slv_asm = side(sleeve_local())
    parts = {"haelfte_links": left, "haelfte_rechts": right, "abzug": trg, "lenkrad": whl,
             "ritzel": pin_asm, "zwischenrad": cmp_asm, "deckel": cov_asm, "huelse": slv_asm}
    allp = dict(parts); allp.update(dummies())
    allp["abzug_+"] = trigger(TRIG_ANG); allp["abzug_-"] = trigger(-TRIG_ANG)
    names = list(allp)
    for i in range(len(names)):
        for j in range(i+1, len(names)):
            a, b = names[i], names[j]
            if {a, b} & {"abzug"} and {a, b} & {"abzug_+", "abzug_-"}: continue
            if {a, b} == {"abzug_+", "abzug_-"}: continue
            v = (allp[a] ^ allp[b]).volume()
            if v > 0.05: print("KOLLISION", a, b, round(v, 2))
    pr = {"haelfte_links": left.rotate([0, 90, 0]), "haelfte_rechts": right.rotate([0, -90, 0]),
          "abzug": trg.translate([-TRIG_X[0], 0, 0]).rotate([0, -90, 0]),
          "lenkrad": wheel_local().rotate([180, 0, 0]), "ritzel": pinion(),
          "zwischenrad": compound(), "getriebedeckel": cover_local().rotate([180, 0, 0]),
          "lagerhuelse": sleeve_local()}
    for k, m in pr.items():
        b = m.bounding_box(); m = m.translate([-(b[0]+b[3])/2, -(b[1]+b[4])/2, -b[2]])
        t = to_tm(m); t.export(f"stl_v10/{k}.stl")
        print(k, "dicht", t.is_watertight, "Größe", np.round(t.extents, 1), "Teile", len(t.split(only_watertight=False)))
    b = (left + right).bounding_box(); print("Gesamt", np.round(np.array(b[3:]) - np.array(b[:3]), 1))
