"""
PANTHER-12 V3  -  V2 chassis, one 3-axis head module (pan / tilt / jaw), no tail
12x CubeMars AK40-10 (legs) + 1x MangDang MD-300-150 3-in-1 actuator (head pan, tilt, jaw)
Parametric CadQuery model.  Units mm.  X forward, Y left, Z up.
Origin: body centre on the plane of the abad / hip-pitch axes.

Run:  python3 panther_v3.py <outdir> [path/to/MD-300-150Actuator.step]
"""
import math, os, sys
import cadquery as cq
import linkage

# ----------------------------------------------------------------------------
# PARAMETERS
# ----------------------------------------------------------------------------
# --- leg actuator envelope (CubeMars AK40-10 V3.0: O53 x 40.2, 190 g) --------
M_D, M_L = 53.0, 40.2
M_FLH = 3.0       # output flange protrusion   (PLACEHOLDER - verify on drawing)
M_FLD = 32.0      # output flange diameter     (PLACEHOLDER)
M_OUT_PCD, M_OUT_N = 22.0, 6      # output bolt circle, M3   (PLACEHOLDER)
M_STA_PCD, M_STA_N = 44.0, 4      # stator bolt circle, M3   (PLACEHOLDER)
M_HL = M_L - M_FLH

# --- body ----------------------------------------------------------------------
ABAD_Y   = 28.0
ABAD_X0  = 28.0    # abad motor rear face (was 52 in V1)
BODY_HW  = 57.5
SIDE_T   = 1.5     # CF
DECK_T   = 1.5     # CF
BH_T     = 3.0     # CF motor bulkhead (was 4 mm 7075)
RING_T   = 3.0     # CF ring bulkhead
RING_X   = 56.0
Z_BOT, Z_TOP = -30.0, 32.0
BODY_XE  = RING_X + RING_T

# --- leg -----------------------------------------------------------------------
BRK_T    = 4.0
HIP_X    = ABAD_X0 + M_L + BRK_T + 1.8 + M_D / 2      # 100.5
TM_Y0    = 22.0
L1, L2   = 100.0, 105.0
CRANK    = 20.0
T_IN, T_CAV, T_OUT = 2.5, 11.5, 2.0   # CF inner plate / cavity / CF outer plate
HIP_R, KNEE_R = 30.0, 12.0
FOOT_R   = 12.0
FLEX_MIN, FLEX_MAX = 30.0, 135.0
TILT, FLEX = 40.0, 80.0

Y_T0  = TM_Y0 + M_L               # thigh inner face
Y_C0  = Y_T0 + T_IN
Y_C1  = Y_C0 + T_CAV
Y_T1  = Y_C1 + T_OUT              # knee-motor housing seats here
Y_FL  = Y_T1 - M_FLH              # knee-motor flange tip = crank face
Y_KM1 = Y_T1 + M_HL               # knee motor rear face
Y_ROD = (Y_C0 + 0.5, Y_C0 + 5.0)
Y_CRK = (Y_FL - 5.0, Y_FL)
Y_CALF= (Y_C0 + 0.5, Y_FL)

# --- head: ONE MD-300-150 (3 outputs: side shaft = pan, top ring = tilt, top inner shaft = jaw) ---
HEAD_X, HEAD_Z = 92.0, 63.0       # pan axis (vertical) and tilt/jaw axis (lateral) meet here
SERVO_YSHIFT = 1.35               # puts the module's side-output axis on the robot centreline
SERVO_MASS = 65.0                 # g, MangDang README
PAN, HEADTILT, JAW = 0.0, 0.0, 12.0   # exported pose
JAW_CLOSED = 5.0                  # the jaw is drawn 5 deg open; jaw_open=0 rotates it shut

# --- colours ---------------------------------------------------------------------
BLACK  = cq.Color(0.04, 0.04, 0.05)
CARBON = cq.Color(0.10, 0.10, 0.12)
PURPLE = cq.Color(0.42, 0.10, 0.78)
VIOLET = cq.Color(0.70, 0.35, 1.00)
MOTOR  = cq.Color(0.17, 0.17, 0.20)
STEEL  = cq.Color(0.70, 0.70, 0.72)
BONE   = cq.Color(0.92, 0.90, 0.84)
GHOST  = cq.Color(0.25, 0.60, 0.90, 0.35)
RHO = dict(al=2.81, cf=1.55, pacf=1.15, tpu=1.20, tpu_hollow=0.45, steel=7.85, ti=4.43)

# ----------------------------------------------------------------------------
# HELPERS
# ----------------------------------------------------------------------------
def xz_slab(wp2d, y0, y1):
    return wp2d.extrude(y1 - y0).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1, 0))

def yz_slab(wp2d, x0, x1):
    return wp2d.extrude(x1 - x0).rotate((0, 0, 0), (1, 1, 1), 120).translate((x0, 0, 0))

def hull2(c1, r1, c2, r2):
    (x1, y1), (x2, y2) = c1, c2
    d = math.hypot(x2 - x1, y2 - y1); ang = math.atan2(y2 - y1, x2 - x1)
    beta = math.asin((r1 - r2) / d)
    def pt(c, r, a): return (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
    a_up, a_dn = ang + math.pi / 2 - beta, ang - math.pi / 2 + beta
    p1u, p2u, p1d, p2d = pt(c1, r1, a_up), pt(c2, r2, a_up), pt(c1, r1, a_dn), pt(c2, r2, a_dn)
    back, front = pt(c1, r1, ang + math.pi), pt(c2, r2, ang)
    return (cq.Workplane("XY").moveTo(*p1u).lineTo(*p2u).threePointArc(front, p2d)
            .lineTo(*p1d).threePointArc(back, p1u).close())

def link2(p1, r1, p2, r2, w):
    return (cq.Workplane("XY").moveTo(*p1).circle(r1).extrude(1)
            .union(cq.Workplane("XY").moveTo(*p2).circle(r2).extrude(1))
            .union(hull2(p1, w / 2, p2, w / 2 - 1e-3).extrude(1)))

def slab_from_solid(s2d, y0, y1):
    m = cq.Matrix([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, y1 - y0, 0]])
    s = cq.Workplane("XY").add(s2d.val().transformGeometry(m))
    return s.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1, 0))

def polar(n, pcd, phase=0.0):
    return [(pcd / 2 * math.cos(math.radians(phase + 360 * i / n)),
             pcd / 2 * math.sin(math.radians(phase + 360 * i / n))) for i in range(n)]

def ycyl(r, y0, y1, x=0.0, z=0.0, r_in=None):
    w = cq.Workplane("XY").circle(r)
    if r_in: w = w.circle(r_in)
    return w.extrude(y1 - y0).rotate((0, 0, 0), (1, 0, 0), 90).translate((x, y1, z))

def motor():
    m = cq.Workplane("XY").circle(M_D / 2).extrude(M_HL)
    m = m.faces(">Z").edges().chamfer(1.0).faces("<Z").edges().chamfer(1.0)
    m = m.union(cq.Workplane("XY").workplane(offset=M_HL).circle(M_FLD / 2).extrude(M_FLH))
    m = m.faces(">Z").workplane().pushPoints(polar(M_OUT_N, M_OUT_PCD)).hole(2.5, 5)
    m = m.faces("<Z").workplane().pushPoints(polar(M_STA_N, M_STA_PCD, 45)).hole(2.5, 5)
    for z in (10, 14, 18, 22):
        m = m.cut(cq.Workplane("XY").workplane(offset=z).circle(M_D / 2 + 1).circle(M_D / 2 - 0.8).extrude(1.6))
    return m

def along(m, axis, at):
    rot = {"+X": ((0, 1, 0), 90), "-X": ((0, 1, 0), -90),
           "+Y": ((1, 0, 0), -90), "-Y": ((1, 0, 0), 90)}[axis]
    return m.rotate((0, 0, 0), rot[0], rot[1]).translate(at)

def loft_x(stations, ruled=True, origin=(0, 0, 0)):
    wp = cq.Workplane("YZ", origin=(origin[0] + stations[0][0], origin[1], origin[2])).polyline(stations[0][1]).close()
    for (xa, _), (xb, sec) in zip(stations[:-1], stations[1:]):
        wp = wp.workplane(offset=xb - xa).polyline(sec).close()
    return wp.loft(ruled=ruled, combine=True)

def sym(pts):
    """half section [(y>0, z) bottom->top] -> closed symmetric polygon"""
    return [(-y, z) for y, z in pts] + [(y, z) for y, z in reversed(pts)]

def inset(sec, t):
    cy = sum(p[0] for p in sec) / len(sec); cz = sum(p[1] for p in sec) / len(sec)
    out = []
    for y, z in sec:
        d = math.hypot(y - cy, z - cz)
        k = max(d - t * 1.25, 0.1) / d
        out.append((cy + (y - cy) * k, cz + (z - cz) * k))
    return out

# ----------------------------------------------------------------------------
# HEAD ACTUATOR  (user's MD-300-150 STEP: main axis = its +Y, side output 20 deg off its +Z)
# After rot_y(160): side output shaft points straight down (-Z), pivot stub straight up.
# ----------------------------------------------------------------------------
_SERVO = None
def servo_raw(path=None):
    """module in its own 'upright' frame: main axis Y, side shaft down, origin on the main axis"""
    global _SERVO
    if _SERVO is None:
        path = path or os.environ.get("MD300_STEP", "MD-300-150Actuator.step")
        if os.path.exists(path):
            c = cq.Compound.makeCompound(cq.importers.importStep(path).solids().vals())
            _SERVO = cq.Workplane("XY").add(c).rotate((0, 0, 0), (0, 1, 0), 160)
        else:   # envelope measured from that file
            b = ycyl(20, -22.8, 10.7).union(ycyl(11.75, 10.7, 11.05)).union(ycyl(2.75, 11.0, 14.55))
            b = b.union(cq.Workplane("XY").box(18.6, 27.7, 12.6).translate((0, -7.75, -16.3)))
            b = b.union(cq.Workplane("XY").circle(3).extrude(8).translate((0, -1.35, -26.1)))
            b = b.union(cq.Workplane("XY").circle(2.5).extrude(5.1).translate((0, -1.35, 18)))
            _SERVO = b
    return _SERVO

def _rot(axis, deg, about=(0, 0, 0)):
    p = cq.Location(cq.Vector(*about)); m = cq.Location(cq.Vector(*[-v for v in about]))
    return p * cq.Location(cq.Vector(0, 0, 0), cq.Vector(*axis), deg) * m

def servo_head(pan=0.0):
    s = servo_raw().translate((HEAD_X, SERVO_YSHIFT, HEAD_Z))
    return s.rotate((HEAD_X, 0, 0), (HEAD_X, 0, 1), pan)

SERVO_LOCS = {"servo_head": _rot((0, 0, 1), PAN, (HEAD_X, 0, 0)) * cq.Location(cq.Vector(HEAD_X, SERVO_YSHIFT, HEAD_Z))}

# ----------------------------------------------------------------------------
# BODY
# ----------------------------------------------------------------------------
CH_A = (BODY_HW + SIDE_T, -13.0); CH_B = (46.0, Z_BOT); CHINE_T = 1.0

def bulkhead_outline():
    zt, zb = Z_TOP - DECK_T, Z_BOT + DECK_T
    pts = [(-BODY_HW, zt), (BODY_HW, zt), (BODY_HW, -11), (43, zb), (-43, zb), (-BODY_HW, -11)]
    return cq.Workplane("XY").polyline(pts).close()

def motor_bulkhead(sign):
    s = bulkhead_outline().extrude(BH_T).edges("|Z").fillet(4)
    for y in (ABAD_Y, -ABAD_Y):
        s = s.cut(cq.Workplane("XY").center(y, 0).circle(17).extrude(BH_T))
        s = s.cut(cq.Workplane("XY").center(y, 0).pushPoints(polar(M_STA_N, M_STA_PCD, 45)).circle(1.7).extrude(BH_T))
    s = s.cut(cq.Workplane("XY").center(0, 1).rect(12, 40).extrude(BH_T))
    s = s.rotate((0, 0, 0), (1, 1, 1), 120)
    return s.translate((ABAD_X0 - BH_T if sign > 0 else -ABAD_X0, 0, 0))

def ring_bulkhead(sign):
    s = bulkhead_outline().extrude(RING_T).edges("|Z").fillet(4)
    for y in (ABAD_Y, -ABAD_Y):
        s = s.cut(cq.Workplane("XY").center(y, 0).circle(M_D / 2 + 0.1).extrude(RING_T))
    s = s.rotate((0, 0, 0), (1, 1, 1), 120)
    return s.translate((RING_X if sign > 0 else -RING_X - RING_T, 0, 0))

def chine(sign):
    (ay, az), (by, bz) = CH_A, CH_B
    L = math.hypot(by - ay, bz - az)
    n = (-(az - bz) / L * CHINE_T, (ay - by) / L * CHINE_T)
    pts = [(ay, az), (by, bz), (by + n[0], bz + n[1]), (ay + n[0], az + n[1])]
    c = yz_slab(cq.Workplane("XY").polyline(pts).close(), -BODY_XE, BODY_XE)
    return c if sign > 0 else c.mirror("XZ")

def side_plate(sign):
    L, zlo = 2 * BODY_XE, -11.5
    H = Z_TOP - zlo; zc = (Z_TOP + zlo) / 2
    s = cq.Workplane("XY").center(0, zc).rect(L, H).extrude(SIDE_T).edges("|Z").fillet(4)
    n = 4; pitch = (L - 24) / n
    for i in range(n):
        xc = -L / 2 + 12 + pitch * (i + 0.5); h = H - 16
        up = (i % 2 == 0)
        pts = ([(xc - pitch / 2 + 3, zc - h / 2), (xc + pitch / 2 - 3, zc - h / 2), (xc, zc + h / 2)] if up
               else [(xc - pitch / 2 + 3, zc + h / 2), (xc + pitch / 2 - 3, zc + h / 2), (xc, zc - h / 2)])
        s = s.cut(cq.Workplane("XY").polyline(pts).close().extrude(SIDE_T))
    s = s.rotate((0, 0, 0), (1, 0, 0), 90)
    return s.translate((0, BODY_HW + SIDE_T if sign > 0 else -BODY_HW, 0))

def deck(top=True):
    s = cq.Workplane("XY").rect(2 * BODY_XE, 2 * (BODY_HW if top else 43.0)).extrude(DECK_T).edges("|Z").fillet(4)
    if top:
        s = s.cut(cq.Workplane("XY").center(-8, 0).rect(22, 56).extrude(DECK_T))          # harness to bay
        s = s.cut(cq.Workplane("XY").pushPoints([(-42, 30), (-42, -30), (16, 40), (16, -40)]).circle(7).extrude(DECK_T))
    else:
        s = s.cut(cq.Workplane("XY").rarray(12, 1, 4, 1).slot2D(40, 5, 90).extrude(DECK_T))
    return s.translate((0, 0, Z_TOP - DECK_T if top else Z_BOT))

SHELL_ST = [(-66, sym([(18, 32.2), (26, 39), (14, 47)])),
            (-42, sym([(57, 32.2), (57, 40), (26, 57)])),      # haunch
            (-2,  sym([(50, 32.2), (50, 37), (20, 47)])),      # waist
            (38,  sym([(57, 32.2), (57, 42), (30, 61)])),      # shoulder hump
            (60,  sym([(36, 32.2), (40, 38), (20, 50)]))]

def shell_mid():
    s = loft_x(SHELL_ST)
    try:
        r = s.faces("<Z").shell(-1.3)
        ok = r.val().isValid() and r.val().Volume() < 0.6 * s.val().Volume()
    except Exception:
        ok = False
    s = r if ok else s
    s = s.cut(cq.Workplane("XY").box(26, 38, 100).translate((49, 0, 60)))        # notch for the neck frame
    return s, ok

def battery_placeholder():
    return cq.Workplane("XY").box(35, 76, 33).translate((0, 0, Z_BOT + DECK_T + 1 + 16.5))

def electronics_envelope():
    return cq.Workplane("XY").box(84, 56, 9).translate((-6, 0, Z_TOP + 0.8 + 4.5))

# ----------------------------------------------------------------------------
# HEAD  (head frame: origin where pan and tilt axes meet, x forward, z up)
# skull = mask open at the back and underneath; it rides on the module's top ring (tilt).
# jaw rides on the module's inner shaft, coaxial with the tilt axis.
# ----------------------------------------------------------------------------
SKULL_ST = [(-8,  [(19, -22), (29, -8), (28, 13), (17, 31)]),
            (10,  [(19, -23), (30, -8), (28, 12), (17, 30)]),
            (20,  [(18, -22), (28, -8), (26, 9), (15, 25)]),
            (30,  [(14, -10), (22, -6), (21, 8), (13, 17)]),     # brow / cheek step
            (44,  [(11, -8), (15, -5), (14, 2), (8, 8)]),
            (56,  [(8, -7), (10, -4), (9, 0), (5, 3.5)])]
Y_RING = SERVO_YSHIFT + 11.1        # module ring-output face
Y_SHAFT = SERVO_YSHIFT + 14.55      # inner shaft tip
Y_BACK = SERVO_YSHIFT - 22.8        # module rear cover

def skull_outer():
    return loft_x([(x, sym(p)) for x, p in SKULL_ST])

def skull():
    outer = skull_outer()
    st = [(x, inset(sym(p), 1.5)) for x, p in SKULL_ST]
    st[0] = (st[0][0] - 6, st[0][1]); st[-1] = (st[-1][0] - 2.0, st[-1][1])     # open back, closed nose
    s = outer.cut(loft_x(st))
    s = s.cut(cq.Workplane("XY").box(68, 50, 40).translate((-4, 0, -32)))      # open underneath, back to the jaw
    s = s.cut(cq.Workplane("XY").box(19, 50, 26).translate((21.5, 0, -17)))   # slots for the jaw arms
    # tilt spider: plate from the ring output up into the crown (left side, forward of the pan axis)
    sp = ycyl(12, Y_RING, Y_RING + 2).union(cq.Workplane("XY").box(10, 2, 32).translate((6, Y_RING + 1, 16)))
    sp = sp.cut(ycyl(3.2, Y_RING - 1, Y_RING + 3)).intersect(outer)
    piv = ycyl(6, -31, Y_BACK - 0.1).intersect(outer)                           # passive pivot on the module rear
    return s.union(sp).union(piv)

def eye_cutter(sign):
    b = cq.Workplane("XY").box(15, 13, 3.6).rotate((0, 0, 0), (1, 0, 0), sign * 22)
    return b.translate((25.5, sign * 16.5, 12.5))

def jaw_body():
    return loft_x([(28, [(-12, -21.5), (12, -21.5), (13, -14.5), (-13, -14.5)]),
                   (40, [(-8, -20.5), (8, -20.5), (8.5, -15.5), (-8.5, -15.5)]),
                   (52, [(-5, -19.5), (5, -19.5), (5.5, -16.5), (-5.5, -16.5)])])

def jaw():
    j = jaw_body()
    yr0, yr1 = Y_BACK - 2.6, Y_BACK - 0.6                      # right arm, just outside the module rear cover
    bar = cq.Workplane("XY").box(5, Y_SHAFT + 3.1 - yr0, 5).translate((30.5, (Y_SHAFT + 3.1 + yr0) / 2, -17))
    armL = xz_slab(hull2((0, 0), 6.5, (30.5, -17), 2.5), Y_SHAFT + 0.1, Y_SHAFT + 3.1)
    armR = xz_slab(hull2((0, 0), 9, (30.5, -17), 2.5), yr0, yr1).cut(ycyl(6.2, yr0 - 1, yr1 + 1))
    return j.union(bar).union(armL).union(armR)

def fang(x, y, z0, length, r, up=False):
    c = cq.Workplane("XY").add(cq.Solid.makeCone(r, 0.25, length))
    if not up: c = c.rotate((0, 0, 0), (1, 0, 0), 180)
    return c.translate((x, y, z0))

def fangs_upper():
    f = fang(45, 10.4, -6.6, 10.5, 2.4).union(fang(45, -10.4, -6.6, 10.5, 2.4))
    f = f.union(fang(36, 12.6, -7.6, 5.5, 1.7)).union(fang(36, -12.6, -7.6, 5.5, 1.7))
    return f.cut(skull_outer())

def fangs_lower():
    f = fang(47, 4.2, -17.2, 4.5, 1.7, up=True).union(fang(47, -4.2, -17.2, 4.5, 1.7, up=True))
    f = f.union(fang(40, 7.5, -16.2, 3, 1.3, up=True)).union(fang(40, -7.5, -16.2, 3, 1.3, up=True))
    return f.cut(jaw_body())

def ear(sign):
    e = cq.Workplane("XY").polyline([(-4, 26), (14, 26), (-5, 40)]).close().extrude(3.5)
    e = e.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, 1.75, 0))
    e = e.rotate((5, 0, 27), (6, 0, 27), sign * -26).translate((0, sign * 17, 0))
    return e.cut(skull_outer())

def neck_frame():
    """fixed C-yoke (global frame): spine on the front of the top deck, lower arm with the
    pan drive socket, upper arm with the pivot hole."""
    zl0, zl1 = HEAD_Z - 30.6, HEAD_Z - 26.6
    zu0, zu1 = HEAD_Z + 20.4, HEAD_Z + 24.4
    xs0, xs1 = 55.5, 59.5
    spine = cq.Workplane("XY").box(xs1 - xs0, 14, zu1 - Z_TOP, centered=(True, True, False)).translate(((xs0 + xs1) / 2, 0, Z_TOP))
    spine = spine.cut(cq.Workplane("XY").box(10, 7, zu0 - zl1 - 12, centered=(True, True, False)).translate(((xs0 + xs1) / 2, 0, zl1 + 6)))
    foot = cq.Workplane("XY").box(20, 34, 2.5, centered=(True, True, False)).translate((xs1 - 10, 0, Z_TOP))
    def arm(z0, z1):
        a = cq.Workplane("XY").box(HEAD_X - xs0, 10, z1 - z0, centered=(False, True, False)).translate((xs0, 0, z0))
        return a.union(cq.Workplane("XY").workplane(offset=z0).center(HEAD_X, 0).circle(6).extrude(z1 - z0))
    lower = arm(zl0, zl1).union(cq.Workplane("XY").workplane(offset=zl1).center(HEAD_X, 0).circle(5.5).extrude(3.4))
    upper = arm(zu0, zu1)
    f = spine.union(foot).union(lower).union(upper)
    return f.cut(cq.Workplane("XY").workplane(offset=zl0 + 1.5).center(HEAD_X, 0).circle(3.1).extrude(200))

MOVING = ("skull", "eye_lenses", "fangs_upper", "ear_L", "ear_R", "jaw", "fangs_lower")

def build_head(pan=PAN, tilt=HEADTILT, jaw_open=JAW):
    """global-frame parts.  pan>0 looks left, tilt>0 nose up, jaw_open>0 opens the mouth."""
    def place(s, ang):
        s = s.rotate((0, 0, 0), (0, 1, 0), -ang).translate((HEAD_X, 0, HEAD_Z))
        return s.rotate((HEAD_X, 0, 0), (HEAD_X, 0, 1), pan)
    sk = skull(); eyes = None
    for sgn in (1, -1):
        c = eye_cutter(sgn); e = sk.intersect(c)
        eyes = e if eyes is None else eyes.union(e); sk = sk.cut(c)
    ja = tilt - (jaw_open - JAW_CLOSED)
    return [("neck_frame", neck_frame(), BLACK, "al"),
            ("servo_head", servo_head(pan), MOTOR, "servo"),
            ("skull", place(sk, tilt), BLACK, "pacf"),
            ("eye_lenses", place(eyes, tilt), VIOLET, "pacf"),
            ("fangs_upper", place(fangs_upper(), tilt), BONE, "pacf"),
            ("ear_L", place(ear(1), tilt), BLACK, "tpu"),
            ("ear_R", place(ear(-1), tilt), BLACK, "tpu"),
            ("jaw", place(jaw(), ja), BLACK, "pacf"),
            ("fangs_lower", place(fangs_lower(), ja), BONE, "pacf")]

# ----------------------------------------------------------------------------
# LEG  (LEFT side, hip-pitch axis through the local origin)
# ----------------------------------------------------------------------------
def hip_bracket(front=True):
    dx = (ABAD_X0 + M_L) - HIP_X
    disc = cq.Workplane("XY").center(ABAD_Y, 0).circle(18).extrude(BRK_T)
    disc = disc.cut(cq.Workplane("XY").center(ABAD_Y, 0).pushPoints(polar(M_OUT_N, M_OUT_PCD)).circle(1.7).extrude(BRK_T))
    disc = disc.cut(cq.Workplane("XY").center(ABAD_Y, 0).circle(5).extrude(BRK_T))
    disc = disc.rotate((0, 0, 0), (1, 1, 1), 120).translate((dx, 0, 0))
    wall = hull2((dx + 8, 0), 18, (0, 0), M_D / 2 + 0.5).extrude(BRK_T)
    wall = wall.union(cq.Workplane("XY").center(dx + BRK_T / 2 + 5, 0).rect(BRK_T + 10, 36).extrude(BRK_T))
    wall = wall.cut(cq.Workplane("XY").circle(16).extrude(BRK_T))
    wall = wall.cut(cq.Workplane("XY").pushPoints(polar(M_STA_N, M_STA_PCD, 45)).circle(1.7).extrude(BRK_T))
    wall = wall.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, TM_Y0, 0))
    b = disc.union(wall)
    for z in (13, -16.5):
        g = (cq.Workplane("XY").polyline([(dx + BRK_T - 0.5, 11), (dx + BRK_T - 0.5, TM_Y0 - BRK_T + 0.5),
                                           (dx + 24, TM_Y0 - BRK_T + 0.5)]).close().extrude(3.5).translate((0, 0, z)))
        b = b.union(g)
    b = b.cut(cq.Workplane("XY").box(60, 200, 200).translate((dx - 30, 0, 0)))
    return b if front else b.mirror("YZ")

def uw(u, w):
    return (w, -u)

POSTS_UW = [(-22, 10), (0, 24), (24, 13), (48, 11), (68, 3)]

def thigh_profile():
    return hull2((0, 0), HIP_R, (0, -L1), KNEE_R)

def _thigh_common(s, y0, y1):
    posts = cq.Workplane("XY").pushPoints([uw(*p) for p in POSTS_UW]).circle(1.6)
    s = s.cut(xz_slab(posts, y0 - 1, y1 + 1))
    s = s.cut(ycyl(3, y0 - 1, y1 + 1, 0, -L1))
    s = s.cut(xz_slab(hull2((-7, -36), 8, (-5, -60), 5.5), y0 - 1, y1 + 1))
    return s

def thigh_inner():
    """2.5 mm CF plate, bolted to the thigh-motor output flange."""
    s = xz_slab(thigh_profile(), Y_T0, Y_C0)
    s = s.cut(xz_slab(cq.Workplane("XY").pushPoints(polar(M_OUT_N, M_OUT_PCD)).circle(1.7), Y_T0 - 1, Y_C0 + 1))
    s = s.cut(ycyl(4, Y_T0 - 1, Y_C0 + 1))
    return _thigh_common(s, Y_T0, Y_C0)

def thigh_outer():
    """2.0 mm CF plate, carries the knee-motor stator."""
    s = xz_slab(thigh_profile(), Y_C1, Y_T1)
    s = s.cut(ycyl(M_FLD / 2 + 1, Y_C1 - 1, Y_T1 + 1))
    s = s.cut(xz_slab(cq.Workplane("XY").pushPoints(polar(M_STA_N, M_STA_PCD, 45)).circle(1.7), Y_C1 - 1, Y_T1 + 1))
    return _thigh_common(s, Y_C1, Y_T1)

def thigh_posts():
    out = None
    for p in POSTS_UW:
        x, z = uw(*p)
        c = ycyl(3, Y_C0, Y_C1, x, z, r_in=1.25)
        out = c if out is None else out.union(c)
    return out

def _fb(flex):
    return linkage.solve(flex, L1=L1, a=CRANK, b=CRANK, c=L1)

def crank(flex):
    th, P, Q = _fb(flex); p = uw(*P)
    s2 = link2((0, 0), 14, p, 5.5, 9)
    s2 = s2.cut(cq.Workplane("XY").pushPoints(polar(M_OUT_N, M_OUT_PCD)).circle(1.7).extrude(1))
    s2 = s2.cut(cq.Workplane("XY").circle(5).extrude(1))
    s2 = s2.cut(cq.Workplane("XY").moveTo(*p).circle(2.0).extrude(1))
    return slab_from_solid(s2, *Y_CRK)

def rod(flex):
    th, P, Q = _fb(flex); p, q = uw(*P), uw(*Q)
    s2 = link2(p, 5.5, q, 5.5, 7)
    s2 = s2.cut(cq.Workplane("XY").pushPoints([p, q]).circle(2.0).extrude(1))
    return slab_from_solid(s2, *Y_ROD)

def pins(flex):
    th, P, Q = _fb(flex); out = None
    for pt in (uw(*P), uw(*Q)):
        c = ycyl(2.0, Y_ROD[0], Y_CRK[1], pt[0], pt[1])
        out = c if out is None else out.union(c)
    return out.union(ycyl(3, Y_T0, Y_T1, 0, -L1))

def calf_parts():
    yc = (Y_CALF[0] + Y_CALF[1]) / 2
    blade = slab_from_solid(link2((0, 0), 9, (0, -42), 5.5, 11), *Y_CALF)
    lever2 = link2((0, 0), 9, (0, CRANK), 5.5, 9)
    lever2 = lever2.cut(cq.Workplane("XY").moveTo(0, CRANK).circle(2.0).extrude(1))
    blade = blade.union(slab_from_solid(lever2, *Y_CRK))
    blade = blade.union(cq.Workplane("XY").circle(7).extrude(18).translate((0, yc, -58)))
    blade = blade.cut(cq.Workplane("XY").circle(5.05).extrude(16).translate((0, yc, -58)))
    blade = blade.cut(ycyl(6, yc - 20, yc + 20))
    blade = blade.cut(xz_slab(hull2((0, -15), 2.6, (0, -31), 2.2), Y_CALF[0] - 1, Y_CALF[1] + 1))
    tube = cq.Workplane("XY").circle(5).circle(4).extrude(L2 - 4 - 42).translate((0, yc, -L2 + 4))
    foot = (cq.Workplane("XY").sphere(FOOT_R).intersect(cq.Workplane("XY").box(40, 17, 40))).translate((0, yc, -L2))
    foot = foot.union(cq.Workplane("XY").circle(7.5).extrude(14).translate((0, yc, -L2 + 5)))
    foot = foot.cut(cq.Workplane("XY").circle(5.05).extrude(20).translate((0, yc, -L2 + 1)))
    brg = cq.Workplane("XY").circle(6).circle(3).extrude(4).rotate((0, 0, 0), (1, 0, 0), 90)
    brgs = brg.translate((0, Y_CALF[0] + 4.2, 0)).union(brg.translate((0, Y_CALF[1] - 0.2, 0)))
    return blade, tube, foot, brgs

def bumper():
    b = cq.Workplane("XY").circle(M_D / 2 + 1).circle(M_D / 2 - 7).extrude(2.5)
    b = b.cut(cq.Workplane("XY").rect(14, 70).extrude(2.5))
    return b.rotate((0, 0, 0), (1, 0, 0), -90).translate((0, Y_KM1, 0))

def build_leg(tilt=TILT, flex=FLEX, front=True, abad=0.0):
    parts = []
    def posed(s): return s.rotate((0, 0, 0), (0, 1, 0), tilt)
    def calf_posed(s): return posed(s.rotate((0, 0, 0), (0, 1, 0), -flex).translate((0, 0, -L1)))
    parts.append(("hip_bracket", hip_bracket(front), PURPLE, "al"))
    parts.append(("motor_thigh", along(motor(), "+Y", (0, TM_Y0, 0)), MOTOR, "motor"))
    parts.append(("thigh_inner", posed(thigh_inner()), CARBON, "cf"))
    parts.append(("thigh_outer", posed(thigh_outer()), CARBON, "cf"))
    parts.append(("thigh_posts", posed(thigh_posts()), PURPLE, "al"))
    parts.append(("motor_knee", posed(along(motor(), "-Y", (0, Y_KM1, 0))), MOTOR, "motor"))
    parts.append(("side_bumper", posed(bumper()), VIOLET, "tpu"))
    parts.append(("knee_crank", posed(crank(flex)), PURPLE, "al"))
    parts.append(("knee_rod", posed(rod(flex)), PURPLE, "al"))
    parts.append(("pins_axle", posed(pins(flex)), STEEL, "ti"))
    blade, tube, foot, brgs = calf_parts()
    parts.append(("calf_blade", calf_posed(blade), PURPLE, "al"))
    parts.append(("calf_tube", calf_posed(tube), CARBON, "cf"))
    parts.append(("foot", calf_posed(foot), VIOLET, "tpu"))
    parts.append(("knee_bearings", calf_posed(brgs), STEEL, "steel"))
    if abad:
        parts = [(n, s.rotate((0, ABAD_Y, 0), (1, ABAD_Y, 0), abad), c, m) for n, s, c, m in parts]
    return parts

def place_leg(parts, corner):
    x = HIP_X if corner[0] == "F" else -HIP_X
    out = []
    for n, s, c, m in parts:
        if corner[1] == "R": s = s.mirror("XZ")
        out.append((f"{corner}_{n}", s.translate((x, 0, 0)), c, m))
    return out

# ----------------------------------------------------------------------------
# ASSEMBLY
# ----------------------------------------------------------------------------
def build_body():
    parts = []
    for sgn, tag in ((1, "front"), (-1, "rear")):
        parts.append((f"bulkhead_motor_{tag}", motor_bulkhead(sgn), CARBON, "cf"))
        parts.append((f"bulkhead_ring_{tag}", ring_bulkhead(sgn), CARBON, "cf"))
        for ys, side in ((1, "L"), (-1, "R")):
            parts.append((f"motor_abad_{tag[0].upper()}{side}",
                          along(motor(), "+X" if sgn > 0 else "-X", (sgn * ABAD_X0, ys * ABAD_Y, 0)), MOTOR, "motor"))
    parts += [("side_plate_L", side_plate(1), CARBON, "cf"), ("side_plate_R", side_plate(-1), CARBON, "cf"),
              ("chine_L", chine(1), CARBON, "cf"), ("chine_R", chine(-1), CARBON, "cf"),
              ("deck_top", deck(True), CARBON, "cf"), ("belly_pan", deck(False), CARBON, "cf")]
    mid, ok = shell_mid()
    parts.append(("shell_mid", mid, BLACK, "pacf" if ok else "skin"))
    parts.append(("battery_6S_placeholder", battery_placeholder(), GHOST, "battery"))
    parts.append(("electronics_envelope", electronics_envelope(), GHOST, "none"))
    return parts

def build_all(tilt=TILT, flex=FLEX, pan=PAN, headtilt=HEADTILT, jaw_open=JAW):
    groups = {"body": build_body(), "head": build_head(pan, headtilt, jaw_open)}
    for corner in ("FL", "FR", "RL", "RR"):
        groups["leg_" + corner] = place_leg(build_leg(tilt, flex, front=(corner[0] == "F")), corner)
    return groups

SKIN_T = 1.3
BATTERY_G = 140.0

def mass_g(solid, mat):
    v = solid.val()
    if mat == "motor":   return 190.0
    if mat == "servo":   return SERVO_MASS
    if mat == "battery": return BATTERY_G
    if mat == "none":    return 0.0
    if mat == "skin":    return v.Area() * SKIN_T / 1000.0 * RHO["pacf"] * 0.85
    return v.Volume() / 1000.0 * RHO[mat]

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out"
    if len(sys.argv) > 2: servo_raw(sys.argv[2])
    os.makedirs(os.path.join(out, "parts"), exist_ok=True)
    groups = build_all()
    asm = cq.Assembly(name="PANTHER-12-V3")
    rep = []; total = 0.0
    for g, parts in groups.items():
        sub = cq.Assembly(name=g)
        for n, s, c, m in parts:
            if n in SERVO_LOCS:      # one shared servo definition, two placements (keeps the STEP small)
                sub.add(servo_raw().val(), name=n, color=c, loc=SERVO_LOCS[n])
            else:
                sub.add(s, name=n, color=c)
            mg = mass_g(s, m); total += mg; rep.append((g, n, m, mg))
        asm.add(sub, name=g)
    asm.export(os.path.join(out, "PANTHER-12-V3_assembly.step"))
    uniq = {}
    for g in ("body", "head"):
        for n, s, c, m in groups[g]:
            if not n.startswith(("motor_", "servo_")) and m not in ("battery", "none"):
                uniq[n] = s
    for n, s, c, m in groups["leg_FL"]:
        if not n.endswith(("motor_thigh", "motor_knee", "knee_bearings", "pins_axle")):
            uniq["leg_" + n[3:] + ("_FRONT" if "bracket" in n else "")] = s
    for n, s, c, m in groups["leg_RL"]:
        if "bracket" in n: uniq["leg_hip_bracket_REAR"] = s
    uniq["AK40-10_envelope_PLACEHOLDER"] = motor()
    for n, s in uniq.items():
        cq.exporters.export(s, os.path.join(out, "parts", n + ".step"))
    with open(os.path.join(out, "mass_report.txt"), "w") as f:
        for g, n, m, mg in rep:
            f.write(f"{g:10s} {n:28s} {m:8s} {mg:8.1f} g\n")
        f.write(f"\nMODELLED TOTAL {total:8.1f} g  (excl. fasteners, wiring, electronics)\n")
    print(open(os.path.join(out, "mass_report.txt")).read())
