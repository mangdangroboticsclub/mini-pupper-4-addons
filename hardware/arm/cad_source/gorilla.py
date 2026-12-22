"""
GOLDBACK - a small knuckle-walking gorilla on 4x MangDang MD-300-150 (one module per limb, 12 joints).
Units mm. Body frame: X forward along the spine, Y left, Z up (perpendicular to the spine).
In the standing pose the body is pitched nose-up by PITCH, so shoulders sit higher than hips.

Each module:  output 1 (side shaft)  -> body: limb swings in/out (abduction)
              output 2 (ring)        -> upper limb
              output 3 (inner shaft) -> crank -> push rod -> lower limb (1:1 parallelogram)
Module interfaces are copies of the ones proven on the PANTHER head (print_kit4.py):
horn pocket 18.1 + 4 tight M2 slots, bearing cup 10.1, ring web with 4x M1.6 on 11 mm PCD.
"""
import math, os
import cadquery as cq
import panther_v3 as P, print_kit4 as K

BLACK, YELLOW = cq.Color(0.05, 0.05, 0.06), cq.Color(1.0, 0.78, 0.05)
DARK, MOTOR, STEEL, WHITE = cq.Color(0.13, 0.13, 0.15), cq.Color(0.20, 0.20, 0.23), cq.Color(0.72, 0.72, 0.74), cq.Color(0.95, 0.95, 0.95)

# ------------------------------------------------------------------ layout
XS = 32.0                           # limb stations: module origins at (+-XS, +-YA, 0)
YA = {1: 48.0, -1: 29.0}            # half spacing of the stations: front (broad shoulders), rear (narrow hips).
                                    # Arms run outboard of the legs, so they can swing past each other.
ABD_LIM = {"arm": (-8.0, 20.0), "leg": (-8.0, 12.0)}
ARM, LEG = (50.0, 58.0), (38.0, 44.0)           # upper, lower link lengths (lower = pivot to ground contact)
STAND_WORLD = {"arm": (-20.0, 20.0), "leg": (28.0, -22.0)}     # standing pose, angles from the vertical, + forward
def _reach(L, a): return sum(l * math.cos(math.radians(x)) for l, x in zip(L, a))
PITCH = math.degrees(math.asin((_reach(ARM, STAND_WORLD["arm"]) - _reach(LEG, STAND_WORLD["leg"])) / (2 * XS)))   # standing body pitch, nose up
STAND = {k: tuple(a - PITCH for a in v) for k, v in STAND_WORLD.items()}    # body-frame joint angles th1, th2 (deg from body-down, + forward)
SHOULDER_H = _reach(ARM, STAND_WORLD["arm"])                                # shoulder joint height above the ground when standing
RC, DELTA = 12.0, 30.0              # crank radius, lever offset from the lower-limb axis
K_MIN, K_MAX = 15.0, 105.0          # elbow/knee flex range (th2 - th1 for arms, th1 - th2 for legs)

# ------------------------------------------------------------------ module, frame M: +Y ring, -Z side shaft, +Z bearing
Y_RING = P.Y_RING                   # 12.45 ring face
D_HORN = 22.6 + K.HORN_H            # 26.9 outer face of the output-1 horn disc, measured along the side shaft
D_POCKET, D_PLATE = D_HORN - K.POCKET_DEPTH, D_HORN + K.FLOOR       # 25.9 pocket rim, 29.8 plate outer face
D_CUP0, CUP_T, CUP_D, CUP_DEPTH, WIRE_D, WIRE_SLOT = 21.0, 3.4, 10.1, 2.3, 6.6, 4.6

def module_M():
    return P.servo_raw().translate((0, P.SERVO_YSHIFT, 0))

# ------------------------------------------------------------------ limb layers (Y, measured from the module origin)
Y0, Y_PL = Y_RING + 0.05, 15.4                  # inner plate
Y_HD = Y_RING + K.JAW_LIFT + K.HORN_H           # 17.15 outer face of the output-3 horn disc
Y_PAD0, Y_PADF, Y_PAD1 = Y_HD - K.POCKET_DEPTH, Y_HD + K.FLOOR, 22.2     # crank: pocket rim, floor top, top
Y_BL0, Y_BL1 = 15.8, 22.2                       # lower-limb blade
Y_ROD0, Y_ROD1 = 22.5, 25.3
Y_CAP0, Y_CAP1 = 25.6, 27.6
Y_BULK = 29.0                                   # outer face of forearm / shin
RH, WALL, PAD_R, POST_R, BLADE_R, BULK_R0 = 17.8, 1.6, 11.4, 3.0, 9.0, 26.0
PEG_D, PEG_HOLE, PEG_L = 3.6, 3.95, 4.5

def d(a):
    return (math.sin(math.radians(a)), -math.cos(math.radians(a)))

def sector(c, r, a0, a1, y0, y1, step=10.0):
    n = max(2, int(abs(a1 - a0) / step) + 1)
    pts = [c] + [(c[0] + r * d(a0 + (a1 - a0) * i / n)[0], c[1] + r * d(a0 + (a1 - a0) * i / n)[1]) for i in range(n + 1)]
    return P.xz_slab(cq.Workplane("XY").polyline(pts).close(), y0, y1)

def stadium(L, r):
    return P.hull2((0, 0), r, (0, -L), r - 1e-4)

def upper_inner(L1):
    """structural half of the upper limb: plate on the ring, perimeter wall, knee post, two cap bosses"""
    s = P.xz_slab(stadium(L1, RH), Y0, Y_PL)
    wall = P.xz_slab(stadium(L1, RH), Y_PL, Y_CAP0).cut(P.xz_slab(stadium(L1, RH - WALL), Y_PL - 1, Y_CAP0 + 1))
    wall = wall.cut(sector((0, -L1), RH + 3, K_MIN - 52, K_MAX + 50, Y_PL, Y_CAP0 + 1))      # opening for the lower limb
    wall = wall.cut(box(6.0, 60, Y_PL - 1, Y_CAP0 + 1, -L1 - 60, 60))                        # push-rod side stays open
    s = s.union(wall)
    for bx, bz in BOSSES:
        s = s.union(P.ycyl(2.9, Y_PL, Y_CAP0, bx, bz).intersect(P.xz_slab(stadium(L1, RH), Y_PL, Y_CAP0)))
        s = s.cut(P.ycyl(K.M2_PILOT / 2, Y_CAP0 - 7, Y_CAP0 + 1, bx, bz))
    s = s.union(P.ycyl(POST_R, Y_PL, Y_CAP0, 0, -L1)).cut(P.ycyl(K.M2_PILOT / 2, Y_CAP0 - 7, Y_CAP0 + 1, 0, -L1))
    # ring interface (output 2): 1.0 floor, 4x M1.6 on 11 mm PCD, 7.8 centre hole, recess for the screw heads
    s = s.cut(P.ycyl(K.RING_RECESS_R, Y0 + K.RING_FLOOR, Y_PL + 1)).cut(P.ycyl(K.RING_CENTRE_D / 2, Y0 - 1, Y_PL + 1))
    for sx in (1, -1):
        for sz in (1, -1):
            s = s.cut(P.ycyl(0.95, Y0 - 1, Y_PL + 1, sx * 3.89, sz * 3.89))
    return s

BOSSES = [(-11.6, 9.6), (-11.6, -9.6)]          # cap screws, on the side away from the push rod

def upper_cap(L1):
    s = P.xz_slab(stadium(L1, RH), Y_CAP0, Y_CAP1)
    for bx, bz in BOSSES + [(0, -L1)]:
        s = s.cut(P.ycyl(K.M2_CLEAR / 2, Y_CAP0 - 1, Y_CAP1 + 1, bx, bz))
    s = s.cut(P.ycyl(11.0, Y_CAP1 - 0.6, Y_CAP1 + 1))                      # recess for the yellow badge
    return s

def badge():
    return P.ycyl(10.8, Y_CAP1 - 0.6, Y_CAP1 + 0.6)

def crank():
    """on the output-3 horn. Lobe at angle DELTA from straight down (crank angle 0). Prints with the flat outer face down."""
    c = d(DELTA); C = (RC * c[0], RC * c[1])
    s = P.ycyl(PAD_R, Y_PAD0, Y_PAD1).union(P.xz_slab(P.hull2((0, 0), 7.0, C, PEG_HOLE / 2 + 1.7), Y_PAD0, Y_PAD1))
    s = s.cut(P.ycyl(K.POCKET_D / 2, Y_PAD0 - 1, Y_HD))                    # horn pocket, open toward the module
    seat = K.horn_cut_y(Y_HD, Y_PAD1).rotate((0, 0, 0), (0, 1, 0), 45 - DELTA)   # tight slots + centre hole, 45 deg off the lobe
    cb = cq.Workplane("XY").circle(2.3).extrude(1)
    for a in (0, 90, 180, 270):
        cb = cb.union(cq.Workplane("XY").center(K.SLOT[0], 0).slot2D(K.SLOT[1] + 2.2, 4.4).extrude(1).rotate((0, 0, 0), (0, 0, 1), a))
    cb = K.scaled_z(cb, Y_PAD1 - Y_PADF + 1).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, Y_PAD1 + 1, 0))   # counterbores for the screw heads
    cb = cb.rotate((0, 0, 0), (0, 1, 0), 45 - DELTA)
    s = s.cut(seat).cut(cb)
    return s.cut(P.ycyl(PEG_HOLE / 2, Y_PAD1 - PEG_L - 0.3, Y_PAD1 + 1, *C))

def rod(L1):
    """push rod, built hanging from (0,0) to (0,-L1); pegs point toward the module"""
    s = P.xz_slab(P.hull2((0, 0), 3.4, (0, -L1), 3.4 - 1e-4), Y_ROD0, Y_ROD1)
    for z in (0, -L1):
        s = s.union(P.ycyl(PEG_D / 2, Y_ROD0 - PEG_L, Y_ROD0 + 0.1, 0, z))
    return s

def lower(L2, end_r, pad=False):
    """forearm / shin, built hanging from the elbow/knee at (0,0): club shape, blade between the upper-limb plates"""
    zc = -(L2 - end_r)
    out2d = lambda: P.hull2((0, 0), BLADE_R, (0, zc), end_r)
    s = P.xz_slab(out2d(), Y_BL0, Y_BL1)
    bulk = P.xz_slab(out2d(), Y_BL0, Y_BULK).cut(P.ycyl(BULK_R0, Y_BL0 - 1, Y_BULK + 1))
    try:
        bulk = bulk.faces(">Y").edges().fillet(3.0)
    except Exception:
        pass
    s = s.union(bulk)
    s = s.union(P.ycyl(4.0, Y_BL1 - 0.1, Y_CAP0 - 0.3))                    # collar: keeps the blade from sliding along the post
    s = s.cut(P.ycyl(POST_R + 0.2, Y_BL0 - 1, Y_BULK + 1))                 # runs on the knee post
    D = d(DELTA)
    s = s.cut(P.ycyl(PEG_HOLE / 2, Y_BL1 - PEG_L - 0.3, Y_BL1 + 1, RC * D[0], RC * D[1]))
    cutter = cq.Workplane("XY").box(80, 80, 40).translate((0, 0, -L2 + PAD_H - 20))          # everything below the pad line
    return (s.intersect(cutter) if pad else s.cut(cutter))

SPEC = {"arm": dict(L=ARM, end_r=15.0), "leg": dict(L=LEG, end_r=11.5)}
PAD_H = 5.0

def limb_parts(kind, th1=None, th2=None):
    """parts of a LEFT ARM-type limb in the limb frame (origin = module origin), posed at th1, th2.
    For legs the caller mirrors in X; for the right side in Y."""
    L1, L2 = SPEC[kind]["L"]
    if th1 is None: th1, th2 = STAND[kind]
    if kind == "leg": th1, th2 = -th1, -th2            # legs are built as X-mirrored arms
    k = th2 - th1
    assert K_MIN - 1e-6 <= k <= K_MAX + 1e-6, f"flex {k} outside {K_MIN}..{K_MAX}"
    Y = (0, 1, 0); O = (0, 0, 0)
    Kp = (L1 * d(th1)[0], 0, L1 * d(th1)[1])
    Cp = (RC * d(th2 + DELTA)[0], 0, RC * d(th2 + DELTA)[1])
    up = lambda s: s.rotate(O, Y, -th1)
    return [("upper_inner", up(upper_inner(L1)), BLACK), ("upper_cap", up(upper_cap(L1)), BLACK), ("badge", up(badge()), YELLOW),
            ("crank", crank().rotate(O, Y, -th2), DARK),
            ("rod", rod(L1).rotate(O, Y, -th1).translate(Cp), DARK),
            ("lower", lower(L2, SPEC[kind]["end_r"]).rotate(O, Y, -th2).translate(Kp), BLACK),
            ("pad", lower(L2, SPEC[kind]["end_r"], pad=True).rotate(O, Y, -th2).translate(Kp), YELLOW)]

LIMBS = {"FL": ("arm", 1, 1), "FR": ("arm", 1, -1), "RL": ("leg", -1, 1), "RR": ("leg", -1, -1)}

def place_limb(name, s, abd=0.0, is_module=False):
    kind, sx, sy = LIMBS[name]
    if not is_module:
        if kind == "leg": s = s.mirror("YZ")
        if sy < 0: s = s.mirror("XZ")
    s = s.translate((sx * XS, sy * YA[sx], 0))
    return s.rotate((0, sy * YA[sx], 0), (1, sy * YA[sx], 0), sy * abd)         # abd > 0 = foot moves away from the body

def module_for(name):
    """real module, by rotation only (it is not mirror symmetric): ring outward, bearing toward the body centre"""
    kind, sx, sy = LIMBS[name]
    m = module_M().rotate((0, 0, 0), (0, 1, 0), -90 if sx > 0 else 90)
    if sy < 0: m = m.rotate((0, 0, 0), (1, 0, 0), 180)
    return m

def horn_for(name, which):
    kind, sx, sy = LIMBS[name]
    if which == 1:      # output 1: boss toward the module, disc in the chassis end plate
        return K.horn_model().rotate((0, 0, 0), (0, 1, 0), -90 * sx).translate((sx * D_HORN, 0, 0))
    h = K.horn_model().rotate((0, 0, 0), (1, 0, 0), -90).translate((0, Y_RING + K.JAW_LIFT, 0))
    return h.mirror("XZ") if sy < 0 else h

# ------------------------------------------------------------------ chassis
X_CUP0, X_CUP1 = XS - D_CUP0 - CUP_T, XS - D_CUP0          # cup plates (bearing side of each module, toward the centre)
X_END0, X_END1 = XS + D_POCKET, XS + D_PLATE               # end plates (horn side)
Z_DECK0, Z_DECK1, Z_BOT = 23.0, 26.0, -22.0
HWB = YA[-1] + 7.0                                          # bay half width
HWF = YA[1] + 7.0                                           # front cup plate half width
PLATE_R = 11.6
END_SCREWS = [(0.0, -7.0), (0.0, 8.0), (5.5, 21.3), (-5.5, 21.3)]       # (y, z) end plate -> core
BELLY_SCREWS = []
CANOPY_SCREWS = []
SHELF_Z0, SHELF_Z1, SHELF_L = -PLATE_R, -PLATE_R + 3.0, 14.0
HEAD_SCREWS = [(X_END1 + 7.5, 9.0), (X_END1 + 7.5, -9.0)]

def box(x0, x1, y0, y1, z0, z1):
    x0, x1, y0, y1, z0, z1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1)
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def xcyl(r, x0, x1, y=0.0, z=0.0):
    x0, x1 = min(x0, x1), max(x0, x1)
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def zcyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def chassis_core():
    """T-beam spine + bay with the four bearing cups. Prints upside down (deck on the bed), no supports."""
    s = box(-X_CUP1, X_END0, -14, 14, Z_DECK0, Z_DECK1).union(box(-X_END0, -X_CUP1, -9, 9, Z_DECK0, Z_DECK1))     # spine flange (narrow between the hips)
    s = s.union(box(-X_END0, X_END0, -2.5, 2.5, -20, Z_DECK0))                         # spine web
    for sx in (1, -1):
        s = s.union(box(sx * (X_END0 - 9), sx * X_END0, -3.5, 3.5, -20, Z_DECK0))      # end boss
        s = s.union(box(sx * (X_END0 - 9), sx * X_END0, -9, 9, 19.0, Z_DECK0))         # thick flange end
    s = s.union(box(-X_CUP1, X_CUP1, -HWB, HWB, Z_DECK0, Z_DECK1))                     # bay deck
    s = s.union(box(-X_CUP0, -X_CUP1, -HWB, HWB, Z_BOT, Z_DECK0))                      # rear cup plate
    s = s.union(box(X_CUP0, X_CUP1, -HWB, HWB, Z_BOT, Z_DECK0))                        # front cup plate ...
    s = s.union(box(X_CUP0, X_CUP1, -HWF, HWF, -12.0, Z_DECK1))                        # ... with wings out to the shoulder cups
    for sy in (1, -1):
        s = s.union(box(-X_CUP0, X_CUP0, sy * (HWB - 2.5), sy * HWB, Z_BOT, Z_DECK0))  # bay side walls
    s = s.cut(box(-X_CUP0, X_CUP0, -3.5, 3.5, -21, Z_DECK0 - 0.01))                    # no web inside the bay
    for bx, by in BELLY_SCREWS:                                                         # corner posts for the belly pod
        sgx, sgy = (1 if bx > 0 else -1), (1 if by > 0 else -1)
        s = s.union(box(bx - 3.6 * sgx, sgx * X_CUP0, by - 3.5 * sgy, sgy * (HWB - 2.5), Z_BOT, Z_DECK0))
        s = s.cut(zcyl(K.M2_PILOT / 2, Z_BOT - 1, Z_BOT + 8, bx, by))
    for sx in (1, -1):
        for sy in (1, -1):
            xo, y = sx * X_CUP1, sy * YA[sx]                                            # cup face, toward the module
            s = s.cut(xcyl(CUP_D / 2, xo + sx, xo - sx * CUP_DEPTH, y, 0))             # cup over the bearing's outer ring
            s = s.cut(xcyl(WIRE_D / 2, sx * X_CUP0 - sx, xo + sx, y, 0))               # cable through
            s = s.cut(box(sx * X_CUP0 - sx, xo + sx, y - WIRE_SLOT / 2, y + WIRE_SLOT / 2, -40, 0))    # wires slip in from below
        for y, z in END_SCREWS:
            s = s.cut(xcyl(K.M2_PILOT / 2, sx * X_END0, sx * (X_END0 - 8), y, z))
    for cx, cy in CANOPY_SCREWS:
        s = s.cut(zcyl(K.M2_PILOT / 2, Z_DECK0 - 4, Z_DECK1 + 1, cx, cy))
    for sy in (1, -1):
        s = s.cut(box(-9, 9, sy * 17, sy * 30, Z_DECK0 - 1, Z_DECK1 + 1))              # cable pass-throughs to the deck
    return s

def end_plate(front=True):
    """carries the two output-1 horns of one end. Front plate also has the shelf the head sits on.
    Prints standing on its flat bottom edge, so the horn pockets come out with clean walls."""
    ya = YA[1 if front else -1]
    s = P.yz_slab(P.hull2((-ya, 0), PLATE_R, (ya, 0), PLATE_R - 1e-4), X_END0, X_END1)
    s = s.union(box(X_END0, X_END1, -9, 9, 0, Z_DECK1))                                 # tab up to the spine flange
    for sy in (1, -1):
        s = s.cut(xcyl(K.POCKET_D / 2, X_END0 - 1, X_END0 + K.POCKET_DEPTH, sy * ya, 0))
        seat = K.scaled_z(K.horn_seat_2d(), X_END1 - X_END0 + 2).rotate((0, 0, 0), (1, 1, 1), 120).translate((X_END0 - 1, sy * ya, 0))
        s = s.cut(seat)
    for y, z in END_SCREWS:
        s = s.cut(xcyl(K.M2_CLEAR / 2, X_END0 - 1, X_END1 + 1, y, z))
    if front:
        s = s.union(box(X_END1 - 0.1, X_END1 + SHELF_L, -15, 15, SHELF_Z0, SHELF_Z1))
        for hx, hy in HEAD_SCREWS:
            s = s.cut(zcyl(K.M2_CLEAR / 2, SHELF_Z0 - 1, SHELF_Z1 + 1, hx, hy))
    return s if front else s.mirror("YZ")

# ---- v3: the Mini Pupper 4 battery + ESP32 holder rides in the belly, as a drawer that slides in from behind
PK_L, PK_W, PK_T = 79.0, 55.72, 17.0            # holder (copy of the middle of the Mini Pupper base): length, width, thickness (two 1 mm studs under it sit between the rails)
PK_XC = -(XS + D_PLATE - 2.5 - 39.5)                                    # holder centre along the body
PK_ZTOP = 26.0 + 0.3 + 18.0                                 # top face of the holder (ESP32 side up)
PK_GAP, PK_RAIL, PK_WALL, PK_FLOOR = 0.4, 2.0, 2.0, 2.0
PK_Z0 = PK_ZTOP - PK_T                          # underside of the holder = top of the floor rails
PK_X1 = PK_XC + PK_L / 2 + 0.3                  # front stop
PK_X0 = PK_XC - PK_L / 2 - 5.0                  # rear end of the sleeve floor
PK_HW = PK_W / 2 + PK_GAP                       # half width of the slot
STOP_SCREWS = [(PK_XC - PK_L / 2 - 1.35, 21.0), (PK_XC - PK_L / 2 - 1.35, -21.0)]     # M2 x 8 up through the floor, just behind the holder

_PACK = None
def pack_frame():
    """printed copy of the Mini Pupper 4 base, arms removed: carries the battery and the ESP32 exactly as the original does"""
    global _PACK
    if _PACK is None:
        v = cq.importers.importStep("/home/claude/gor3/ref/base.step").val()
        w = cq.Workplane("XY").add(v).translate((9.72, -4.62, -1039.5))                 # centre the box part on the origin
        w = w.intersect(cq.Workplane("XY").box(PK_W + 0.02, 40, 90))                    # cut the two arms off flush
        w = w.rotate((0, 0, 0), (1, 0, 0), 90).rotate((0, 0, 0), (0, 0, 1), -90)        # length along x (USB / charge end to the rear), board side up
        bb = w.val().BoundingBox()
        _PACK = w.translate((PK_XC - (bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, PK_ZTOP - bb.zmax))
    return _PACK

def belly_pod():
    """belly sleeve: the holder slides in from behind on two rails and is kept by two stop screws. Open on top for the wires.
    Prints standing on its front end, no supports."""
    zt = -28.0                                                                           # top of the sleeve, under the modules
    zb = PK_Z0 - PK_RAIL - PK_FLOOR
    yo = PK_HW + PK_WALL
    s = box(PK_X0, PK_X1 + PK_WALL, -yo, yo, zb, zt)
    s = s.cut(box(PK_X0 - 1, PK_X1, -PK_HW, PK_HW, PK_Z0 - PK_RAIL, zt + 1))             # the slot
    for sy in (1, -1):
        s = s.union(box(PK_X0 + 6.0, PK_X1, sy * (PK_HW - 3.5), sy * PK_HW, PK_Z0 - PK_RAIL - 0.01, PK_Z0))            # floor rails
        s = s.union(box(PK_X0 + 6.0, PK_X1, sy * (PK_HW - 2.6), sy * PK_HW, PK_ZTOP + 0.4, zt))                        # lips over the holder
        s = s.union(box(-X_CUP1, X_CUP1, sy * PK_HW, sy * yo, zt - 0.01, Z_BOT))                                       # collar up to the bay
        bar = box(-X_CUP1, X_CUP1, sy * (PK_HW - 1.8), sy * (HWB - 2.0), Z_BOT - 2.4, Z_BOT)                           # flange with the belly screws
        wedge = cq.Workplane("XZ").polyline([(X_CUP1 - 6.0, Z_BOT - 2.4 - 6.0), (X_CUP1, Z_BOT - 2.4), (-X_CUP1, Z_BOT - 2.4), (-X_CUP1, Z_BOT - 2.4 - 6.0)]).close().extrude(-(HWB - 2.0 - yo)).translate((0, yo if sy > 0 else -(HWB - 2.0), 0))
        s = s.union(bar).union(wedge)
    s = s.cut(box(PK_X1 - 1, PK_X1 + PK_WALL + 1, -19.0, 19.0, PK_Z0 + 1.0, zt + 1))     # window in the front wall (switch end of the holder)
    for bx, by in BELLY_SCREWS:
        s = s.cut(zcyl(K.M2_CLEAR / 2, Z_BOT - 3, Z_BOT + 1, bx, by)).cut(zcyl(2.2, zb - 1, Z_BOT - 2.4, bx, by))
    for sx_, sy_ in STOP_SCREWS:
        s = s.union(zcyl(3.0, zb + 0.01, PK_Z0, sx_, sy_).intersect(box(PK_X0, 300, -yo, yo, -300, 300)))
        s = s.cut(zcyl(K.M2_PILOT / 2, zb - 1, PK_Z0 + 1, sx_, sy_))
    edge = 5.0                                                                           # rounded belly: 45 deg bevels along the bottom
    for sy in (1, -1):
        s = s.cut(cq.Workplane("YZ").polyline([(sy * (yo - edge), zb - 0.01), (sy * (yo + 0.01), zb - 0.01), (sy * (yo + 0.01), zb + edge)]).close().extrude(200).translate((-100, 0, 0)))
    s = s.cut(cq.Workplane("XZ").polyline([(PK_X0 + edge, zb - 0.01), (PK_X0 - 0.01, zb - 0.01), (PK_X0 - 0.01, zb + edge)]).close().extrude(200).translate((0, 100, 0)))   # rear lip bevelled too: stays inside the roll curve
    s = s.cut(cq.Workplane("XZ").polyline([(PK_X1 + PK_WALL - edge, zb - 0.01), (PK_X1 + PK_WALL + 0.01, zb - 0.01), (PK_X1 + PK_WALL + 0.01, zb + edge)]).close().extrude(200).translate((0, 100, 0)))
    return s

def battery():      # placeholder for the mass study: flat pack on the underside of the holder
    return box(PK_XC - 37, PK_XC + 37, -22, 14, PK_Z0 + 0.3, PK_Z0 + 6.3)

def controller():   # placeholder: ESP32 board on the upper side of the holder
    return box(PK_XC - 34, PK_XC + 34, -17, 13, PK_ZTOP - 9.0, PK_ZTOP - 1.0)

# ------------------------------------------------------------------ styling: head, back, saddle
def ell(rx, ry, rz, c=(0, 0, 0)):
    s = cq.Workplane("XY").sphere(1.0)
    m = cq.Matrix([[rx, 0, 0, c[0]], [0, ry, 0, c[1]], [0, 0, rz, c[2]]])
    return cq.Workplane("XY").add(s.val().transformGeometry(m))

HS = 0.8
HEAD_C = (XS + D_PLATE + 21.0 * HS, 0.0, 0.0)          # head centre in the body frame
HEAD_T = 2.0          # carries the whole robot during the roll
EYE_Y, EYE_C, EYE_R = 13.5, (30.5, 3.0), 9.0      # eye socket: y, (x, z) in the head frame, radius
HEAD_BLOBS = [((35, 38, 33), (0, 0, 0)),          # cranium
              ((22, 18, 15), (-9, 0, 25)),        # crest
              ((17, 24, 16), (24, 0, -14))]       # muzzle
BROW = ((9, 30, 7), (27, 0, 13.5))
EARS = ((5, 6, 10), (-4, 37.5, 5))

def head_outer(grow=0.0):
    s = None
    for (rx, ry, rz), c in HEAD_BLOBS:
        e = ell(rx + grow, ry + grow, rz + grow, c); s = e if s is None else s.union(e)
    return s

def to_body(s):
    """head frame (level in the world) -> body frame: the spine is pitched, so the head is nose-down relative to it"""
    return s.rotate((0, 0, 0), (0, 1, 0), PITCH).translate(HEAD_C)

def head():
    s = head_outer().union(ell(*BROW[0], BROW[1]))                                    # brow ridge
    for sy in (1, -1):
        s = s.union(ell(*EARS[0], (EARS[1][0], sy * EARS[1][1], EARS[1][2])))             # ears
    inner = head_outer(-HEAD_T)
    for sy in (1, -1):                                                                # keep a solid pod behind each eye
        inner = inner.cut(cq.Workplane("XY").sphere(EYE_R + 2.2).translate((EYE_C[0], sy * EYE_Y, EYE_C[1])))
    s = s.cut(inner)
    for sy in (1, -1):
        s = s.cut(cq.Workplane("XY").sphere(EYE_R).translate((EYE_C[0], sy * EYE_Y, EYE_C[1])))          # eye sockets
        s = s.cut(ell(2.4, 3.0, 2.0, (40.3, sy * 5.0, -9.5)))                         # nostrils
    mz = HEAD_BLOBS[2]
    groove = ell(mz[0][0] + 0.5, mz[0][1] + 0.5, mz[0][2] + 0.5, mz[1]).cut(ell(mz[0][0] - 1.1, mz[0][1] - 1.1, mz[0][2] - 1.1, mz[1]))
    s = s.cut(groove.intersect(cq.Workplane("XY").box(30, 60, 1.2).translate((36, 0, -20.0))))            # mouth line
    s = to_body(s)
    solid = to_body(head_outer())
    s = s.cut(box(0, X_END1 + 0.4, -60, 60, -60, 60))                                 # open at the back, against the end plate
    floor = box(X_END1 + 0.4, X_END1 + SHELF_L + 1.0, -40, 40, SHELF_Z1 + 0.2, SHELF_Z1 + 5.0).intersect(solid)
    s = s.union(floor)
    s = s.cut(box(X_END1 - 1, X_END1 + SHELF_L + 2.5, -17.5, 17.5, -60, SHELF_Z1 + 0.2))   # neck opening: shelf goes in, screws from below
    for hx, hy in HEAD_SCREWS:
        s = s.cut(zcyl(K.M2_PILOT / 2, SHELF_Z1, SHELF_Z1 + 6, hx, hy))
    return s

def eye(sy, body=True):
    e = cq.Workplane("XY").sphere(EYE_R - 0.15).translate((EYE_C[0], sy * EYE_Y, EYE_C[1]))
    e = e.cut(cq.Workplane("XY").box(40, 40, 40).translate((EYE_C[0] - 2.0 - 20, sy * EYE_Y, EYE_C[1])))       # flat back, for printing
    e = e.intersect(head_outer(0.8).union(ell(*BROW[0], BROW[1])))                  # trimmed just proud of the face
    e = e.cut(cq.Workplane("YZ").circle(3.3).extrude(40).translate((EYE_C[0] - 10, sy * EYE_Y, EYE_C[1])))   # pupil: a hole, the black socket shows through
    return to_body(e) if body else e

def pupil(sy):      # render only
    e = cq.Workplane("XY").sphere(EYE_R - 0.15).translate((EYE_C[0], sy * EYE_Y, EYE_C[1])).intersect(head_outer(0.8).union(ell(*BROW[0], BROW[1])))
    e = e.intersect(cq.Workplane("YZ").circle(3.3).extrude(40).translate((EYE_C[0] - 10, sy * EYE_Y, EYE_C[1])))
    return to_body(e.translate((-0.5, 0, 0)))

Z_CAN = 26.5
CAN_T, SADDLE_T = 2.2, 1.0                              # rolling skin, saddle inlay
# ROUND BACK (v3): a dome, not a wheel. Along the spine it is still a spiral around the balance point of the tucked robot
# (distance shrinking steadily from nape to rump, so on its back it rolls "downhill" all the way round), but across the body
# it now falls away like a real back: only the middle strip is the rolling track.
ROLL_REF = (5.4, 3.0)                                   # balance point (x, z) with arms back and legs tucked
ROLL_PROFILE = [(20, 94.5), (45, 92.3), (70, 90.1), (90, 88.4), (135, 85.3), (165, 83.2), (180, 82.0), (195, 80.9), (206, 80.0)]   # angle from +x (deg), distance
DOME = (104.0, 50.0, 95.0)                              # ellipsoid that rounds the flanks: half length, half width, half height about the balance point
X_RUMP = -(X_END1 + 2.6)                                # the rump cap starts just behind the rear plate and its screw heads
SADDLE_X = (-42.0, 6.0)

def roll_radius(a):
    A = [p[0] for p in ROLL_PROFILE]; Rr = [p[1] for p in ROLL_PROFILE]
    for k in range(len(A) - 1):
        if A[k] <= a <= A[k + 1]:
            t = (a - A[k]) / (A[k + 1] - A[k]); t = t * t * (3 - 2 * t)          # smooth blend between the listed points
            return Rr[k] + (Rr[k + 1] - Rr[k]) * t
    raise ValueError(a)

def _barrel(off=0.0):
    a0, a1 = ROLL_PROFILE[0][0], ROLL_PROFILE[-1][0]; n = 50
    pts = []
    for k in range(n + 1):
        a = a0 + (a1 - a0) * k / n; r = roll_radius(a) - off
        pts.append((ROLL_REF[0] + r * math.cos(math.radians(a)), ROLL_REF[1] + r * math.sin(math.radians(a))))
    prof = cq.Workplane("XY").moveTo(*ROLL_REF).lineTo(*pts[0]).spline(pts[1:], includeCurrent=True).close()
    return P.xz_slab(prof, -70, 70)

def _body(off=0.0):
    return _barrel(off).intersect(ell(DOME[0] - off, DOME[1] - off, DOME[2] - off, (ROLL_REF[0], 0, ROLL_REF[1])))

def _can_keep():
    return box(-300, 300, -200, 200, Z_DECK1 + 0.05, 300).union(box(-300, X_RUMP, -200, 200, -300, Z_CAN + 0.01)).cut(
        box(-300, 300, -200, 200, Z_DECK1, Z_CAN).cut(box(-X_CUP1 + 1, X_CUP1 - 1, -200, 200, Z_DECK1, Z_CAN)).cut(box(-300, X_RUMP, -200, 200, Z_DECK1, Z_CAN)))

_SHELL = {}
def _can_loft(off=0.0):
    if off not in _SHELL: _SHELL[off] = _body(off).intersect(_can_keep())
    return _SHELL[off]

def _nape_plane(t):
    """slab of thickness t just behind the front (radial) face of the back"""
    a = math.radians(ROLL_PROFILE[0][0])
    return box(0, 200, -200, 200, 0, t).rotate((0, 0, 0), (0, 1, 0), -ROLL_PROFILE[0][0]).translate((ROLL_REF[0], 0, ROLL_REF[1]))

def canopy(side=0):
    """round back + rump cap. side 0 = whole, +1 / -1 = left / right half.
    The halves print with the cut face (centre plane) on the bed; let the slicer put tree supports inside under the flank."""
    outer = _can_loft()
    s = outer.cut(_body(CAN_T))
    s = s.union(_nape_plane(1.8).intersect(outer))                                    # wall behind the head
    for cx, cy in CANOPY_SCREWS:                                                      # posts down to the spine flange
        sgn = 1 if cy > 0 else -1
        post = zcyl(3.4, Z_DECK1, 300, cx, cy).union(box(cx - 1.0, cx + 1.0, 0, sgn * 80, Z_CAN, 300)).intersect(outer)   # screw tube + bulkhead from the centre plane out to the flank
        s = s.union(post).cut(zcyl(K.M2_CLEAR / 2, Z_DECK1 - 1, 300, cx, cy)).cut(zcyl(2.2, Z_DECK1 + 5, 300, cx, cy))
    for sy in (1, -1):
        # rails that sit on the bay deck, and ribs that bear on the rear plate: the back carries the robot's weight in a roll,
        # so the load must not go through the four screw posts alone
        s = s.union(box(-X_CUP1 + 1, X_CUP1 - 1, sy * 30.0, sy * 60.0, Z_DECK1 + 0.05, Z_DECK1 + 5.0).intersect(outer))
        s = s.union(box(X_RUMP - 12, -(X_END1 + 0.35), sy * 11.0, sy * 18.0, -9.0, 9.0).intersect(outer))
    s = s.cut(to_body(head_outer(0.4)))                                               # fits round the nape
    s = s.cut(outer.cut(_body(SADDLE_T)).intersect(box(SADDLE_X[0], SADDLE_X[1], -80, 80, Z_CAN + 2, 300)))   # recess for the saddle
    if side: s = s.intersect(box(-300, 300, 0 if side > 0 else -200, 200 if side > 0 else 0, -300, 300))
    return s

def saddle():
    s = _can_loft().cut(_body(SADDLE_T)).intersect(box(SADDLE_X[0] + 0.15, SADDLE_X[1] - 0.15, -80, 80, Z_CAN + 2.2, 300))
    for cx, cy in CANOPY_SCREWS:                                                      # the two rear screws stay reachable through the saddle
        if SADDLE_X[0] < cx < SADDLE_X[1]: s = s.cut(zcyl(2.2, Z_CAN, 300, cx, cy))
    return s

# ------------------------------------------------------------------ assembly
def assembly(pose=None, abd=0.0, pitch=True, shells=True, real_module=False):
    parts = [("chassis_core", chassis_core(), BLACK), ("end_plate_front", end_plate(True), BLACK), ("end_plate_rear", end_plate(False), BLACK),
             ("belly_pod", belly_pod(), BLACK), ("pack_frame", pack_frame(), DARK), ("battery_placeholder", battery(), STEEL), ("controller_placeholder", controller(), STEEL)]
    for n, (kind, sx, sy) in LIMBS.items():
        th = (pose or {}).get(n, (pose or {}).get(kind, STAND[kind]))
        a = abd.get(n, 0.0) if isinstance(abd, dict) else abd
        for pn, s, c in limb_parts(kind, *th):
            parts.append((f"{n}_{pn}", place_limb(n, s, a), c))
        parts.append((f"{n}_module", place_limb(n, module_for(n), a, True), MOTOR))
        parts.append((f"{n}_horn1", place_limb(n, horn_for(n, 1), 0.0, True), STEEL))
        parts.append((f"{n}_horn3", place_limb(n, horn_for(n, 3), a, True), STEEL))
    if shells:
        parts += [("head", head(), BLACK), ("eye_L", eye(1), YELLOW), ("eye_R", eye(-1), YELLOW), ("pupil_L", pupil(1), BLACK), ("pupil_R", pupil(-1), BLACK), ("canopy", canopy(), BLACK), ("saddle", saddle(), YELLOW)]
    if pitch:
        parts = [(n, s.rotate((0, 0, 0), (0, 1, 0), -PITCH), c) for n, s, c in parts]
    return parts


# ====================================================================== COMPACT (v4): no rolling dome, no belly drawer
# The Mini Pupper holder (battery + ESP32) lies flat on the deck under a low back cover; ports at the rear.
SH_HW, SH_T, SH_TOP = 35.7, 1.8, PK_ZTOP + 8.0 + 1.8           # cover: half width, wall, top (8 mm above the holder for the plugs)
SH_X = (-X_END1, X_END1)
SADDLE_X, SADDLE_D = (-34.0, 4.0), 0.8
PAN_T = 1.6
PAN_SCREWS = [(6.3, 0.0), (-6.3, 0.0)]
SKIRT_X, SKIRT_Z, SIDE_SCREW = (-7.2, -0.8), 12.0, (-4.0, 17.0)   # cover screws: M2 x 8 from each side into a boss inside the bay

_core0 = chassis_core
def chassis_core():
    s = _core0()
    s = s.union(box(-9, 9, -30, 30, Z_DECK0, Z_DECK1))                                    # close the old deck openings
    for sy in (1, -1):
        s = s.cut(box(0.6, 7.0, sy * 28.3, sy * 33.3, Z_DECK0 - 1, Z_DECK1 + 1))          # cables up to the board, beside the holder
        s = s.cut(box(-0.5, X_CUP0 + 0.01, sy * (HWB - 2.6), sy * (HWB + 0.1), -8.0, 8.0))   # window: the front module's cable comes into the bay
        s = s.union(box(-X_CUP0, -0.4, sy * (HWB - 6.5), sy * (HWB - 2.5), 11.0, Z_DECK0))   # boss for the cover's side screw
        s = s.cut(cq.Workplane("XZ").circle(K.M2_PILOT / 2).extrude(7.5).translate((SIDE_SCREW[0], HWB + 0.5 if sy > 0 else -HWB + 7.0, SIDE_SCREW[1])))
    for sx in (1, -1):
        s = s.union(box(sx * (X_CUP0 - 3.4), sx * X_CUP0, -4, 4, Z_BOT, Z_BOT + 9))         # boss for the belly cover screw
    for px, py in PAN_SCREWS: s = s.cut(zcyl(K.M2_PILOT / 2, Z_BOT - 1, Z_BOT + 8, px, py))
    return s

def belly_pod():
    """belly cover: a flat lid under the cable bay"""
    s = box(-X_CUP1, X_CUP1, -HWB, HWB, Z_BOT - PAN_T, Z_BOT)
    for px, py in PAN_SCREWS: s = s.cut(zcyl(K.M2_CLEAR / 2, Z_BOT - PAN_T - 1, Z_BOT + 1, px, py))
    return s

def _loaf(off=0.0):
    L = SH_X[1] - SH_X[0] + 2 * off; W = 2 * (SH_HW + off); H = SH_TOP + off - Z_DECK1 + 12.0
    b = cq.Workplane("XY").box(L, W, H).edges("|Z").fillet(max(2.0, 11.0 + off)).faces(">Z").edges().fillet(max(2.0, 10.0 + off))
    return b.translate(((SH_X[0] + SH_X[1]) / 2, 0, SH_TOP + off - H / 2)).intersect(box(-200, 200, -200, 200, Z_DECK1, 200))

def saddle():
    return _loaf(0.0).cut(_loaf(-SADDLE_D)).intersect(box(SADDLE_X[0], SADDLE_X[1], -100, 100, Z_DECK1 + 9.0, 100))

def canopy(side=0):
    """low back cover over the holder. Open at the rear for the USB / charge end. Prints upside down, no supports."""
    s = _loaf(0.0).cut(_loaf(-SH_T).intersect(box(-200, 200, -200, 200, Z_DECK1 - 1, SH_TOP - SH_T)))
    s = s.cut(_loaf(0.0).cut(_loaf(-SADDLE_D)).intersect(box(SADDLE_X[0] - 0.15, SADDLE_X[1] + 0.15, -100, 100, Z_DECK1 + 8.85, 100)))   # recess for the saddle inlay
    s = s.cut(box(SH_X[0] - 1, SH_X[0] + 6, -22, 22, Z_DECK1 + 1.5, PK_ZTOP + 2.0))        # rear window: ports
    s = s.cut(box(SH_X[1] - 6, SH_X[1] + 1, -9.5, 9.5, Z_DECK1 - 1, Z_DECK1 + 0.6))        # clears the front plate's tab
    s = s.cut(box(SH_X[0] - 1, SH_X[0] + 6, -9.5, 9.5, Z_DECK1 - 1, Z_DECK1 + 0.6))
    for sy in (1, -1):
        s = s.cut(box(X_CUP1 - 1, SH_X[1] + 1, sy * 30.0, sy * 60, Z_DECK1 - 1, Z_DECK1 + 1.6))      # room over the shoulder modules when they swing
        sk = box(SKIRT_X[0], SKIRT_X[1], sy * (HWB + 0.25), sy * (HWB + 2.2), SKIRT_Z, Z_DECK1 + 3.0)   # skirt down the bay wall
        s = s.union(sk).union(box(SKIRT_X[0], SKIRT_X[1], sy * (SH_HW - SH_T), sy * (HWB + 2.2), Z_DECK1, Z_DECK1 + 3.0)).cut(cq.Workplane("XZ").circle(K.M2_CLEAR / 2).extrude(8).translate((SIDE_SCREW[0], sy * (HWB + 1) + 4, SIDE_SCREW[1])))
        for hx in (PK_XC - 30, PK_XC + 30):                                                  # ribs that keep the holder from sliding sideways / lifting
            s = s.union(box(hx - 1.2, hx + 1.2, sy * (PK_W / 2 + 0.5), sy * (SH_HW - SH_T + 0.1), PK_ZTOP - 6.0, SH_TOP - SH_T + 0.1))
            s = s.union(box(hx - 1.2, hx + 1.2, sy * (PK_W / 2 - 5.0), sy * (SH_HW - SH_T + 0.1), PK_ZTOP + 0.4, SH_TOP - SH_T + 0.1))
    s = s.union(box(PK_XC + PK_L / 2 + 0.6, PK_XC + PK_L / 2 + 2.4, -12, 12, PK_ZTOP - 8.0, SH_TOP - SH_T + 0.1))       # stop in front of the holder
    return s

_hs = lambda s: cq.Workplane("XY").add(s.val().transformGeometry(cq.Matrix([[HS, 0, 0, 0], [0, HS, 0, 0], [0, 0, HS, 0]])))
_to_body0 = to_body
def to_body(s): return _to_body0(_hs(s))

def assembly(pose=None, abd=0.0, pitch=True, shells=True, real_module=False, limbs="carbon"):
    import carbon as C
    parts = [("chassis_core", chassis_core(), BLACK), ("end_plate_front", end_plate(True), BLACK), ("end_plate_rear", end_plate(False), BLACK),
             ("belly_cover", belly_pod(), BLACK), ("pack_frame", pack_frame(), DARK), ("battery_placeholder", battery(), STEEL), ("controller_placeholder", controller(), STEEL)]
    for n, (kind, sx, sy) in LIMBS.items():
        th = (pose or {}).get(n, (pose or {}).get(kind, STAND[kind]))
        a = abd.get(n, 0.0) if isinstance(abd, dict) else abd
        for pn, s, c in C.limb_parts(kind, *th):
            parts.append((f"{n}_{pn}", place_limb(n, s, a), c))
        parts.append((f"{n}_module", place_limb(n, module_for(n), a, True), MOTOR))
        parts.append((f"{n}_horn1", place_limb(n, horn_for(n, 1), 0.0, True), STEEL))
    if shells:
        parts += [("head", head(), BLACK), ("eye_L", eye(1), YELLOW), ("eye_R", eye(-1), YELLOW), ("pupil_L", pupil(1), BLACK), ("pupil_R", pupil(-1), BLACK), ("canopy", canopy(), BLACK), ("saddle", saddle(), YELLOW)]
    if pitch:
        parts = [(n, s.rotate((0, 0, 0), (0, 1, 0), -PITCH), c) for n, s, c in parts]
    return parts
