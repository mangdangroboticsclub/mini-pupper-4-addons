"""
PANTHER-12 head print kit v4  -  built from the fit-check result
  output 1 (side shaft)  : pan   - round metal horn in an 18.1 mm pocket on the neck frame
  output 3 (inner shaft) : tilt  - round metal horn in an 18.1 mm pocket inside the skull
  output 2 (ring)        : not used.  The jaw is fixed open.
  Screws: M2 only.
Run:  python3 print_kit4.py <outdir> [path/to/MD-300-150Actuator.step]
"""
import math, os, sys
import cadquery as cq
import panther_v3 as P

HX, HZ, ZT = P.HEAD_X, P.HEAD_Z, P.Z_TOP
Y_RING = P.Y_RING

# ---- round metal horn (from the caliper photos and the fit check) ----
HORN_D, HORN_PLATE, HORN_H = 17.5, 2.0, 4.3
POCKET_D, POCKET_DEPTH, FLOOR = 18.1, 1.0, 2.9          # fit1 station 3, same floor as the coupon
SLOT = (5.7, 5.2, 2.3)                                   # slot centre radius, length, width (as on the coupon)
M2_CLEAR, M2_PILOT, STUB = 2.4, 1.7, 5.3

def horn_seat_2d():
    """cut pattern of fit1 station 3, drawn on XY around the origin: 4 radial slots + M2 centre hole"""
    c = cq.Workplane("XY").circle(1.25).extrude(1)
    for a in (0, 90, 180, 270):
        c = c.union(cq.Workplane("XY").center(SLOT[0], 0).slot2D(SLOT[1], SLOT[2]).extrude(1).rotate((0, 0, 0), (0, 0, 1), a))
    return c

def scaled_z(s, t):
    return cq.Workplane("XY").add(s.val().transformGeometry(cq.Matrix([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, t, 0]])))

# ---------------------------------------------------------------- tilt: horn on output 3
Y_DISC = Y_RING + 0.4 + HORN_H            # outer face of the horn disc (horn stops where the spline starts)
Y_W0 = Y_DISC - POCKET_DEPTH              # web inner face (pocket rim)
Y_W1 = Y_DISC + FLOOR                     # web outer face

def horn_cut_y(y0, y1):
    """slots + centre hole through a Y slab"""
    return scaled_z(horn_seat_2d(), y1 - y0 + 2).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1 + 1, 0))

JAW_SCREW = (25.0, 3.0)      # in the head frame; 25 mm from the tilt axis, so the jaw arms pass OUTSIDE the module's 20 mm radius

def skull():
    outer = P.skull_outer()
    st = [(x, P.inset(P.sym(p), 1.6)) for x, p in P.SKULL_ST]
    st[0] = (st[0][0] - 6, st[0][1]); st[-1] = (st[-1][0] - 2.0, st[-1][1])
    s = outer.cut(P.loft_x(st))
    s = s.cut(cq.Workplane("XY").box(68, 50, 40).translate((-4, 0, -32)))          # open underneath
    s = s.cut(cq.Workplane("XY").box(21, 50, 26).translate((22.5, 0, -17)))        # room for the jaw arms
    for sgn in (1, -1):
        s = s.cut(P.eye_cutter(sgn))
    s = s.cut(P.ycyl(20.8, P.Y_BACK - 0.8, Y_RING - 0.1))                          # running clearance round the module
    # tilt web: carries the horn pocket, fused into crown and brow
    web2d = cq.Workplane("XY").polyline([(-8, -11), (14, -11), (14, 31), (3, 31), (3, 19.3), (-8, 19.3)]).close()
    web = P.xz_slab(web2d, Y_W0, Y_W1).intersect(outer)
    web = web.cut(P.ycyl(POCKET_D / 2, Y_W0 - 1, Y_DISC))                          # horn pocket (open toward the module)
    web = web.cut(horn_cut_y(Y_W0, Y_W1))
    s = s.union(web)
    for sgn in (1, -1):                                                            # cheek openings (screwdriver access / caps)
        s = s.cut(P.ycyl(9.5, 21, 40) if sgn > 0 else P.ycyl(9.5, -40, -21))
        s = s.cut(P.ycyl(M2_CLEAR / 2, 20, 40, *JAW_SCREW) if sgn > 0 else P.ycyl(M2_CLEAR / 2, -40, -20, *JAW_SCREW))   # jaw screws
    return s

def jaw():
    """fixed jaw: body + cross bar + two side arms inside the cheeks, one M2 screw through each cheek"""
    st = [(x, P.inset(P.sym(p), 1.6 + 0.15)) for x, p in P.SKULL_ST]
    cavity = P.loft_x(st)                                                          # inside of the skull
    j = P.jaw_body()
    bar = cq.Workplane("XY").box(5, 44, 5).translate((30.5, 0, -17))
    for sgn in (1, -1):
        y0, y1 = (17.0, 22.0) if sgn > 0 else (-22.0, -17.0)
        a = P.xz_slab(P.hull2(JAW_SCREW, 3.5, (30.5, -17), 3.0), y0, y1)
        pad = (P.ycyl(3.5, 21.5, 28, *JAW_SCREW) if sgn > 0 else P.ycyl(3.5, -28, -21.5, *JAW_SCREW)).intersect(cavity)   # boss out to the cheek wall
        a = a.union(pad)
        a = a.cut(P.ycyl(M2_PILOT / 2, 16, 29, *JAW_SCREW) if sgn > 0 else P.ycyl(M2_PILOT / 2, -29, -16, *JAW_SCREW))
        j = j.union(a)
    return j.union(bar)        # nothing to trim: arms and pads already stay inside the cavity

def cheek_cap():
    c = cq.Workplane("XY").circle(11).extrude(1.0).faces(">Z").edges().chamfer(0.5)
    return c.union(cq.Workplane("XY").circle(9.35).circle(7.8).extrude(1.8).translate((0, 0, -1.8)))

# ---------------------------------------------------------------- pan: horn on output 1, neck frame
WF = 20.0                                # frame width
Z_HORN_OUT = HZ - 22.6 - HORN_H          # outer (lower) face of the pan horn disc = pocket floor
Z_ARM1 = Z_HORN_OUT + POCKET_DEPTH       # lower-arm top (pocket rim)
Z_ARM0 = Z_HORN_OUT - FLOOR              # lower-arm underside
ZS_TOP, TOP_T = HZ + 21.0, 3.4
X_SP0, X_SP1, X_FOOT = 51.5, 59.5, 31.5

def neck_frame():
    prof = (cq.Workplane("XY")
            .polyline([(X_FOOT, ZT), (X_SP1 + 4, ZT), (X_SP1 + 4, Z_ARM0), (HX + 11, Z_ARM0), (HX + 11, Z_ARM1),
                       (X_SP1 + 10, Z_ARM1), (X_SP1, Z_ARM1 + 10), (X_SP1, ZS_TOP), (X_SP0, ZS_TOP),
                       (X_SP0, Z_ARM1), (X_FOOT, Z_ARM1)]).close())
    f = P.xz_slab(prof, -WF / 2, WF / 2)
    f = f.cut(cq.Workplane("XY").workplane(offset=Z_HORN_OUT).center(HX, 0).circle(POCKET_D / 2).extrude(5))        # horn pocket
    f = f.cut(scaled_z(horn_seat_2d(), 12).translate((HX, 0, Z_ARM0 - 4)))                                           # slots + M2 centre
    f = f.edges("|Z").fillet(2.5)
    f = f.cut(cq.Workplane("XY").workplane(offset=ZT - 1).pushPoints([(36, 5.5), (36, -5.5), (46, 5.5), (46, -5.5)]).circle(M2_CLEAR / 2).extrude(12))
    f = f.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 10).pushPoints([(55.5, 5), (55.5, -5)]).circle(M2_PILOT / 2).extrude(11))
    return f

def top_arm():
    a = cq.Workplane("XY").box(X_SP1 - X_SP0 + 5, WF, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP))
    a = a.union(cq.Workplane("XY").box(HX - X_SP0, 8, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP)))
    a = a.union(cq.Workplane("XY").workplane(offset=ZS_TOP).center(HX, 0).circle(5.5).extrude(TOP_T))
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).center(HX, 0).circle(STUB / 2).extrude(6))
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).pushPoints([(55.5, 5), (55.5, -5)]).circle(M2_CLEAR / 2).extrude(6))
    return a

PED_H = 30.0
def bench_stand():
    zb = ZT - PED_H
    base = cq.Workplane("XY").box(140, 90, 3, centered=(False, True, False)).translate((12, 0, zb - 3)).edges("|Z").fillet(8)
    ped = cq.Workplane("XY").box(36, 30, PED_H, centered=(False, True, False)).translate((27, 0, zb))
    s = base.union(ped)
    for y in (-15, 12):
        s = s.union(cq.Workplane("XY").polyline([(63, zb), (88, zb), (63, zb + 22)]).close().extrude(3)
                    .rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y + 3, 0)))
    return s.cut(cq.Workplane("XY").workplane(offset=ZT - 10).pushPoints([(36, 5.5), (36, -5.5), (46, 5.5), (46, -5.5)]).circle(M2_PILOT / 2).extrude(11))

# ---------------------------------------------------------------- preview / clash models
def horn_model():
    """axis +Z, boss from z=0 (servo side) up, disc on top"""
    h = cq.Workplane("XY").circle(3.6).extrude(HORN_H - HORN_PLATE)
    d = cq.Workplane("XY").workplane(offset=HORN_H - HORN_PLATE).circle(HORN_D / 2).extrude(HORN_PLATE)
    return h.union(d).cut(cq.Workplane("XY").circle(2.4).extrude(HORN_H))

def place_head(s, tilt, pan):
    s = s.rotate((0, 0, 0), (0, 1, 0), -tilt).translate((HX, 0, HZ))
    return s.rotate((HX, 0, 0), (HX, 0, 1), pan)

def assembled(pan=0.0, tilt=0.0, stand=False):
    pan_horn = horn_model().rotate((0, 0, 0), (1, 0, 0), 180).translate((HX, 0, HZ - 22.6))
    tilt_horn = horn_model().rotate((0, 0, 0), (1, 0, 0), -90).translate((0, Y_RING + 0.4, 0))
    parts = [("neck_frame", neck_frame(), P.BLACK), ("top_arm", top_arm(), P.BLACK), ("pan_horn", pan_horn, P.STEEL),
             ("module", P.servo_head(pan), P.MOTOR),
             ("tilt_horn", place_head(tilt_horn, tilt, pan), P.STEEL),
             ("skull", place_head(skull(), tilt, pan), P.BLACK),
             ("jaw", place_head(jaw(), tilt, pan), P.BLACK)]
    if stand: parts.append(("bench_stand", bench_stand(), P.CARBON))
    return parts

def to_bed(s):
    b = s.val().BoundingBox()
    return s.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))

PRINT = {
    "black/01_skull":         (skull,       lambda s: s.rotate((0, 0, 0), (0, 1, 0), -90)),     # open back on the bed, nose up
    "black/02_jaw":           (jaw,         lambda s: s.rotate((0, 0, 0), (0, 1, 0), -90)),     # rear of the arms on the bed, chin up
    "black/03_neck_frame":    (neck_frame,  lambda s: s.rotate((0, 0, 0), (1, 0, 0), 90)),      # on its side
    "black/04_neck_top_arm":  (top_arm,     lambda s: s),
    "yellow/05_cheek_cap_x2": (cheek_cap,   lambda s: s.rotate((0, 0, 0), (1, 0, 0), 180)),     # face down
    "optional/06_bench_stand": (bench_stand, lambda s: s),
}

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "kit4"
    if len(sys.argv) > 2: P.servo_raw(sys.argv[2])
    for name, (fn, orient) in PRINT.items():
        os.makedirs(os.path.dirname(os.path.join(out, name)), exist_ok=True)
        s = to_bed(orient(fn())); b = s.val().BoundingBox()
        cq.exporters.export(s, os.path.join(out, name + ".stl"), tolerance=0.03, angularTolerance=0.15)
        print(f"{name:26s} bed {b.xlen:6.1f} x {b.ylen:6.1f} mm, height {b.zlen:5.1f} mm, {s.val().Volume()/1000*1.24:5.1f} g solid PLA")

# ---------------------------------------------------------------- top arm for the real module:
# the side opposite output 1 is a 6 x 10 x 2.5 bearing with the cable coming out through its bore.
def top_arm_bearing(pin_d=5.85, notches=0):
    PIN_ID, PIN_L, GROOVE = 4.3, 3.8, 2.2
    a = cq.Workplane("XY").box(X_SP1 - X_SP0 + 5, WF, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP))
    a = a.union(cq.Workplane("XY").box(HX - X_SP0, 8, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP)))
    a = a.union(cq.Workplane("XY").workplane(offset=ZS_TOP).center(HX, 0).circle(6.0).extrude(TOP_T))
    a = a.union(cq.Workplane("XY").workplane(offset=ZS_TOP - PIN_L).center(HX, 0).circle(pin_d / 2).extrude(PIN_L))      # pin into the bearing bore
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - PIN_L - 1).center(HX, 0).circle(PIN_ID / 2).extrude(PIN_L + TOP_T + 2))   # cable up through the pin
    a = a.cut(cq.Workplane("XY").box(11, PIN_ID, PIN_L + TOP_T + 2, centered=(False, True, False)).translate((HX - 11, 0, ZS_TOP - PIN_L - 1)))  # open the pin and ring to the rear
    a = a.cut(cq.Workplane("XY").box(HX - 11 - X_SP0 + 1, PIN_ID, GROOVE + 1, centered=(False, True, False)).translate((X_SP0 - 1, 0, ZS_TOP + TOP_T - GROOVE)))  # cable groove back to the post
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).pushPoints([(55.5, 5), (55.5, -5)]).circle(M2_CLEAR / 2).extrude(6))
    for i in range(notches):
        a = a.cut(cq.Workplane("XY").box(1.6, 3, TOP_T + 2).translate((X_SP0 + 3 + i * 3.2, WF / 2, ZS_TOP + TOP_T / 2)))
    return a

# ================================================================== 3-DOF head (v6)
#   output 1  pan   round horn in the neck-frame pocket            (unchanged, already printed)
#   output 2  tilt  skull web bolted to the ring, 4x M1.6           (copy of fit2 station 2, which fitted)
#   output 3  jaw   round horn in a pocket on the jaw              (copy of fit1 station 3, which fitted)
RING_FLOOR, RING_T, RING_RECESS_R, RING_CENTRE_D = 1.0, 2.6, 9.7, 7.8
JAW_LIFT = 0.4                              # jaw horn stops where the spline starts, 0.4 mm above the ring face (STEP)
SHAFT_TIP = 3.45                            # inner-shaft tip above the ring face (STEP)
Y_JD = Y_RING + JAW_LIFT + HORN_H           # outer face of the jaw horn disc

def skull3():
    outer = P.skull_outer()
    st = [(x, P.inset(P.sym(p), 1.6)) for x, p in P.SKULL_ST]
    st[0] = (st[0][0] - 6, st[0][1]); st[-1] = (st[-1][0] - 2.0, st[-1][1])
    s = outer.cut(P.loft_x(st))
    s = s.cut(cq.Workplane("XY").box(68, 50, 40).translate((-4, 0, -32)))          # open underneath
    s = s.cut(cq.Workplane("XY").box(21, 50, 26).translate((22.5, 0, -17)))        # room for the jaw arm
    for sgn in (1, -1):
        s = s.cut(P.eye_cutter(sgn))
    s = s.cut(P.ycyl(20.8, P.Y_BACK - 0.8, Y_RING - 0.1))                          # running clearance round the module
    y0 = Y_RING + 0.05; y1 = y0 + RING_T
    web2d = cq.Workplane("XY").polyline([(-8, -11), (14, -11), (14, 31), (3, 31), (3, 19.3), (-8, 19.3)]).close()
    web = P.xz_slab(web2d, y0, y1).intersect(outer)
    web = web.cut(P.ycyl(RING_RECESS_R, y0 + RING_FLOOR, y1 + 1))                  # recess: screw heads + jaw horn disc run here
    web = web.cut(P.ycyl(RING_CENTRE_D / 2, y0 - 1, y1 + 1))                       # inner shaft and jaw horn boss pass through
    for sx in (1, -1):
        for sz in (1, -1):
            web = web.cut(P.ycyl(0.95, y0 - 1, y1 + 1, sx * 3.89, sz * 3.89))      # 4x M1.6 on an 11 mm circle
    s = s.union(web)
    s = s.cut(P.ycyl(9.5, 21, 40)).cut(P.ycyl(9.5, -40, -21))                      # cheek openings
    return s

def jaw3():
    """moving jaw: horn pocket pad on output 3 + arm + cross bar + jaw body (left side only)"""
    yr, yo = Y_JD - POCKET_DEPTH, Y_JD + FLOOR
    pad = P.xz_slab(P.hull2((0, 0), 12, (30.5, -17), 3.0), yr, yo)
    pad = pad.cut(P.ycyl(POCKET_D / 2, yr - 1, Y_JD))                              # horn pocket, open toward the module
    pad = pad.cut(horn_cut_y(yr, yo))                                              # 4 slots + M2 centre
    bar = cq.Workplane("XY").box(5, yo + 12, 5).translate((30.5, (yo - 12) / 2, -17))
    return P.jaw_body().union(bar).union(pad)

def assembled3(pan=0.0, tilt=0.0, jaw_open=12.0, pin=5.85):
    ja = tilt - (jaw_open - P.JAW_CLOSED)
    pan_horn = horn_model().rotate((0, 0, 0), (1, 0, 0), 180).translate((HX, 0, HZ - 22.6))
    jaw_horn = horn_model().rotate((0, 0, 0), (1, 0, 0), -90).translate((0, Y_RING + JAW_LIFT, 0))
    heads = None                                                                   # M1.6 pan heads on the web floor, 1.3 tall
    for sx in (1, -1):
        for sz in (1, -1):
            h = P.ycyl(1.5, Y_RING + 0.05 + RING_FLOOR, Y_RING + 0.05 + RING_FLOOR + 1.3, sx * 3.89, sz * 3.89)
            heads = h if heads is None else heads.union(h)
    return [("neck_frame", neck_frame(), P.BLACK), ("top_arm", top_arm_cup(), P.BLACK), ("pan_horn", pan_horn, P.STEEL),
            ("module", P.servo_head(pan), P.MOTOR),
            ("skull", place_head(skull3(), tilt, pan), P.BLACK),
            ("ring_screws", place_head(heads, tilt, pan), P.STEEL),
            ("jaw_horn", place_head(jaw_horn, ja, pan), P.STEEL),
            ("jaw", place_head(jaw3(), ja, pan), P.PURPLE)]

def lift_bushing(length):
    """optional: sits on the inner-shaft tip inside the horn bore and lifts the jaw horn clear of the M1.6 heads"""
    return cq.Workplane("XY").circle(2.0).circle(1.25).extrude(length)

# ---------------------------------------------------------------- top arm, cup version:
# the module's 6 x 10 x 2.5 bearing sits on a hollow stub and stands proud of the housing.
# The arm holds the bearing's OUTER ring in a 10 mm cup; the cable comes out through the stub.
def top_arm_cup(cup_d=10.1, notches=0):   # 10.1 confirmed on the printed part (1-notch arm)
    CUP_DEPTH, WIRE_D, SLOT_W, GROOVE = 2.3, 6.6, 4.6, 2.2
    R_END = cup_d / 2 + 1.7
    a = cq.Workplane("XY").box(X_SP1 - X_SP0 + 5, WF, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP))
    a = a.union(cq.Workplane("XY").box(HX - X_SP0, 8, TOP_T, centered=(False, True, False)).translate((X_SP0, 0, ZS_TOP)))
    a = a.union(cq.Workplane("XY").workplane(offset=ZS_TOP).center(HX, 0).circle(R_END).extrude(TOP_T))
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).center(HX, 0).circle(cup_d / 2).extrude(1 + CUP_DEPTH))        # cup over the bearing's outer ring
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).center(HX, 0).circle(WIRE_D / 2).extrude(TOP_T + 2))           # cable up through the roof
    a = a.cut(cq.Workplane("XY").box(R_END + 3, SLOT_W, TOP_T + 2, centered=(False, True, False)).translate((HX - R_END - 3, 0, ZS_TOP - 1)))  # side slot: slip the wires in
    a = a.cut(cq.Workplane("XY").box(HX - R_END - 2 - X_SP0 + 1, SLOT_W, GROOVE + 1, centered=(False, True, False)).translate((X_SP0 - 1, 0, ZS_TOP + TOP_T - GROOVE)))  # cable groove
    a = a.cut(cq.Workplane("XY").workplane(offset=ZS_TOP - 1).pushPoints([(55.5, 5), (55.5, -5)]).circle(M2_CLEAR / 2).extrude(6))
    for i in range(notches):
        a = a.cut(cq.Workplane("XY").box(1.6, 3, TOP_T + 2).translate((X_SP0 + 3 + i * 3.2, WF / 2, ZS_TOP + TOP_T / 2)))
    return a
