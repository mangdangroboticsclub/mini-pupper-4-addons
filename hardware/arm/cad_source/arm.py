"""arm.py - PUPPER ARM: a 3-joint arm for the Mini Pupper 4 from ONE MD-300-150 module.
  joint 1 (side shaft)   = turn left / right. The module stands upright and turns on its own side shaft.
  joint 2 (ring)         = shoulder
  joint 3 (inner shaft)  = elbow, through the Mini Pupper leg horn and a push rod (same linkage as a leg)
The arm itself is the gorilla's carbon arm (upper_arm, rod_arm, lower_arm, 2 mm plate, Mini Pupper horn + bearing).
It bolts on with the four screws of the Mini Pupper's yellow top cover (47 x 71 mm, M2).
Frame: the Mini Pupper body frame, mm: x forward, y left, z up. Top of the cover = z 13.9.
Angles: yaw + = to the left. th1 / th2 = upper arm / forearm, 90 = straight up, 180 = straight forward (at yaw 0)."""
import math, numpy as np, cadquery as cq
import gorilla as G, carbon as C, print_kit4 as K, panther_v3 as P
box, zcyl = G.box, G.zcyl
Z_COVER = 13.9
SCREWS = [(23.5, 36.4), (-23.5, 36.4), (23.5, -34.6), (-23.5, -34.6)]        # the top cover's own four screws (measured on base_top_cover.stl)
AX = (0.0, 0.9)                                                              # turret axis = middle of the cover
FOOT_H, PLATE_T, ROOM_H = 0.0, 3.0, 8.0                                      # the plate lies on the cover (windows over the speaker, mic and vent holes); cable room
Z_PL0 = Z_COVER + FOOT_H; Z_PL1 = Z_PL0 + PLATE_T; Z_CUP0 = Z_PL1 + ROOM_H; Z_CUP1 = Z_CUP0 + G.CUP_T
Z0 = Z_CUP1 + G.D_CUP0                                                       # module origin = shoulder axis height (51.8)
Z_BR0, Z_BR1 = Z0 + G.D_POCKET, Z0 + G.D_PLATE                               # bridge = the plate that holds the yaw horn
TUR_R, POST_R = 17.0, 30.5
YAW_LIM, TH1_LIM, Z_MIN = (-105.0, 75.0), (60.0, 180.0), 30.0
def to_world(s, yaw=0.0):
    """limb frame (x = side shaft, y = ring side, z) -> body frame: side shaft up, ring on the right, arm reaching forward"""
    s = s.rotate((0, 0, 0), (1, 0, 0), -yaw)
    return s.rotate((0, 0, 0), (0, 1, 0), -90).rotate((0, 0, 0), (0, 0, 1), 180).translate((AX[0], AX[1], Z0))
PX, PY = (-16.0, -2.0), (AX[1] + 30.6, 39.6)         # post: on the left edge of the cover, a little behind the turret
def _post(z0, z1): return box(PX[0], PX[1], PY[0], PY[1], z0, z1)
def base():
    """spider on the four cover screws + cable room + bearing cup + post, one print"""
    plate = cq.Workplane("XY").box(55.0, 78.2, PLATE_T).edges("|Z").fillet(5.0).translate((0, 0.9, Z_PL0 + PLATE_T / 2))      # same footprint as the yellow cover
    s = plate.union(zcyl(TUR_R, Z_PL0 + 0.3, Z_CUP1, *AX))
    s = s.union(box(PX[0], PX[1], PY[0], PY[1], Z_PL0 + 0.3, Z_BR0))
    for w in ((-16.3, 18.0, 19.3, 30.6), (-18.0, 18.0, -30.0, -18.5), (17.6, 25.5, -6.0, 7.5)):      # windows: speaker + mic (left), right side, vent slots (front)
        s = s.cut(cq.Workplane("XY").box(w[1] - w[0], w[3] - w[2], PLATE_T + 2).edges("|Z").fillet(2.0).translate(((w[0] + w[1]) / 2, (w[2] + w[3]) / 2, Z_PL0 + PLATE_T / 2)).cut(zcyl(TUR_R + 0.01, 0, 200, *AX)))
    s = s.cut(zcyl(TUR_R - 3.0, Z_PL1, Z_CUP0, *AX))                                           # cable room
    s = s.cut(zcyl(G.CUP_D / 2, Z_CUP1 - G.CUP_DEPTH, Z_CUP1 + 1, *AX)).cut(zcyl(G.WIRE_D / 2, Z_CUP0 - 1, Z_CUP1 + 1, *AX))
    s = s.cut(box(AX[0] - 40, AX[0], AX[1] - G.WIRE_SLOT / 2, AX[1] + G.WIRE_SLOT / 2, Z_PL1, Z_CUP1 + 1).intersect(zcyl(TUR_R + 1, 0, 200, *AX)))   # the cable slips in from behind
    s = s.cut(box(AX[0] - 40, AX[0] - 8, AX[1] - 5.0, AX[1] + 5.0, Z_PL1, Z_CUP0).intersect(zcyl(TUR_R + 1, 0, 200, *AX)))                       # and leaves to the rear
    for x, y in SCREWS: s = s.cut(zcyl(1.2, Z_COVER - 1, Z_PL1 + 1, x, y)).cut(zcyl(2.1, Z_COVER + 1.2, Z_PL1 + 1, x, y))      # head sunk: 1.2 mm of plastic under it
    for x, y in BR_SCREWS: s = s.cut(zcyl(K.M2_PILOT / 2, Z_BR0 - 9, Z_BR0 + 1, x, y))
    return s
BR_SCREWS = [(-12.5, 36.2), (-5.5, 36.2)]
def bridge():
    """top plate: the round horn of the side shaft sits in its pocket (4x M2 from above); two M2 hold it on the post"""
    s = P.yz_slab(cq.Workplane("XY").circle(G.PLATE_R), G.D_POCKET, G.D_PLATE)
    s = s.cut(G.xcyl(K.POCKET_D / 2, G.D_POCKET - 1, G.D_POCKET + K.POCKET_DEPTH, 0, 0))
    s = s.cut(K.scaled_z(K.horn_seat_2d(), G.D_PLATE - G.D_POCKET + 2).rotate((0, 0, 0), (1, 1, 1), 120).translate((G.D_POCKET - 1, 0, 0)))
    s = to_world(s)
    strap = P.hull2((AX[0], AX[1]), 7.0, (-9.0, 33.0), 7.0 - 1e-3).extrude(Z_BR1 - Z_BR0).translate((0, 0, Z_BR0)).cut(zcyl(G.PLATE_R - 0.5, 0, 200, *AX))
    cap = _post(Z_BR0, Z_BR1)
    s = s.union(strap).union(cap)
    for x, y in BR_SCREWS: s = s.cut(zcyl(K.M2_CLEAR / 2, Z_BR0 - 1, Z_BR1 + 1, x, y))
    return s
CRANK_FLOOR = 1.9          # plastic under the heads of the crank's horn screws, so that M2 x 4 reaches 2.1 mm into the horn
HOOK_RO, HOOK_RI, HOOK_W = 11.0, 6.5, 8.0
SIZES = {"short": dict(L1=50.0, L2=58.0, er=15.0), "long": dict(L1=75.0, L2=118.0, er=9.0)}     # upper arm, elbow to the end of the forearm, width of that end
SIZE = "long"                     # long = reaches the floor beside the dog
def hook_c(size=None): return SIZES[size or SIZE]["L2"] + 6.0          # elbow to the middle of the hook: 64 / 124
def crank():
    old = G.Y_PADF; G.Y_PADF = G.Y_HD + CRANK_FLOOR
    try: return G.crank()
    finally: G.Y_PADF = old
def forearm(end="hook", size=None):
    """printed forearm, one piece, with the hook under it ("fist" = without the hook). Elbow at the origin."""
    z = SIZES[size or SIZE]; L2, er = z["L2"], z["er"]
    s = G.lower(L2, er).union(G.lower(L2, er, pad=True))
    if end == "hook":
        y0, y1 = G.Y_BL0, G.Y_BL0 + HOOK_W; zc = -hook_c(size)
        ring = P.ycyl(HOOK_RO, y0, y1, 0, zc).union(P.xz_slab(P.hull2((0, zc + 8.0), 7.0, (0, -(L2 - 6.0)), min(9.0, er)), y0, y1)).cut(P.ycyl(HOOK_RI, y0 - 1, y1 + 1, 0, zc))
        ring = ring.cut(P.xz_slab(cq.Workplane("XY").polyline([(0, zc), (18, zc + 14.0), (18, zc - 1.0)]).close(), y0 - 1, y1 + 1))        # opening, toward the front
        s = s.union(ring)
    return s
def arm_parts(th1, th2, end="hook", size=None):
    """the moving parts in the limb frame, as (name, solid, colour). th1 / th2 as in the header (90 = up, 180 = forward)"""
    L1 = SIZES[size or SIZE]["L1"]; O = (0, 0, 0); Y = (0, 1, 0)
    Kp = (L1 * G.d(th1)[0], 0, L1 * G.d(th1)[1]); Cp = (G.RC * G.d(th2 + G.DELTA)[0], 0, G.RC * G.d(th2 + G.DELTA)[1])
    up = lambda s: s.rotate(O, Y, -th1); lo = lambda s: s.rotate(O, Y, -th2).translate(Kp)
    return [("upper_inner", up(G.upper_inner(L1)), G.BLACK), ("upper_cap", up(G.upper_cap(L1)), G.BLACK), ("badge", up(G.badge()), G.YELLOW),
            ("crank", crank().rotate(O, Y, -th2), G.DARK), ("rod", G.rod(L1).rotate(O, Y, -th1).translate(Cp), G.DARK),
            ("forearm", lo(forearm(end, size)), G.YELLOW)]
def assembly(yaw=0.0, th1=120.0, th2=200.0, end="hook"):
    parts = [("arm_base", base(), G.BLACK), ("arm_bridge", bridge(), G.YELLOW), ("module", to_world(G.module_for("FL"), yaw), G.MOTOR),
             ("yaw_horn", to_world(K.horn_model().rotate((0, 0, 0), (0, 1, 0), -90).translate((G.D_HORN, 0, 0)), yaw * 0), G.STEEL)]
    parts.append(("crank_horn", to_world(G.horn_for("FL", 3), yaw), G.STEEL))
    for n, s, c in arm_parts(th1, th2, end): parts.append(("arm_" + n, to_world(s, yaw), c))
    return parts
def tip(yaw, th1, th2, size=None):
    """centre of the hook in the body frame"""
    L1 = SIZES[size or SIZE]["L1"]; Lf = hook_c(size); a, b, y = math.radians(th1), math.radians(th2), math.radians(yaw)
    r = -(L1 * math.cos(a) + Lf * math.cos(b)); z = L1 * math.sin(a) + Lf * math.sin(b); off = -(G.Y_BL0 + 4.0)
    return (AX[0] + r * math.cos(y) - off * math.sin(y), AX[1] + r * math.sin(y) + off * math.cos(y), Z0 + z)
