"""arm6.py - PUPPER ARM 6: a six-joint arm for the Mini Pupper 4 from TWO MD-300-150 modules. All printed (PLA), M2 screws + M1.6 on the rings.

  base module, standing on the yellow top cover (side shaft DOWN, bolted to the base through its round horn):
      J1 side shaft  = turn left / right          J2 ring = shoulder          J3 inner shaft = elbow (round horn + crank + push rod, 1:1)
  wrist module, held at both ends by the forearm yoke (bearing end in a cup, side-shaft horn bolted to the wrist cap):
      J4 side shaft  = wrist roll                 J5 ring = finger A          J6 inner shaft = finger B (round horn)
      both fingers the same way = wrist pitch, fingers apart = grip.

Frames, mm.  body  : Mini Pupper body frame, x forward, y left, z up, top of the yellow cover = z 13.9
             limb  : as in gorilla.py: x = side shaft (horn side), y = ring axis, links hang along -z at angle 0
             F     : forearm, elbow at the origin, forearm along -z, y as the limb
             M     : wrist module: +Y ring, -Z side shaft (horn), +Z bearing end; fingers hang along -Z at angle 0
User angles (deg): yaw + = left | sh = upper arm above the horizontal (0 forward, 90 up) | flex = elbow bend, 15 .. 105 (0 would be straight)
                   roll 0 = finger hubs on the side away from the guard bar; roll +90 = finger pivot horizontal (the normal pose), hubs on the outer side
                   pitch = both fingers; at roll +90, + = toward the underside of the forearm | grip = angle between the fingers
"""
import math, numpy as np, cadquery as cq
import gorilla as G, print_kit4 as K, panther_v3 as P, arm as A0
box, zcyl, xcyl = G.box, G.zcyl, G.xcyl
O, X, Y, Z = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
GREEN = cq.Color(0.10, 0.45, 0.25)

# ------------------------------------------------------------------ levels and sizes
Z_COVER, SCREWS = 13.9, A0.SCREWS
AX = (8.0, 0.9)                                   # turn axis on the UNO Q cover: 8 mm forward of the middle of its four screws, so the post behind it stays inside the cover's outline
PLATE_T, SEAT_FLOOR = 3.0, 2.0                    # base plate; seat plate under the horn (8x M2 x 4 from its outer face, as the bracket of v3.STEP)
Z_PL0 = Z_COVER; Z_PL1 = Z_PL0 + PLATE_T
TOP_ADD = 1.5                                     # extra solid layer on top of the whole cover (top 1.0 -> 2.5 mm)
Z_TOP = Z_COVER + TOP_ADD                          # 15.4  new top face of the cover
Z_SEAT = Z_TOP                                    # the base horn disc lies on the top face of the cover itself
PAD_T = 1.5                                       # extra thickness inside the cover under the horn (cover top 1.0 + 1.5 = 2.5 mm floor)
Z_RIM = Z_SEAT + K.POCKET_DEPTH                   # 19.9  top of the seat plate
Z0 = Z_SEAT + G.D_HORN                            # 45.8  shoulder axis
SEAT_R, RING_R = 12.5, 14.5                       # seat plate disc; locating ring on the base around it
SEAT_EARS = [(19.0, 19.0), (19.0, -19.0), (-24.0, 15.0), (-24.0, -15.0)]     # ear screws, from the turn axis: all four on solid plate between the cover's windows
BR_T = 4.4
Z_BR0 = Z0 + G.D_CUP0; Z_BR1 = Z_BR0 + BR_T       # 67.5 .. 71.9  bridge (holds the bearing end, cable comes out through it)
POST_AZ, POST_R0, POST_D, POST_W = 180.0, 34.2, 5.3, 16.0
FOOT_W, Z_WIDE, R_GUS, Z_GUS = 9.0, 19.2, 30.5, Z0 - 18.8   # the post is narrow between its two foot screws, wide above them; deeper at the root, below the arm's sweep       # post: direction seen from the turn axis (deg from forward, + left), inner radius, depth, width
G.RH = 15.8; G.BOSSES = [(-10.6, 7.8), (-10.6, -7.8)]      # v10: upper arm 31.6 mm wide (was 35.6); cap screws moved in to suit
L1, L2 = 66.0, 52.0                               # upper arm; elbow -> finger pivot
HOLE8_R, HOLE8_D = 6.0, 2.2                       # the horn pattern of the user's v3.STEP: 8 holes on a 12 mm circle
CAP_FLOOR = 3.4
HOOP_RI, HOOP_RO = 30.6, 35.4                     # wrist hoop, radii about the finger pivot: the turning module stays inside a 29.4 mm ball, the finger pads start at 40
LAP_A0, LAP_A1, LAP_T, SEAT_A = 50.0, 75.0, 4.5, 18.0   # lap joint hoop / wrist cap (angles along the hoop from the front, deg), thickness of the cap's tongue
LAP_SCREWS = (57.0, 68.0)
Z_CUPF = -(L2 - G.D_CUP0)                         # -29   cup face of the yoke (F)
Z_BACK = -20.6                                    # proximal face of the back plate: 1.8 mm outside the upper arm's 18.8 mm sweep
Z_CAPI = -(L2 + G.D_POCKET); Z_CAPO = -(L2 + G.D_HORN + CAP_FLOOR)   # -75.9 inner face of the wrist cap (pocket rim), -80.3 outer face
YB0, YB1, YCOL = 15.6, G.Y_BL1, 25.4              # forearm blade and its collar: 0.2 mm side play each way in the upper arm
YK0, YK1 = YB0, YB0 + 15.4                        # thick part of the yoke: its lower face is the blade's lower face, so the part prints flat
YR = (YK0 + YK1) / 2                              # 23.3  wrist roll axis
BORE_R, PEG_HOLE_R = 3.125, 1.9
BRG_ID, BRG_OD, BRG_W = 6.0, 10.0, 3.0            # elbow bearings: the bearing of the MD-300-150's bearing end (6 x 10; its seat on the module is a 6 mm boss, its cup is 10.1). Two, side by side.
BRG_POCKET, BRG_LIP = 10.05, 0.5                  # pocket in the forearm hub (firm push fit); lip under the outer ring
INS_D, INS_L = 3.1, 3.4                           # hole for an M2 heat insert 3.2 mm across, up to 3 mm long
Y_BRG0 = YB0 + BRG_LIP                            # 16.1: underside of the lower bearing
EPOST_D, EPOST_TOP_D, EPOST_SH_R = 5.95, 5.8, 3.6    # elbow post: bearing seat, thinner top (holds the insert; the bearings still slide over it if it swells a little), shoulder under the inner ring
Y_POST_TOP0 = Y_BRG0 + 2 * BRG_W + 0.2            # 22.3: the seat ends just above the bearings
RCC = 8.0                                         # lever of the Mini Pupper servo horn (the crank of v3.STEP), measured in v3.STEP; the forearm's lever is the same
PIN = (RCC * G.d(G.DELTA)[0], RCC * G.d(G.DELTA)[1])              # push-rod pin on the forearm (4.0, -6.93): M2 x 8 into the blade
HORN_HUB = (G.Y_RING + 0.4, G.Y_RING + 4.0); HORN_ARM = (G.Y_RING + 4.0, G.Y_RING + 6.2)      # the horn on the inner shaft: hub 7.5 across, arm 2.2 thick
ROD_LO = (HORN_ARM[1] + 0.2, HORN_ARM[1] + 3.4)   # 18.85 .. 22.05  rod on the horn's arm
ROD_HI = (YB1 + 0.3, 25.3)                        # 22.5 .. 25.3    rod over the forearm blade
ROD_STEP = (20.0, 15.0)                           # the rod steps up between 20 and 15 mm before the forearm pin (clear of the forearm hub at every elbow angle)
PAD_A = (156.0, 344.0)                            # thrust pad sector (angles as G.d); the rod sweeps 0 .. 140
PIN_FLOOR = ROD_HI[1] + 0.15 - 8.0                # 17.45: an M2 x 8 pin screw stops here with its head 0.15 mm above the rod
FING_R0, FING_R1, TOE = 37.4, 66.0, 8.0          # pad: from / to (radius from the finger pivot), toe-in
YF0, YF1, YPAD0, YPAD1 = 13.0, 21.0, -8.0, 21.0   # finger arm layer; pad wall (16 mm of it centred on the roll axis, the rest is the web up to the arm)
YHB1 = 21.0                                       # top of finger B's hub
ESP_HOLES = [(13.0, -3.0), (-13.0, -3.0), (13.0, -60.4), (-13.0, -60.4)]    # board holes 26 x 57.4 (measured on ESP32.STEP), on the upper-arm cap
ESP_STAND = 3.5
LIM = dict(yaw=(-90.0, 90.0), sh=(-15.0, 110.0), flex=(G.K_MIN, G.K_MAX), roll=(-90.0, 90.0), finger=(-10.0, 140.0), grip=(9.5, 80.0))

def holes8(z0, z1, cx=0.0, cy=0.0, d=HOLE8_D, phase=22.5):
    s = None
    for i in range(8):
        a = math.radians(phase + 45 * i); c = zcyl(d / 2, z0, z1, cx + HOLE8_R * math.cos(a), cy + HOLE8_R * math.sin(a))
        s = c if s is None else s.union(c)
    return s
def poly(pts): return cq.Workplane("XY").polyline(pts).close()
def az(deg, r): return (AX[0] + r * math.cos(math.radians(deg)), AX[1] + r * math.sin(math.radians(deg)))
def spin(s, deg): return s.rotate((AX[0], AX[1], 0), (AX[0], AX[1], 1), deg)

# ------------------------------------------------------------------ base + bridge (body frame)
def _post(z0, z1, extra=0.0):
    return spin(box(AX[0] + POST_R0, AX[0] + POST_R0 + POST_D, AX[1] - POST_W / 2 - extra, AX[1] + POST_W / 2 + extra, z0, z1), POST_AZ)
BR_SCREWS = [(AX[0] - POST_R0 - 2.65, AX[1] - 4.6), (AX[0] - POST_R0 - 2.65, AX[1] + 4.6)]   # bridge screws, side by side on the post
TOE_R, TOE_T, TOE_SCREW_R = 15.0, 3.0, 18.2                                        # toe of the post: lies on the cover under the turning module, one M2 x 4 from inside the cover
TAB_R, TAB_Y, TAB_T = 37.55, 6.6, 2.5                                              # post foot tabs: two M2 x 8 from above into the cover's rear wall
POST_SCREWS = [(AX[0] - TAB_R, AX[1] - TAB_Y), (AX[0] - TAB_R, AX[1] + TAB_Y)]
import os as _os
COVER_STEP = _os.environ.get("UNOQ_COVER_STEP", _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "..", "unoq_body", "unoq_top_cover.STEP"))   # the dog's own UNO Q top cover (63 x 79 x 10.5)
_cover = None
def unoq_cover():
    """the user's UNO Q cover (63 x 79 x 10.5), body frame: END A (one long thin slot) to the front, top face at z 13.9, middle of its four screws at (0, 0.9)"""
    global _cover
    if _cover is None:
        c = cq.importers.importStep(COVER_STEP).rotate(O, Z, 180).translate((-15.0, 0.8, Z_COVER - 1002.5)); _cover = cq.Workplane("XY").add(c.val())
    return _cover
def top_layer():
    """the cover's own top face (with its header windows, slots and corner screw recesses) extruded up by TOP_ADD"""
    out = None
    for f in unoq_cover().faces(">Z").vals():
        e = cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, TOP_ADD + 0.02)).translate(cq.Vector(0, 0, -0.02))); out = e if out is None else out.union(e)
    return out
def cover_base(one_piece=True):
    """UNO Q cover and arm base in one print, top 2.5 mm thick. The base horn lies on its top face: 8x M2 x 4 from inside the cover, heads sunk flush.
    one_piece: the post is part of it (prints standing on the rear end)."""
    tx = AX[0] - TOE_SCREW_R
    s = unoq_cover().union(top_layer()).union(box(-31.5, -29.4, -7.6, 9.4, Z_COVER - 1.2, Z_TOP))      # the low tab at the rear end is brought up to the top face: the post stands on it
    s = s.cut(holes8(Z_COVER - 4, Z_TOP + 1, *AX)).cut(zcyl(2.3, Z_COVER - 4, Z_TOP + 1, *AX))
    s = s.cut(holes8(Z_COVER - 4, Z_COVER - 1.0 + 1.3, *AX, d=4.3))                                    # heads of the eight screws, 1.3 mm deep, flush with the inside face
    return s.union(post()) if one_piece else s
def base_screws():
    """the eight M2 x 4 under the horn (heads inside the cover), for the pictures"""
    return holes8(Z_COVER - 1.0, Z_COVER + 0.3, *AX, d=3.8).union(holes8(Z_COVER + 0.3, Z_TOP + 2.0, *AX, d=1.96))
def post(one_piece=True):
    """post behind the base module, on the dog's centre line, inside the outline of the cover. It is part of the cover print (one piece):
    16 mm wide, 5.3 mm deep, a wide foot on the cover's rear wall and a toe that reaches forward under the turning module."""
    xr_ = AX[0] - POST_R0 - POST_D; xf = AX[0] - POST_R0; y0, y1 = AX[1] - FOOT_W / 2, AX[1] + FOOT_W / 2; w0, w1 = AX[1] - POST_W / 2, AX[1] + POST_W / 2; zt = Z_TOP - 0.3
    s = box(xr_, xf, w0, w1, zt, Z_BR0)
    s = s.union(box(xr_, xf, AX[1] - 8.4, AX[1] + 8.4, zt, Z_TOP + TAB_T))                                    # foot
    s = s.union(box(xf - 0.1, AX[0] - TOE_R, y0, y1, zt, Z_TOP + TOE_T))                                      # toe
    s = s.union(P.xz_slab(poly([(xf - 0.1, Z_TOP + TOE_T - 0.1), (xf - 0.1, Z_GUS + 3.7), (AX[0] - R_GUS, Z_GUS), (AX[0] - R_GUS, Z_TOP + TOE_T - 0.1)]), w0, w1))   # deeper root, under the arm's sweep
    for x, y in BR_SCREWS: s = s.cut(zcyl(K.M2_PILOT / 2, Z_BR0 - 10, Z_BR0 + 1, x, y))
    return s
def post_screws():
    s = None
    for x, y in POST_SCREWS:
        c = zcyl(1.9, Z_TOP + TAB_T, Z_TOP + TAB_T + 1.6, x, y); s = c if s is None else s.union(c)
    return s
def bridge():
    """top strap: the module's bearing end turns in its cup; the cable comes up through the middle and slips out through the slot"""
    cup = zcyl(9.5, Z_BR0, Z_BR1, *AX)
    strap = cq.Workplane("XY").polyline([(AX[0], AX[1] - 5.5), (AX[0] - POST_R0 + 6, AX[1] - 5.5), (AX[0] - POST_R0, AX[1] - POST_W / 2), (AX[0] - POST_R0 - POST_D, AX[1] - POST_W / 2), (AX[0] - POST_R0 - POST_D, AX[1] + POST_W / 2), (AX[0] - POST_R0, AX[1] + POST_W / 2), (AX[0] - POST_R0 + 6, AX[1] + 5.5), (AX[0], AX[1] + 5.5)]).close().extrude(BR_T).translate((0, 0, Z_BR0))
    s = cup.union(strap)
    s = s.cut(zcyl(G.CUP_D / 2, Z_BR0 - 1, Z_BR0 + G.CUP_DEPTH, *AX)).cut(zcyl(G.WIRE_D / 2, Z_BR0 - 1, Z_BR1 + 1, *AX))
    s = s.cut(spin(box(AX[0] - 12, AX[0], AX[1] - G.WIRE_SLOT / 2, AX[1] + G.WIRE_SLOT / 2, Z_BR0 - 1, Z_BR1 + 1), POST_AZ))      # slot, on the side away from the post
    for x, y in BR_SCREWS: s = s.cut(zcyl(K.M2_CLEAR / 2, Z_BR0 - 1, Z_BR1 + 1, x, y))
    return s

# ------------------------------------------------------------------ upper arm (limb frame): the PUPPER_ARM_LONG parts, cap with four posts for the ESP32 board
def _arc(c, r0, r1, a0, a1, y0, y1):
    """ring sector about c in the limb's x-z plane, angles as G.d (0 = along the limb, + toward the push-rod side). Round ends; r0 = 0 gives a plain pie slice."""
    n = max(2, int(abs(a1 - a0) / 5)); pts = []
    for i in range(n + 1): g = G.d(a0 + (a1 - a0) * i / n); pts.append((c[0] + r1 * g[0], c[1] + r1 * g[1]))
    if r0 < 1e-6: return P.xz_slab(poly(pts + [tuple(c)]), y0, y1)
    for i in range(n, -1, -1): g = G.d(a0 + (a1 - a0) * i / n); pts.append((c[0] + r0 * g[0], c[1] + r0 * g[1]))
    s = P.xz_slab(poly(pts), y0, y1); rm = (r0 + r1) / 2
    for a in (a0, a1): g = G.d(a); s = s.union(P.ycyl((r1 - r0) / 2, y0, y1, c[0] + rm * g[0], c[1] + rm * g[1]))
    return s
def upper_inner():
    """the upper-arm half on the ring, with a wider recess: the head of the horn's pin screw turns in it.
    Elbow post for two 6 x 10 x 3 bearings: shoulder under the inner ring, 5.95 seat, thinner top with an M2 heat insert for the cap screw."""
    s = G.upper_inner(L1).cut(P.ycyl(10.6, G.Y0 + K.RING_FLOOR, G.Y_PL + 0.01)).cut(P.ycyl(4.1, G.Y0 - 1, G.Y_PL + 1))      # 8.2 hole: the horn's hub (7.5) turns in it
    s = s.cut(P.ycyl(3.3, G.Y_PL, G.Y_CAP0 + 1, 0, -L1))                                                                    # the old plain post goes
    post = P.ycyl(EPOST_SH_R, G.Y_PL - 0.1, Y_BRG0, 0, -L1).union(P.ycyl(EPOST_D / 2, G.Y_PL - 0.1, Y_POST_TOP0, 0, -L1)).union(P.ycyl(EPOST_TOP_D / 2, Y_POST_TOP0 - 0.1, G.Y_CAP0, 0, -L1))
    post = post.union(P.ycyl(1.6, G.Y0, G.Y_PL, 0, -L1))                                                                    # plug the old pilot hole in the plate
    s = s.union(post)
    return s.cut(P.ycyl(INS_D / 2, G.Y_CAP0 - INS_L, G.Y_CAP0 + 1, 0, -L1)).cut(P.ycyl(1.1, G.Y_CAP0 - 6.6, G.Y_CAP0 + 1, 0, -L1))   # insert at the top, room below it for an M2 x 6 or x 8
def cap_esp():
    s = G.upper_cap(L1)
    for x, z in ESP_HOLES: s = s.union(P.ycyl(2.7, G.Y_CAP1 - 0.1, G.Y_CAP1 + ESP_STAND, x, z))
    for x, z in ESP_HOLES: s = s.cut(P.ycyl(K.M2_PILOT / 2, G.Y_CAP0 + 0.4, G.Y_CAP1 + ESP_STAND + 1, x, z))
    return s.cut(_arc((0, -L1), RCC - 2.2, RCC + 2.2, G.K_MIN + G.DELTA - 5.0, G.K_MAX + G.DELTA + 5.0, G.Y_CAP0 - 1, G.Y_CAP1 + 1))   # slot: the head of the forearm's pin screw runs in it
def horn_v3():
    """the Mini Pupper servo horn of v3.STEP on the inner shaft (hub + 8 mm arm), arm along the forearm lever at angle 0"""
    s = P.ycyl(3.75, *HORN_HUB).union(P.xz_slab(P.hull2((0, 0), 4.0, PIN, 3.0), *HORN_ARM))
    return s.cut(P.ycyl(1.05, HORN_ARM[1] - 2.7, HORN_ARM[1] + 1)).cut(P.ycyl(1.04, HORN_ARM[0] - 1, HORN_ARM[1] + 1, *PIN))
def horn_screws():
    """horn centre screw; pin screw M2 x 8 from underneath (head in the horn's counterbore) with the locknut on top of the rod"""
    s = P.ycyl(1.9, HORN_ARM[1], HORN_ARM[1] + 1.6)
    s = s.union(P.ycyl(1.9, HORN_ARM[0] - 0.9, HORN_ARM[0] + 0.7, *PIN)).union(P.ycyl(0.98, HORN_ARM[0] + 0.6, HORN_ARM[0] + 0.7 + 8.0, *PIN))
    return s.union(P.ycyl(2.3, ROD_LO[1], ROD_LO[1] + 2.9, *PIN))
def forearm_pin():
    """M2 x 8 through the rod into the forearm blade (frame F); its head runs in the cap's slot"""
    return P.ycyl(1.9, ROD_HI[1] + 0.15, ROD_HI[1] + 1.75, *PIN).union(P.ycyl(0.98, PIN_FLOOR, ROD_HI[1] + 0.25, *PIN))
def rod():
    """push rod with two 2.2 mm holes: turns on M2 screws at both ends. Hangs from the horn pin (0,0) to the forearm pin (0,-L1).
    Steps up from the horn's arm to the top of the forearm blade. Prints lying on its flat side."""
    t0, t1 = L1 - ROD_STEP[0], L1 - ROD_STEP[1]
    side = poly([(ROD_LO[0], 0), (ROD_LO[0], -t0), (ROD_HI[0], -t1), (ROD_HI[0], -L1), (ROD_HI[1], -L1), (ROD_HI[1], -t1 + 1.5), (24.2, -t0 + 3.0), (24.2, -7.0), (ROD_LO[1], -4.0), (ROD_LO[1], 0)])
    s = P.yz_slab(side, -2.0, 3.0)
    for y0, y1, z in ((ROD_LO[0], ROD_LO[1], 0.0), (ROD_HI[0], ROD_HI[1], -L1)):
        s = s.union(P.ycyl(3.0, y0, y1, 0, z)).union(box(0, 3.0, y0, y1, z - 3.0, z + 3.0))            # eye, flat on the printing side
    for z in (0.0, -L1): s = s.cut(P.ycyl(1.1, 10, 30, 0, z))
    return s
def esp_board():
    """stand-in for the ESP32 board of ESP32.STEP: 30 x 68.7 PCB, USB end toward the elbow"""
    y0 = G.Y_CAP1 + ESP_STAND; z_ant, z_usb = ESP_HOLES[0][1] + 2.0, ESP_HOLES[2][1] - 9.3
    s = box(-15, 15, y0, y0 + 1.0, z_usb, z_ant)
    s = s.union(box(-9, 9, y0 + 1.0, y0 + 4.1, z_ant - 19.4, z_ant + 6.1))            # ESP32 module, antenna past the end of the board
    s = s.union(box(-4.5, 4.5, y0 + 1.0, y0 + 4.6, z_usb - 1.8, z_usb + 5.5))         # USB
    for x, z in ((-8.4, -42.0), (-1.4, -42.0), (-4.6, -64.0), (2.4, -64.0)): s = s.union(box(x - 2.15, x + 2.15, y0 + 1.0, y0 + 5.1, z - 5.4, z + 5.4))   # cable sockets
    return s

def _seat8_y(y_disc, y_top, rec_r=8.4):
    """cut for a horn seat along Y, as the bracket of v3.STEP: 8 holes on a 12 mm circle from the outer face, heads in a recess, hole for the horn's own centre screw"""
    c = P.ycyl(2.3, y_disc - 1, y_top + 1).union(P.ycyl(rec_r, y_disc + A0.CRANK_FLOOR, y_top + 1))
    for i in range(8):
        a = math.radians(22.5 + 45 * i); c = c.union(P.ycyl(HOLE8_D / 2, y_disc - 1, y_top + 1, HOLE8_R * math.cos(a), HOLE8_R * math.sin(a)))
    return c
def crank():
    """elbow crank on the inner shaft's round horn. Same outline as crank_m2x4, with the 8-hole seat."""
    c = G.d(G.DELTA); C = (G.RC * c[0], G.RC * c[1])
    s = P.ycyl(G.PAD_R, G.Y_PAD0, G.Y_PAD1).union(P.xz_slab(P.hull2((0, 0), 7.0, C, G.PEG_HOLE / 2 + 1.7), G.Y_PAD0, G.Y_PAD1))
    s = s.cut(P.ycyl(K.POCKET_D / 2, G.Y_PAD0 - 1, G.Y_HD)).cut(_seat8_y(G.Y_HD, G.Y_PAD1))
    return s.cut(P.ycyl(G.PEG_HOLE / 2, G.Y_PAD1 - G.PEG_L - 0.3, G.Y_PAD1 + 1, *C))
# ------------------------------------------------------------------ forearm yoke + wrist cap (frame F)
def _wedge(a0, a1, y0, y1, r=70.0):
    """pie slice about the finger pivot, angles along the hoop measured from the front (the fingers' side) toward the hoop side"""
    n = max(2, int(abs(a1 - a0) / 6) + 1); pts = [(0.0, -L2)]
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n); pts.append((-r * math.sin(a), -L2 - r * math.cos(a)))
    return P.xz_slab(poly(pts), y0, y1)
def _ring(y0, y1): return P.xz_slab(cq.Workplane("XY").center(0, -L2).circle(HOOP_RO).circle(HOOP_RI), y0, y1)
def _hoop_pt(a, r=(HOOP_RI + HOOP_RO) / 2): return (-r * math.sin(math.radians(a)), -L2 - r * math.cos(math.radians(a)))
def forearm():
    """blade on the elbow post + back piece with the bearing cup + round hoop over the wrist module. Flat part: prints lying on its side."""
    blade = P.xz_slab(cq.Workplane("XY").circle(G.BLADE_R), YB0, YB1).union(P.xz_slab(P.hull2((0, 0), 5.0, PIN, 3.6), YB0, YB1))
    blade = blade.union(P.xz_slab(poly([(-9, 0), (9, 0), (9, Z_BACK - 3.4), (-9, Z_BACK - 3.4)]), YB0, YB1))
    blade = blade.union(_arc((0, 0), 5.8, 8.6, PAD_A[0], PAD_A[1], YB1 - 0.1, YCOL))                                 # thrust pad up to the cap, on the side where the rod never passes
    disc = P.xz_slab(cq.Workplane("XY").center(0, -L2).circle(HOOP_RO), YK0, YK1)
    back = disc.intersect(box(-60, 10.0, YK0 - 1, YK1 + 1, Z_CUPF, 0))                                   # back piece: the slice of the disc behind the module, with the cup in it
    hoop = _ring(YK0, YK1).intersect(_wedge(LAP_A1, 150.0, YK0 - 1, YK1 + 1))
    lap = _ring(YK0, YK1 - LAP_T).intersect(_wedge(LAP_A0 + 0.25, LAP_A1 + 1.0, YK0 - 1, YK1 + 1))      # lower half of the lap joint
    sweep = None                                                                                         # everything but the blade stays out of the upper arm, at every elbow angle
    for th in range(15, 106, 10):
        t_ = P.xz_slab(P.hull2((0, 0), G.RH + 1.2, (0, L1), G.RH + 1.2), YK0 - 2, YK1 + 2).rotate(O, Y, th); sweep = t_ if sweep is None else sweep.union(t_)
    s = blade.union(back.cut(sweep)).union(hoop.cut(sweep)).union(lap.cut(sweep))
    # (v11: no lightening holes any more. In the 4.8 mm ring they left 0.3 mm walls and the ring printed in pieces.)
    s = s.cut(P.ycyl(BRG_POCKET / 2, YB0 + BRG_LIP, YCOL + 1)).cut(P.ycyl(4.3, YB0 - 1, YB0 + BRG_LIP + 0.1))                 # two bearings drop in from the top onto the lip
    s = s.cut(P.ycyl(INS_D / 2, YB1 - INS_L, YB1 + 1, *PIN)).cut(P.ycyl(1.1, PIN_FLOOR, YB1 + 1, *PIN))                     # M2 heat insert for the rod's pin screw, set from the top
    s = s.cut(zcyl(G.CUP_D / 2, Z_CUPF - 1, Z_CUPF + G.CUP_DEPTH, 0, YR)).cut(zcyl(G.WIRE_D / 2, Z_CUPF - 1, Z_BACK - 4.0, 0, YR))
    s = s.cut(box(-G.WIRE_SLOT / 2, G.WIRE_SLOT / 2, YR, YK1 + 1, Z_CUPF - 1, Z_BACK - 4.0))             # the cable slips in from the outer face and leaves toward the ESP32 board
    for a in LAP_SCREWS: s = s.cut(P.ycyl(K.M2_PILOT / 2, YK0 + 1.0, YK1 + 1, *_hoop_pt(a)))
    s = s.cut(cq.Workplane("XY").polyline([(10.2, YK1 - 4.5), (10.2, YK1 + 0.2), (5.5, YK1 + 0.2)]).close().extrude(Z_BACK - Z_CUPF + 2).translate((0, 0, Z_CUPF - 1)))   # bevel on the block between elbow and ring
    return s
def bearings():
    """the two elbow bearings in the forearm hub (frame F)"""
    y0 = YB0 + BRG_LIP; s = None
    for i in range(2):
        r = P.ycyl(BRG_OD / 2, y0 + i * BRG_W, y0 + (i + 1) * BRG_W - 0.05).cut(P.ycyl(BRG_ID / 2, y0 - 1, y0 + 10)); s = r if s is None else s.union(r)
    return s
def bearing_ring(h):
    """loose ring for the bearing pocket, under the outer ring only. 1 mm: for bearings 2.5 mm wide (goes in first). 3 mm: in place of the second bearing."""
    return P.ycyl(4.95, 0, h).cut(P.ycyl(4.25, -1, h + 1))
def wrist_cap():
    """front end of the hoop with the seat for the wrist module's side-shaft horn (8 holes on a 12 mm circle, screws from the front).
    Laps over the hoop: two M2 x 8 from the outer side face."""
    s = zcyl(12.0, Z_CAPO, Z_CAPI, 0, YR).intersect(box(-20, 20, YR - 20, YK1, Z_CAPO - 1, Z_CAPI + 1))    # flat on the outer side: the cap prints lying on that face
    s = s.union(_ring(YK0, YK1).intersect(_wedge(SEAT_A, LAP_A0, YK0 - 1, YK1 + 1)))
    s = s.union(_ring(YK1 - LAP_T, YK1).intersect(_wedge(LAP_A0 - 1.0, LAP_A1 - 0.25, YK0 - 1, YK1 + 1)))   # tongue: upper half of the lap joint
    s = s.cut(zcyl(9.8, -L2 - 60, Z_CAPO, 0, YR))                                                        # keeps the eight screw heads reachable from the front
    s = s.cut(zcyl(K.POCKET_D / 2, -(L2 + G.D_HORN), Z_CAPI + 0.1, 0, YR))
    s = s.cut(holes8(Z_CAPO - 1, Z_CAPI + 1, 0, YR)).cut(zcyl(2.3, Z_CAPO - 1, Z_CAPI + 1, 0, YR))
    for a in LAP_SCREWS: s = s.cut(P.ycyl(K.M2_CLEAR / 2, YK1 - LAP_T - 1, YK1 + 1, *_hoop_pt(a))).cut(P.ycyl(2.1, YK1 - 1.2, YK1 + 1, *_hoop_pt(a)))
    return s

# ------------------------------------------------------------------ fingers (frame M, hanging along -Z, pad face toward -X for finger A)
BROW, TOOTH = 13.5, 2.5                                                     # dragon head: brow height above the mouth line, tooth height
def _mouth(peaks, r_end, t):
    """saw-tooth mouth line from the back (FING_R0) to r_end: tooth tips on the old pad face, valleys TOOTH deeper. Points (x, z)."""
    xm = lambda r: 0.5 - (r - FING_R0) * t; pts = [(xm(FING_R0) + TOOTH, -FING_R0)]
    for p_ in peaks: pts += [(xm(p_ - 2.4) + TOOTH, -(p_ - 2.4)), (xm(p_), -p_), (xm(p_ + 2.4) + TOOTH, -(p_ + 2.4))]
    return pts + [(xm(r_end) + TOOTH, -r_end)], xm
def _finger_body(upper=True):
    """arm + jaw. upper: the dragon's upper jaw (teeth, hooked nose, nostril, brow, eye, two horns swept back over the ring); else the lower jaw.
    Built as finger A (the body sits on the +X side of the mouth face); the upper jaw is its mirror."""
    t = math.tan(math.radians(TOE))
    arm = P.xz_slab(P.hull2((7.2, -6.0), 6.0, (6.4, -31.0), 5.2), YF0, YF1)
    arm = arm.union(P.xz_slab(poly([(1.2 + TOOTH, -24.0), (6.0, -24.0), (6.0, -FING_R0 - 3.0), (1.2 + TOOTH, -FING_R0 - 3.0)]), YF0, YF1))
    arm = arm.cut(P.xz_slab(P.hull2((7.4, -13.5), 2.1, (6.9, -27.0), 1.7), YF0 - 1, YF1 + 1))
    ym = (YPAD0 + YPAD1) / 2; hw = (YPAD1 - YPAD0) / 2
    if upper:
        mouth, xm = _mouth([FING_R0 + 4.0 + 6.0 * i for i in range(4)], FING_R1 - 3.6, t); xt = xm(FING_R1)
        top = [(xt - 0.6, -FING_R1 + 0.2), (xt + 2.6, -FING_R1 - 1.6), (xt + 8.6, -FING_R1 + 0.8), (9.8, -FING_R1 + 5.5), (9.0, -FING_R1 + 13.0), (BROW, -FING_R0 - 9.5), (BROW, -FING_R0)]
        wall = P.xz_slab(poly(mouth + top), YPAD0, YPAD1)
        B, T = (BROW - 1.0, -FING_R0 - 0.5), (BROW + 19.5, -FING_R0 + 12.5); L = math.hypot(T[0] - B[0], T[1] - B[1]); ang = math.degrees(math.atan2(T[1] - B[1], T[0] - B[0]))
        horn = P.xz_slab(poly([(0, 0), (L, 0.5), (0, -9.5)]), YPAD0, YPAD1)                              # local: x along the horn, -z = toward the front of the head
        horn = horn.cut(P.xz_slab(poly([(1.0, 3.0), (L + 6, 3.0), (L + 6, -20), (1.0, -20)]), YPAD0 - 3, YPAD1 + 3).intersect(_horn_gap(L, ym, hw)))
        horn = horn.rotate(O, Y, -ang).translate((B[0], 0, B[1]))
        wall = wall.union(horn)
        for yy in (YPAD0 - 1, YPAD1 - 0.8):                                                               # eyes, 0.8 mm deep on both sides
            wall = wall.cut(P.xz_slab(poly([(6.6, -FING_R0 - 3.0), (10.6, -FING_R0 - 4.5), (9.6, -FING_R0 - 10.0), (6.9, -FING_R0 - 8.5)]), yy, yy + 1.8))
        wall = wall.cut(P.ycyl(0.9, YPAD0 - 1, YPAD1 + 1, 9.9, -FING_R1 + 4.2))                           # nostrils
    else:
        mouth, xm = _mouth([FING_R0 + 7.0 + 6.0 * i for i in range(3)], FING_R1 - 6.6, t); xe = xm(FING_R1 - 4.0)
        wall = P.xz_slab(poly(mouth + [(xe - 0.4, -FING_R1 + 4.0), (xe + 3.4, -FING_R1 + 4.4), (6.4, -FING_R0 - 13.0), (7.6, -FING_R0 - 5.0), (11.0, -FING_R0 - 0.5), (6.0, -FING_R0)]), YPAD0, YPAD1)
    s = arm.union(wall)
    s = s.cut(P.yz_slab(poly([(YPAD1 - 13.0, -FING_R1 - 3), (YPAD1 + 1, -FING_R1 - 3), (YPAD1 + 1, -FING_R1 + 11.0)]), -10, 60))     # taper at 45 deg (prints without support): the nose is 16 mm wide
    return s
def _horn_gap(L, ym, hw):
    """the gap between the two horns, in the horn's local frame: a vee along the horn (local x), 45 deg faces, 8 mm wide at the horn's lower edge"""
    v = cq.Workplane("YZ").polyline([(ym, 4.0), (ym - hw - 3.0, 4.0 - hw - 3.0), (ym - hw - 3.0, -30), (ym + hw + 3.0, -30), (ym + hw + 3.0, 4.0 - hw - 3.0)]).close().extrude(L + 8).translate((1.0, 0, 0))
    return v
def finger_a():
    """on the ring: 8x M1.6 on an 11 mm circle (use 4 or 8)"""
    y0 = G.Y0
    s = P.ycyl(11.4, y0, 15.4).union(_finger_body(False))
    s = s.cut(P.ycyl(11.9, 15.9, 40)).cut(P.ycyl(K.RING_RECESS_R, y0 + K.RING_FLOOR, 40)).cut(P.ycyl(K.RING_CENTRE_D / 2, y0 - 1, 40))
    for i in range(8):
        a = math.radians(45 * i + 45); s = s.cut(P.ycyl(0.95, y0 - 1, 40, 5.5 * math.cos(a), 5.5 * math.sin(a)))
    return s
def finger_b():
    """on the inner shaft's round horn: pocket + 8 holes on a 12 mm circle, screwed from the outer face (M2 x 4)"""
    body = _finger_body(True).mirror("YZ")
    s = P.ycyl(11.4, G.Y_PAD0, YHB1).union(body)
    s = s.cut(P.ycyl(11.9, 0, 15.9)).cut(P.ycyl(K.POCKET_D / 2, G.Y_PAD0 - 5, G.Y_HD))
    s = s.cut(_seat8_y(G.Y_HD, YHB1, 8.6))
    return s

# ------------------------------------------------------------------ placing things
def to_arm(s): return s.rotate(O, (1, 0, -1), 180)                        # limb frame -> arm frame (x forward, y left, z up): horn down, ring on the right
def to_body(s, yaw=0.0): return s.rotate(O, Z, yaw).translate((AX[0], AX[1], Z0))
def limb_to_body(s, yaw=0.0): return to_body(to_arm(s), yaw)
def m_to_f(s, roll=0.0): return s.rotate(O, Z, 270.0 + roll).translate((0, YR, -L2))
def f_to_limb(s, th1, th2):
    return s.rotate(O, Y, -th2).translate((L1 * G.d(th1)[0], 0, L1 * G.d(th1)[1]))
def horn_w1(): return K.horn_model().rotate(O, X, 180).translate((0, 0, -22.6))               # wrist side-shaft horn, frame M
def horn_3(): return K.horn_model().rotate(O, X, -90).translate((0, G.Y_RING + K.JAW_LIFT, 0))  # inner-shaft horn, limb frame or frame M
def angles(sh, flex): return -sh, -sh + flex
def wrist_parts(roll, pitch, grip):
    """turning parts of the wrist in frame F"""
    a, b = pitch + grip / 2, pitch - grip / 2
    return [("wrist_module", m_to_f(G.module_M(), roll), G.MOTOR), ("finger_a", m_to_f(finger_a().rotate(O, Y, -a), roll), G.YELLOW),
            ("finger_b", m_to_f(finger_b().rotate(O, Y, -b), roll), G.YELLOW), ("finger_horn", m_to_f(horn_3().rotate(O, Y, -b), roll), G.STEEL)]
def arm_parts(sh=40.0, flex=70.0, roll=90.0, pitch=20.0, grip=30.0, esp=True):
    """everything that turns with J1, in the limb frame"""
    th1, th2 = angles(sh, flex); up = lambda s: s.rotate(O, Y, -th1); fo = lambda s: f_to_limb(s, th1, th2)
    Cp = (RCC * G.d(th2 + G.DELTA)[0], 0, RCC * G.d(th2 + G.DELTA)[1])
    ps = [("base_module", G.module_for("FL"), G.MOTOR), ("upper_inner", up(upper_inner()), G.BLACK), ("upper_cap", up(cap_esp()), G.BLACK),
          ("elbow_horn", horn_v3().rotate(O, Y, -th2), G.STEEL), ("horn_screws", horn_screws().rotate(O, Y, -th2), G.STEEL), ("rod", rod().rotate(O, Y, -th1).translate(Cp), G.DARK),
          ("forearm", fo(forearm()), G.BLACK), ("elbow_bearings", fo(bearings()), G.STEEL), ("forearm_pin", fo(forearm_pin()), G.STEEL), ("wrist_cap", fo(wrist_cap()), G.YELLOW), ("wrist_horn", fo(m_to_f(horn_w1(), 0)), G.STEEL)]
    if esp: ps.append(("esp32", up(esp_board()), GREEN))
    return ps + [(n, fo(s), c) for n, s, c in wrist_parts(roll, pitch, grip)]
def assembly(yaw=0.0, sh=40.0, flex=70.0, roll=90.0, pitch=20.0, grip=30.0, esp=True):
    ps = [("cover_base", cover_base(), G.YELLOW), ("bridge", bridge(), G.YELLOW), ("base_horn", limb_to_body(G.horn_for("FL", 1)), G.STEEL)]
    return ps + [(n, limb_to_body(s, yaw), c) for n, s, c in arm_parts(sh, flex, roll, pitch, grip, esp)]

# ------------------------------------------------------------------ kinematics (numbers only)
def _ry(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def _rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
L2A = np.array([[0, 0, -1.0], [0, -1.0, 0], [-1.0, 0, 0]])
def fk(yaw, sh, flex, roll=90.0, pitch=0.0, r=50.0):
    """body-frame points: elbow, finger pivot (J5), and the point r mm out along the middle of the two fingers"""
    th1, th2 = angles(sh, flex); T = _rz(yaw) @ L2A; base = np.array([AX[0], AX[1], Z0])
    elbow = np.array([L1 * G.d(th1)[0], YR, L1 * G.d(th1)[1]]); RF = _ry(-th2)
    piv = elbow + RF @ np.array([0, 0, -L2]); RM = RF @ _rz(270.0 + roll)
    tip = piv + RM @ (_ry(-pitch) @ np.array([0, 0, -r]))
    return base + T @ elbow, base + T @ piv, base + T @ tip
