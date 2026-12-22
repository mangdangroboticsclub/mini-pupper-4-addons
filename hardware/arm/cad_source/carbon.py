"""carbon.py (v3) - the gorilla's limbs as flat 2 mm carbon plates, built the Mini Pupper 4 way:
  * the Mini Pupper 4 leg horn is the crank (8 mm lever)
  * the knee runs on the Mini Pupper thrust bearing (washer / ball cage / washer, 6 mm across, 3 mm high) between the plates
  * the end of every lower plate is a copy of the Mini Pupper 4 calf tip (outline and the two 2.2 mm holes), so its shoe fits

Link lengths are the gorilla's (upper 50 / 38; knee to ground 58 / 44 with the shoe on), same 1:1 parallelogram as simulated.
Stack on the module, from the ring face outward (model: ring face = 12.45 mm from the module centre):
     0.0 ..  2.0   UPPER plate on the ring: 4x M1.6, heads in 1 mm deep pockets on its outer face
     2.0 ..  5.0   thrust BEARING, only at the knee            (Mini Pupper: 1.7 .. 4.7)
     4.0 ..  6.2   the horn's arm (hub goes down through the upper plate onto the inner shaft)
     5.0 ..  7.0   LOWER plate                                 (Mini Pupper: 4.7 .. 6.2)
     6.2 ..  7.0   0.8 mm SHIM on the horn pivot, so the rod lies level
     7.0 ..  9.0   ROD, on the shim and on the lower plate
"""
import json, math, os, numpy as np, cadquery as cq
import gorilla as G, panther_v3 as P, print_kit4 as K
T = 2.0
Y_RING = G.Y_RING
BRG_H, BRG_D = 3.0, 6.0
Y_U = (12.5, 14.5); Y_B = (14.5, 17.5); Y_L = (17.5, 19.5); Y_R = (19.5, 21.5)
HORN_ARM = (Y_RING + 4.0, Y_RING + 6.2); HORN_HUB = (Y_RING + 0.4, Y_RING + 4.0); Y_SHIM = (HORN_ARM[1], Y_R[0])
RCC, DELTA = 8.0, 30.0             # 8.0 = measured on the Mini Pupper horn (sim/model/parts/FL_thigh_horn.stl)
HUB_R, KNEE_R, ROD_W, LOBE_R = 9.5, 5.0, 2.5, 4.0
CENTRE_D, M2H, M16H, POCKET_D, POCKET_DEEP = 8.2, 2.1, 1.7, 3.4, 1.0
# Mini Pupper 4 calf tip, measured on sim/model/parts/FL_calf.stl: two 2.2 mm holes 6 mm apart, flat end 4 mm past the outer
# hole, 6.7 mm wide at the end; the model's foot ball (5.5 mm radius) sits 0.25 mm inside the end.
SHOE_R, SHOE_HOLE, SHOE_PITCH, SHOE_C = 5.5, 2.2, 6.0, 3.75
TIP_BACK = 15.0                     # this much of the Mini Pupper outline is copied, measured back from the outer hole
FIST_W = 8.0
END = {"arm": "fist", "leg": "shoe"}
d = G.d
def foot_c(kind): return G.SPEC[kind]["L"][1] - SHOE_R            # knee to the centre of the shoe ball: arm 52.5, leg 38.5
def _tip_pts():
    o = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mp4_calf_outline.json")))
    w = np.array(o["outline"]); H = [np.array(h).mean(0) for h in o["holes"]]
    knee = min(H, key=lambda h: abs(h[0] - 2.04) + abs(h[1] - 1.51)); far = sorted([h for h in H if np.linalg.norm(h - knee) > 20], key=lambda h: np.linalg.norm(h - knee))
    h1, h2 = far; u = (h2 - h1) / np.linalg.norm(h2 - h1); n = np.array([-u[1], u[0]])
    q = np.c_[(w - h2) @ u, (w - h2) @ n]; q = q[q[:, 0] > -TIP_BACK - 0.5]
    keep = [q[0]]
    for p in q[1:]:
        if np.linalg.norm(p - keep[-1]) > 0.05: keep.append(p)
    return np.array(keep)
TIP = _tip_pts()
def holes(s, hs):
    for x, y, dia in hs: s = s.cut(cq.Workplane("XY").center(x, y).circle(dia / 2).extrude(T + 2).translate((0, 0, -1)))
    return s
RING = [(sx * 3.89, sz * 3.89) for sx in (1, -1) for sz in (1, -1)]
def upper_flat(L1, pockets=True):
    """flat frame: x = limb forward, y = limb up (hip at the origin, knee at (0, -L1)); z = 0 is the OUTER face"""
    s = holes(P.hull2((0, 0), HUB_R, (0, -L1), KNEE_R).extrude(T), [(0, 0, CENTRE_D)] + [(x, y, M16H) for x, y in RING] + [(0, -L1, M2H)])
    if pockets:
        for x, y in RING: s = s.cut(cq.Workplane("XY").center(x, y).circle(POCKET_D / 2).extrude(POCKET_DEEP))      # for the M1.6 pan heads
    return s
def rod_flat(L1): return holes(P.hull2((0, 0), ROD_W, (0, -L1), ROD_W - 1e-4).extrude(T), [(0, 0, M2H), (0, -L1, M2H)])
def lever():
    c = d(DELTA); return (RCC * c[0], RCC * c[1])
def shoe_holes(Lf): return [(0.0, -(Lf - SHOE_C)), (0.0, -(Lf - SHOE_C - SHOE_PITCH))]
def lower_flat(Lf):
    """knee at the origin, limb along -y. Lf = knee to the centre of the shoe ball. The last 19 mm are the Mini Pupper calf tip."""
    p2 = lever(); tf = lambda xt, yt: (float(yt), float(-(Lf + xt - SHOE_C)))
    tip = cq.Workplane("XY").polyline([tf(x, y) for x, y in TIP]).close().extrude(T)
    neck = tf(-TIP_BACK + 2.0, 0.08)
    s = P.hull2((0, 0), KNEE_R, neck, 2.75).extrude(T).union(tip).union(P.hull2((0, 0), KNEE_R, p2, LOBE_R).extrude(T)).union(P.hull2(p2, LOBE_R, (0, -15.0), 3.3).extrude(T))
    return holes(s, [(0, 0, M2H), (p2[0], p2[1], M2H)] + [(x, y, SHOE_HOLE) for x, y in shoe_holes(Lf)])
def shim_flat(): return cq.Workplane("XY").circle(3.0).circle(1.1).extrude(Y_SHIM[1] - Y_SHIM[0])
def fist(kind):
    """printed fist / foot: a disc that slides over the end of the lower plate and is clamped by two M2 x 6 + nuts through the
    two shoe holes. Its lowest point is where the shoe's would be. Limb frame at th2 = 0, knee at the origin."""
    L2 = G.SPEC[kind]["L"][1]; er = G.SPEC[kind]["end_r"]; Lf = foot_c(kind)
    cy = (Y_L[0] + Y_L[1]) / 2; z = -(L2 - er)
    s = P.ycyl(er, cy - FIST_W / 2, cy + FIST_W / 2, 0, z)
    s = s.cut(G.box(-3.65, 3.65, Y_L[0] - 0.12, Y_L[1] + 0.12, -(Lf + 0.25 + 0.3), z + er + 5))
    for hx, hy in shoe_holes(Lf):
        s = s.cut(P.ycyl(1.15, cy - 10, cy + 10, 0, hy)).cut(P.ycyl(2.1, cy + FIST_W / 2 - 1.5, cy + 10, 0, hy))        # screw + head recess
        s = s.cut(cq.Workplane("XY").polygon(6, 4.75).extrude(1.6).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, cy - FIST_W / 2 + 1.6, hy)))
    return s
def shoe(kind):
    """stand-in for the Mini Pupper 4 shoe: the 5.5 mm ball of its model + a sleeve over the plate end"""
    Lf = foot_c(kind); cy = (Y_L[0] + Y_L[1]) / 2
    return cq.Workplane("XY").sphere(SHOE_R).translate((0, cy, -Lf)).union(G.box(-4.4, 4.4, cy - 2.4, cy + 2.4, -Lf, -Lf + 12.5))
def slab(f, yy): return f.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, yy[1], 0))
def cyls(pts):
    s = None
    for x, z, y0, y1, r in pts:
        c = P.ycyl(r, y0, y1, x, z); s = c if s is None else s.union(c)
    return s
def horn():
    """the Mini Pupper 4 leg horn, simplified: hub on the inner shaft, 2.2 mm arm with the pivot 8 mm out, + its screws"""
    p1 = lever()
    s = P.ycyl(3.75, *HORN_HUB).union(P.xz_slab(P.hull2((0, 0), 4.05, p1, 3.1), *HORN_ARM))
    return s.union(cyls([(0, 0, HORN_ARM[1], HORN_ARM[1] + 1.6, 2.0), (p1[0], p1[1], HORN_ARM[0] - 0.9, HORN_ARM[0], 1.9),      # centre screw head; pivot screw head under the arm
                         (p1[0], p1[1], *Y_SHIM, 3.0)]))                                                                        # the 0.8 mm shim
NUT_H, NUT_R, SCREW_R = 2.9, 2.4, 1.0
def limb_parts(kind, th1=None, th2=None, end=None):
    """carbon limb, LEFT ARM type, limb frame - same call as gorilla.limb_parts. Each entry = what moves together.
    Screws are modelled full length: knee M2 x 12 (head on the module side), horn pivot and lever M2 x 8."""
    L1, L2 = G.SPEC[kind]["L"]; Lf = foot_c(kind); end = end or END[kind]
    if th1 is None: th1, th2 = G.STAND[kind]
    if kind == "leg": th1, th2 = -th1, -th2
    Y = (0, 1, 0); O = (0, 0, 0); p1 = lever()
    Kp = (L1 * d(th1)[0], 0, L1 * d(th1)[1]); Cp = (RCC * d(th2 + DELTA)[0], 0, RCC * d(th2 + DELTA)[1])
    up = lambda s: s.rotate(O, Y, -th1); lo = lambda s: s.rotate(O, Y, -th2).translate(Kp); cr = lambda s: s.rotate(O, Y, -th2)
    rd = lambda s: s.rotate(O, Y, -th1).translate(Cp)
    ring_heads = [(x, z, Y_U[1] - POCKET_DEEP, Y_U[1] - POCKET_DEEP + 1.3, 1.5) for x, z in RING]                                # M1.6 pan heads in their pockets
    horn_end = HORN_ARM[0] + 0.7 + 8.0; lever_end = Y_L[0] + 8.0; knee_end = Y_U[0] + 12.0
    return [("upper", up(slab(upper_flat(L1), Y_U).union(cyls([(0, -L1, Y_U[0] - 1.6, Y_U[0], 2.0)] + ring_heads))), G.BLACK),   # + knee screw head, inboard
            ("bearing", up(cyls([(0, -L1, *Y_B, BRG_D / 2)])), G.STEEL),
            ("horn", cr(horn()), G.STEEL),
            ("rod", rd(slab(rod_flat(L1), Y_R).union(cyls([(0, 0, Y_R[1], Y_R[1] + NUT_H, NUT_R), (0, -L1, Y_R[1], Y_R[1] + NUT_H, NUT_R),      # + the two locknuts on top
                                                           (0, 0, Y_R[1], horn_end, SCREW_R), (0, -L1, Y_R[1], lever_end, SCREW_R)]))), G.DARK),   # + the screw ends
            ("lower", lo(slab(lower_flat(Lf), Y_L).union(cyls([(p1[0], p1[1], Y_L[0] - 2.0, Y_L[0], 1.9), (0, 0, Y_L[1], Y_L[1] + NUT_H, NUT_R),   # + lever screw head below, knee locknut on top
                                                              (0, 0, Y_L[1], knee_end, SCREW_R)]))), G.BLACK),
            ("fist", lo(fist(kind) if end == "fist" else shoe(kind)), G.YELLOW if end == "fist" else G.DARK)]
