"""arm6_kin.py - kinematics of PUPPER ARM 6 (plain Python, no CAD needed). Same numbers as the CAD (arm6.py).

Frame: Mini Pupper body frame, mm: x forward, y left, z up. In the stand keyframe of your MuJoCo model the floor is at z = -78.7.

User angles, degrees:
  yaw    turn, + = to the left                       (base module, side shaft,   J1)
  sh     upper arm above the horizontal, 90 = up      (base module, ring,         J2)
  flex   elbow bend, 15 .. 105 (0 would be straight)  (base module, inner shaft,  J3 = flex - sh, the crank follows the forearm)
  roll   wrist roll, +90 = finger pivot horizontal    (wrist module, side shaft,  J4)
  pitch  both fingers; at roll +90, + = downward      (wrist module: ring = finger A = pitch + grip/2,
  grip   angle between the two fingers                               inner shaft = finger B = pitch - grip/2)
Signs and zero offsets of the six servos have to be found on the real arm: nothing here has been run on hardware.
"""
import math
AX = (8.0, 0.9)          # turn axis on the body (UNO Q cover base; was (3.0, 0.9))
Z0 = 42.3                # shoulder axis height in the body frame (UNO Q cover base, 2.5 mm top; was 45.8)
L1, L2 = 66.0, 52.0      # upper arm; elbow to jaw pivot (v8; was 75, 60)
YR = 23.3                # the forearm / wrist roll axis runs this far to the RIGHT of the turn axis (at yaw 0)
FINGER = 68.0            # jaw pivot to the tip of the upper jaw's nose (v9); the lower jaw ends at 62
GRASP = 52.0             # a good grasp point, measured from the jaw pivot (v8; was 60)
FLOOR = -78.7
# UNO Q base, post behind the motor: turning to the right depends on the shoulder angle (CAD sweep, 5 deg steps):
#   sh <= 0: yaw >= -65   sh 30: yaw >= -55   sh 60: yaw >= -30   sh 90: yaw >= -15   sh 110: yaw >= -10.   To the left it is free up to +180.
#   Pointing straight forward, keep sh >= 5 (the arm is 5 mm lower and would touch the display).
def yaw_min(sh):
    pts = [(-8, -65), (0, -65), (30, -55), (60, -30), (90, -15), (110, -10)]
    for (a0, y0), (a1, y1) in zip(pts, pts[1:]):
        if sh <= a1: return max(y0, y1) if sh >= a0 else y0
    return -10
LIMITS = dict(yaw=(-65, 180), sh=(-8, 110), flex=(15, 105), roll=(-90, 90), grip=(4, 80), finger_angle=(-70, 140))
# (the old note about turning past -90 does not apply to the UNO Q base)

def fk(yaw, sh, flex, roll=90.0, pitch=0.0, r=GRASP):
    """returns (elbow, finger pivot, point r mm out between the fingers), each (x, y, z) in the body frame"""
    y, th1, th2 = math.radians(yaw), math.radians(-sh), math.radians(-sh + flex)
    def out(u, lat, w):          # u = distance forward in the arm's plane, lat = to the left of the arm's plane, w = up
        return (AX[0] + u * math.cos(y) - lat * math.sin(y), AX[1] + u * math.sin(y) + lat * math.cos(y), Z0 + w)
    eu, ew = L1 * math.cos(th1), -L1 * math.sin(th1)
    pu, pw = eu + L2 * math.cos(th2), ew - L2 * math.sin(th2)
    # finger direction: start along the forearm, pitch about the finger pivot axis, whose direction depends on the roll
    rr, pp = math.radians(roll), math.radians(pitch)
    # forearm frame: a = along the forearm, d = "underside" direction (down / back), s = to the left
    fa, fd, fs = math.cos(pp), math.sin(pp) * math.sin(rr), math.sin(pp) * math.cos(rr)
    du = fa * math.cos(th2) - fd * math.sin(th2); dw = -fa * math.sin(th2) - fd * math.cos(th2)
    return out(eu, -YR, ew), out(pu, -YR, pw), out(pu + r * du, -YR + r * fs, pw + r * dw)

def ik_floor(x, y, z=FLOOR + 16.0, down=90.0, grip=40.0, r=GRASP):
    """pose that puts the grasp point at (x, y, z) with the fingers pointing 'down' degrees below the horizontal (roll +90).
    Returns a dict of user angles, or None when it is out of reach. Does NOT check collisions or limits."""
    dx, dy = x - AX[0], y - AX[1]; rho = math.hypot(dx, dy)
    if rho <= YR + 1: return None
    d = math.sqrt(rho * rho - YR * YR); yaw = math.degrees(math.atan2(dy, dx) + math.atan2(YR, d))
    g = math.radians(down); pu, pw = d - r * math.cos(g), (z - Z0) + r * math.sin(g); D = math.hypot(pu, pw)
    if D > L1 + L2 - 0.5 or D < abs(L1 - L2) + 0.5: return None
    flex = 180.0 - math.degrees(math.acos((L1 * L1 + L2 * L2 - D * D) / (2 * L1 * L2)))
    sh = math.degrees(math.atan2(pw, pu)) + math.degrees(math.acos((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D)))
    return dict(yaw=yaw, sh=sh, flex=flex, roll=90.0, pitch=down - (flex - sh), grip=grip)

def servo_angles(p):
    """the six joint angles in the order J1 .. J6 (degrees, before your own sign and zero calibration)"""
    return [p["yaw"], p["sh"], p["flex"] - p["sh"], p["roll"], p["pitch"] + p["grip"] / 2, p["pitch"] - p["grip"] / 2]

if __name__ == "__main__":
    p = ik_floor(40.0, -100.0); print("floor pick at x 40, y -100:", {k: round(v, 1) for k, v in p.items()})
    print("   grasp point:", [round(v, 1) for v in fk(p["yaw"], p["sh"], p["flex"], p["roll"], p["pitch"])[2]])
    print("   J1..J6:", [round(v, 1) for v in servo_angles(p)])
