"""kin6.py - the arm as rigid meshes + one 4x4 per body, so poses can be checked (FCL) and drawn without rebuilding the CAD."""
import os, math, pickle, numpy as np, trimesh, arm7 as A, gorilla as G, xr
from trimesh.collision import CollisionManager
CACHE = "/home/claude/arm/kin7_meshes.pkl"
FLOOR = -78.7                                    # body frame z of the floor in the Mini Pupper's stand keyframe
def _defs():
    return {  # name: (solid in its own frame, frame, colour)
        "cover_base": (A.cover_base(), "fixed", "yellow"), "bridge": (A.bridge(), "fixed", "yellow"), "base_horn": (A.limb_to_body(G.horn_for("FL", 1)), "fixed", "steel"),
        "base_module": (G.module_for("FL"), "L", "motor"),
        "upper_inner": (A.upper_inner(), "U", "black"), "upper_cap": (A.cap_esp(), "U", "black"), "esp32": (A.esp_board(), "U", "green"), "badge": (G.badge(), "U", "yellow"),
        "elbow_horn": (A.horn_v3(), "C", "steel"), "horn_screws": (A.horn_screws(), "C", "steel"), "rod": (A.rod(), "R", "dark"), "forearm_pin": (A.forearm_pin(), "F", "steel"), "elbow_bearings": (A.bearings(), "F", "steel"),
        "forearm": (A.forearm(), "F", "black"), "wrist_cap": (A.wrist_cap(), "F", "yellow"), "wrist_horn": (A.m_to_f(A.horn_w1(), 0), "F", "steel"),
        "wrist_module": (G.module_M(), "M", "motor"),
        "finger_a": (A.finger_a(), "A", "yellow"), "finger_b": (A.finger_b(), "B", "yellow"), "finger_horn": (A.horn_3(), "B", "steel")}
def load(rebuild=False):
    if os.path.exists(CACHE) and not rebuild: return pickle.load(open(CACHE, "rb"))
    out = {}
    for n, (s, fr, col) in _defs().items():
        m = xr.tri(s, 0.08, 0.25); out[n] = (np.asarray(m.vertices), np.asarray(m.faces), fr, col)
    pickle.dump(out, open(CACHE, "wb")); return out
def _T(R=None, t=None):
    M = np.eye(4)
    if R is not None: M[:3, :3] = R
    if t is not None: M[:3, 3] = t
    return M
ry, rz = A._ry, A._rz
def frames(yaw=0.0, sh=40.0, flex=70.0, roll=90.0, pitch=20.0, grip=30.0):
    th1, th2 = A.angles(sh, flex); a, b = pitch + grip / 2, pitch - grip / 2
    TL = _T(rz(yaw) @ A.L2A, (A.AX[0], A.AX[1], A.Z0))
    K = (A.L1 * G.d(th1)[0], 0, A.L1 * G.d(th1)[1]); Cp = (A.RCC * G.d(th2 + G.DELTA)[0], 0, A.RCC * G.d(th2 + G.DELTA)[1])
    TF = TL @ _T(ry(-th2), K); TM = TF @ _T(rz(270.0 + roll), (0, A.YR, -A.L2))
    return {"fixed": np.eye(4), "L": TL, "U": TL @ _T(ry(-th1)), "C": TL @ _T(ry(-th2)), "R": TL @ _T(ry(-th1), Cp), "F": TF, "M": TM, "A": TM @ _T(ry(-a)), "B": TM @ _T(ry(-b))}
def posed(meshes, **pose):
    fr = frames(**pose); return {n: (trimesh.Trimesh(v @ fr[f][:3, :3].T + fr[f][:3, 3], fc, process=False), col) for n, (v, fc, f, col) in meshes.items()}
def dog_meshes():
    dog = pickle.load(open("/home/claude/arm/mp4_parts.pkl", "rb")); out = {}
    def colname(rgba): return "yellow" if rgba[0] > 0.9 and rgba[2] < 0.4 else ("steel" if rgba[0] > 0.4 else ("motor" if rgba[0] > 0.1 else "black"))
    for name, v, f, rgba in dog: out[name] = (trimesh.Trimesh(v, f, process=False), colname(rgba))
    dsp = trimesh.load("/mnt/user-data/uploads/minipupperesp/sim/model/parts/base_display.stl"); dsp.apply_scale(1000); out["base_display"] = (dsp, "black")
    return out
class Checker:
    """distances between the moving arm bodies and (a) the arm's own fixed parts, (b) the dog, (c) each other where they are not neighbours"""
    MOVING = ["base_module", "upper_inner", "upper_cap", "esp32", "elbow_horn", "rod", "forearm", "wrist_cap", "wrist_module", "finger_a", "finger_b"]
    def __init__(self, meshes=None, with_dog=True):
        self.meshes = meshes or load(); self.own = CollisionManager(); self.dog = CollisionManager(); self.mov = CollisionManager()
        for n in ("cover_base", "bridge"): v, f, fr, c = self.meshes[n]; self.own.add_object(n, trimesh.Trimesh(v, f, process=False))
        if with_dog:
            for n, (m, c) in dog_meshes().items():
                if n != "base_top_cover": self.dog.add_object(n, m)      # the UNO Q cover with the arm base replaces the dog's own top cover
        for n in self.MOVING: v, f, fr, c = self.meshes[n]; self.mov.add_object(n, trimesh.Trimesh(v, f, process=False))
        self.with_dog = with_dog
    def set(self, **pose):
        fr = frames(**pose)
        for n in self.MOVING: self.mov.set_transform(n, fr[self.meshes[n][2]])
        self.fr = fr
    def own_gap(self, skip=("base_module",)):
        """smallest distance from the moving parts (not the base module, which sits in both) to base + bridge"""
        d, names = self.mov.min_distance_other(self.own, return_names=True)
        if names[0] in skip:
            best = (1e9, None)
            for n in self.MOVING:
                if n in skip: continue
                m = CollisionManager(); v, f, frn, c = self.meshes[n]; m.add_object(n, trimesh.Trimesh(v, f, process=False), self.fr[frn])
                dd, nn = m.min_distance_other(self.own, return_names=True)
                if dd < best[0]: best = (dd, nn)
            return best
        return d, names
    def dog_gap(self):
        return self.mov.min_distance_other(self.dog, return_names=True)
    def lowest(self):
        z = 1e9; who = None
        for n in self.MOVING:
            v, f, frn, c = self.meshes[n]; zz = (v @ self.fr[frn][:3, :3].T + self.fr[frn][:3, 3])[:, 2].min()
            if zz < z: z, who = zz, n
        return z - FLOOR, who
    def pair_gap(self, a, b):
        ma, mb = CollisionManager(), CollisionManager()
        for m, n in ((ma, a), (mb, b)): v, f, frn, c = self.meshes[n]; m.add_object(n, trimesh.Trimesh(v, f, process=False), self.fr[frn])
        return ma.min_distance_other(mb)
