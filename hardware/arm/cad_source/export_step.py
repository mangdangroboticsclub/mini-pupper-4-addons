"""STEP export for publishing: every printed arm part, the arm assembly, and the arm on the user's UNO Q dog body (unoq.STEP)"""
import os, sys, time, json
HERE = os.path.dirname(os.path.abspath(__file__)); REF = os.path.join(HERE, "..", "..", "unoq_body")     # MD-300-150Actuator.step, unoq_top_cover.STEP, unoq.STEP (the dog body)
os.environ.setdefault("MD300_STEP", os.path.join(REF, "MD-300-150Actuator.step"))
import numpy as np, cadquery as cq, arm7 as A, gorilla as G, print_kit4 as K, sdoc
from OCP.gp import gp_Trsf
from OCP.TopLoc import TopLoc_Location
from OCP.TDataStd import TDataStd_Name
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_ColorGen
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.TDF import TDF_Label
OUT = os.environ.get("ARM_OUT", os.path.join(HERE, "out")); t0 = time.time(); O, X, Y, Z = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
for d in ("step/parts", "step"): os.makedirs(f"{OUT}/{d}", exist_ok=True)
POSE = dict(yaw=0.0, sh=40.0, flex=70.0, roll=90.0, pitch=20.0, grip=30.0)
# ---------------------------------------------------------------- 1. every printed part, in its printing position (the same as its STL)
def bed(s):
    b = s.val().BoundingBox(); return s.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
fin = lambda s: s.rotate(O, X, 90); fout = lambda s: s.rotate(O, X, -90)
PRINTED = {"unoq_cover_base_with_post": ("yellow", A.cover_base()), "arm_bridge": ("yellow", A.bridge().rotate(O, X, 180)), "upper_inner_b": ("black", fin(A.upper_inner())), "upper_cap_esp_b": ("black", fin(A.cap_esp())),
           "hub_badge": ("yellow", G.badge().rotate(O, X, 90)), "rod_screw": ("black", A.rod().rotate(O, Y, 90)), "forearm_yoke": ("black", fin(A.forearm())), "wrist_cap": ("yellow", fout(A.wrist_cap())),
           "jaw_lower_ring": ("yellow", fout(A.finger_a())), "jaw_upper_horn": ("yellow", fout(A.finger_b()))}
info = {}
for n, (col, s) in PRINTED.items():
    s = bed(s); f = f"{OUT}/step/parts/{n}.step"; cq.exporters.export(s, f); r = cq.importers.importStep(f); bb = r.val().BoundingBox()
    info[n] = dict(colour=col, solids=len(r.solids().vals()), volume_mm3=round(r.val().Volume(), 1), volume_source=round(s.val().Volume(), 1), size_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)], valid=bool(r.val().isValid()))
    print("%-28s %-6s solids %d  volume %8.1f (source %8.1f)  %s  valid %s" % (n, col, info[n]["solids"], info[n]["volume_mm3"], info[n]["volume_source"], info[n]["size_mm"], info[n]["valid"]), flush=True)
json.dump(info, open(f"{OUT}/step/parts_check.json", "w"), indent=1)
# ---------------------------------------------------------------- 2. the arm, assembled (body frame: x forward, y left, z up)
def rigid(fn):
    """4x4 of a chain of Workplane moves, found by sending four points through it"""
    pts = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]; q = []
    for p in pts:
        v = fn(cq.Workplane("XY").add(cq.Vertex.makeVertex(*p))).val(); q.append(np.array([v.X, v.Y, v.Z]))
    M = np.eye(4); M[:3, 3] = q[0]
    for i in range(3): M[:3, i] = q[i + 1] - q[0]
    assert abs(np.linalg.det(M[:3, :3]) - 1) < 1e-9; return M
def loc(M):
    tr = gp_Trsf(); tr.SetValues(*[float(x) for x in M[0]], *[float(x) for x in M[1]], *[float(x) for x in M[2]]); return TopLoc_Location(tr)
th1, th2 = A.angles(POSE["sh"], POSE["flex"]); up = lambda s: s.rotate(O, Y, -th1); fo = lambda s: A.f_to_limb(s, th1, th2); body = lambda s: A.limb_to_body(s, POSE["yaw"])
module = G.module_M().val()                                                     # the real MD-300-150, once; two placements
M_base = rigid(lambda s: body(s.rotate(O, Y, -90)))                              # = G.module_for("FL") in the limb frame, then onto the body
chk = body(G.module_for("FL")).val().BoundingBox(); mv = cq.Shape(module.wrapped.Moved(loc(M_base))).BoundingBox()
assert max(abs(chk.xmin - mv.xmin), abs(chk.ymax - mv.ymax), abs(chk.zmin - mv.zmin), abs(chk.zmax - mv.zmax)) < 1e-6, "base module placement"
M_wrist = rigid(lambda s: body(fo(A.m_to_f(s, POSE["roll"]))))
NAME = {"cover_base": "unoq_cover_base_with_post", "bridge": "arm_bridge", "upper_inner": "upper_inner_b", "upper_cap": "upper_cap_esp_b", "rod": "rod_screw", "forearm": "forearm_yoke", "wrist_cap": "wrist_cap",
        "finger_a": "jaw_lower_ring", "finger_b": "jaw_upper_horn", "base_horn": "horn_25T_base (bought)", "elbow_horn": "horn_single_arm_elbow (bought)", "wrist_horn": "horn_25T_wrist (bought)", "finger_horn": "horn_25T_jaw (bought)",
        "horn_screws": "elbow_horn_screws (bought)", "elbow_bearings": "bearings_6x10 (bought)", "forearm_pin": "rod_pin_M2x8 (bought)", "esp32": "ESP32_board (stand-in)"}
items = []                                                                       # (name, TopoDS shape with its placement, colour)
for n, s, c in A.assembly(**POSE):
    if n in ("base_module", "wrist_module"): continue
    items.append((NAME[n], s.val().wrapped, c))
items.append(("hub_badge", body(up(G.badge())).val().wrapped, G.YELLOW))
items.append(("MD-300-150_module_base (bought)", module.wrapped.Moved(loc(M_base)), G.MOTOR)); items.append(("MD-300-150_module_wrist (bought)", module.wrapped.Moved(loc(M_wrist)), G.MOTOR))
setname = lambda l, s: TDataStd_Name.Set_s(l, TCollection_ExtendedString(s, True))
def add_arm(st, ct):
    """the arm as one sub-assembly; the two motor modules share one shape"""
    armL = st.NewShape(); setname(armL, "pupper_arm_6")
    for n, sh, c in items:
        cl = st.AddComponent(armL, sh, False); ref = TDF_Label(); st.GetReferredShape_s(cl, ref); setname(cl, n); setname(ref, n.replace("_base (bought)", " (bought)").replace("_wrist (bought)", " (bought)") if n.startswith("MD-300") else n)
        ct.SetColor(ref, c.wrapped.GetRGB(), XCAFDoc_ColorGen)
    return armL
def write(doc, f):
    Interface_Static.SetCVal_s("write.step.schema", "AP214IS"); w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True); w.Transfer(doc, STEPControl_AsIs)
    ok = w.Write(f); print("wrote %s: status %s, %.1f MB, %.0f s" % (os.path.basename(f), ok, os.path.getsize(f) / 1e6, time.time() - t0), flush=True)
from OCP.XCAFApp import XCAFApp_Application
from OCP.TDocStd import TDocStd_Document
d1 = TDocStd_Document(TCollection_ExtendedString("XmlOcaf")); XCAFApp_Application.GetApplication_s().InitDocument(d1); st1, ct1 = sdoc.tools(d1); add_arm(st1, ct1); st1.UpdateAssemblies()
write(d1, f"{OUT}/step/pupper_arm_6_assembly.step")
# ---------------------------------------------------------------- 3. the arm on the user's dog body
M = np.array(json.load(open(os.path.join(HERE, "..", "docs", "body_to_assembly_frame.json")))["matrix"]); doc = sdoc.read(os.path.join(REF, "unoq.STEP")); st, ct = sdoc.tools(doc); root, comps = sdoc.components(st)
cov = [c for c in comps if c[2].startswith("上盖")]; assert len(cov) == 1
st.RemoveComponent(cov[0][0]); print("removed the original top cover:", cov[0][2], "(the arm's cover base takes its place); prototype removed:", st.RemoveShape(cov[0][1], True), flush=True)
armL = add_arm(st, ct); il = st.AddComponent(root, armL, loc(M)); setname(il, "pupper_arm_6"); st.UpdateAssemblies()
write(doc, f"{OUT}/step/MiniPupper_UNOQ_with_pupper_arm_6.step")
print("done")
