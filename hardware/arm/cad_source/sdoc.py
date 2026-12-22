"""helpers: read a STEP into an XDE document, find components by name, tessellate"""
import numpy as np, trimesh
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location
def read(path):
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf")); rd = STEPCAFControl_Reader(); rd.SetNameMode(True); rd.SetColorMode(True)
    assert rd.ReadFile(path) == IFSelect_RetDone; rd.Transfer(doc); return doc
def tools(doc): return XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
def name(l):
    n = TDataStd_Name(); return n.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"
def components(st):
    """[(component label, referred label, name of the referred part)] of the (single) root assembly"""
    roots = TDF_LabelSequence(); st.GetFreeShapes(roots); root = roots.Value(1); ch = TDF_LabelSequence(); st.GetComponents_s(root, ch); out = []
    for i in range(1, ch.Length() + 1):
        l = ch.Value(i); ref = TDF_Label(); st.GetReferredShape_s(l, ref); out.append((l, ref, name(ref)))
    return root, out
def mesh(shape, lin=0.1, ang=0.3):
    BRepMesh_IncrementalMesh(shape, lin, False, ang, True); V = []; F = []; e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current()); loc = TopLoc_Location(); tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation(); n0 = len(V)
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(tr); V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get(); F.append((n0 + a - 1, n0 + c - 1, n0 + b - 1) if rev else (n0 + a - 1, n0 + b - 1, n0 + c - 1))
        e.Next()
    return trimesh.Trimesh(np.array(V), np.array(F), process=False)
