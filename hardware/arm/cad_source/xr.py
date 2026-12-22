"""Exploded, labelled pictures of the GOLDBACK v3 gorilla: one arm, and the body. Parts are the same solids the STL files were made from."""
import os, math, tempfile, numpy as np, trimesh, cadquery as cq, gorilla as G
import matplotlib
from PIL import Image, ImageDraw, ImageFont
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepTools import BRepTools
OUT = "/home/claude/carbon"; TMP = tempfile.mkdtemp()
FONT = os.path.join(matplotlib.get_data_path(), "fonts", "ttf", "DejaVuSans.ttf"); FONTB = FONT.replace("DejaVuSans.ttf", "DejaVuSans-Bold.ttf")
COL = {"black": (96, 99, 110), "yellow": (250, 196, 30), "steel": (205, 206, 212), "motor": (128, 132, 146)}
def tri(s, lin=0.2, ang=0.35):
    BRepTools.Clean_s(s.val().wrapped); BRepMesh_IncrementalMesh(s.val().wrapped, lin, False, ang, True)
    f = f"{TMP}/t.stl"; w = StlAPI_Writer(); w.ASCIIMode = False; w.Write(s.val().wrapped, f); return trimesh.load(f)
def render(items, labels, out, az, el, size=(2000, 1300), margin=(470, 60), title=""):
    """items: [(mesh, colour, offset)]; labels: [(text lines, anchor xyz, side)]"""
    a, e = math.radians(az), math.radians(el)
    f = np.array((-math.cos(e) * math.cos(a), -math.cos(e) * math.sin(a), -math.sin(e)))      # into the screen
    r = np.cross(f, (0, 0, 1)); r /= np.linalg.norm(r); u = np.cross(r, f)
    V, F, C, KEEP = [], [], [], []; n0 = 0
    for m, col, off in items:
        v = m.vertices + np.array(off); V.append(v); F.append(m.faces + n0); n0 += len(v)
        nrm = m.face_normals; lit = 0.35 + 0.65 * np.clip(nrm @ -(f * 0.75 + np.array((0.25, -0.35, -0.5)) * 0.6), 0, 1) ** 0.8
        C.append(np.clip(np.outer(lit, COL[col]), 0, 255)); KEEP.append(nrm @ f < 0.02)        # only faces turned toward the viewer
    V = np.vstack(V); F = np.vstack(F); C = np.vstack(C); keep = np.concatenate(KEEP); F = F[keep]; C = C[keep]
    x, y, z = V @ r, V @ u, V @ f
    S = 2; W, H = size[0] * S, size[1] * S; mx, my = margin[0] * S, margin[1] * S
    sc = min((W - 2 * mx) / (x.max() - x.min()), (H - 2 * my - 90 * S) / (y.max() - y.min()))
    cx, cy = (x.max() + x.min()) / 2, (y.max() + y.min()) / 2
    px = lambda xx: W / 2 + (xx - cx) * sc; py = lambda yy: H / 2 + 30 * S - (yy - cy) * sc
    X, Y = px(x), py(y); order = np.argsort(-z[F].mean(axis=1))
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
    for i in order:
        t = F[i]; d.polygon([(X[t[0]], Y[t[0]]), (X[t[1]], Y[t[1]]), (X[t[2]], Y[t[2]])], fill=tuple(int(c) for c in C[i]))
    im = im.resize(size, Image.LANCZOS); d = ImageDraw.Draw(im)
    fb, fn, ft = ImageFont.truetype(FONTB, 25), ImageFont.truetype(FONT, 21), ImageFont.truetype(FONTB, 34)
    d.text((40, 24), title, font=ft, fill=(20, 20, 20))
    for side in ("L", "R", "T", "B"):
        ls = [l for l in labels if l[2] == side]
        if not ls: continue
        pts = [(px(np.dot(l[1], r)) / S, py(np.dot(l[1], u)) / S) for l in ls]; n = len(ls)
        if side in "LR":
            idx = np.argsort([p[1] for p in pts]); top, bot = 110, size[1] - 70
            for k, i in enumerate(idx):
                lines, _, _ = ls[i]; ax, ay = pts[i]; ty = top + (bot - top) * (k + 0.5) / n - 14 * len(lines)
                tx = 30 if side == "L" else size[0] - margin[0] + 40
                ex = tx + 395 if side == "L" else tx - 12
                d.line([(ax, ay), (ex, ty + 16)], fill=(200, 40, 40), width=2); d.ellipse([ax - 5, ay - 5, ax + 5, ay + 5], fill=(200, 40, 40))
                for j, t in enumerate(lines): d.text((tx, ty + j * 27), t, font=fb if j == 0 else fn, fill=(15, 15, 15) if j == 0 else (70, 70, 70))
        else:
            idx = np.argsort([p[0] for p in pts]); wslot = (size[0] - 60) / n
            for k, i in enumerate(idx):
                lines, _, _ = ls[i]; ax, ay = pts[i]; tx = 30 + wslot * k + 8
                ty = 95 if side == "T" else size[1] - 40 - 27 * 3
                ey = ty + 27 * len(lines) + 8 if side == "T" else ty - 8
                d.line([(ax, ay), (tx + 60, ey)], fill=(200, 40, 40), width=2); d.ellipse([ax - 5, ay - 5, ax + 5, ay + 5], fill=(200, 40, 40))
                for j, t in enumerate(lines): d.text((tx, ty + j * 27), t, font=fb if j == 0 else fn, fill=(15, 15, 15) if j == 0 else (70, 70, 70))
    im.save(out); print("wrote", out)
