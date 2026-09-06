# -*- coding: utf-8 -*-
"""Wing-root fairing ("maximum" per the user) as a lofted body joined to pod_wing_v5 (Fusion v18, component context).

Sections at span stations |x| = 34 (inside the pod), 60, 90, 120, 150: the rotated wing section (SD7062 c200, +3 deg,
TE 2.5 round) offset along its outward normals by d(n) = d_low on the lower/side surfaces blending to d_up on the upper
surface (the shoulder ridge is nearly flush with the pod top, so almost no offset there), and stretched aft of the TE by
e (a smooth cusp). Offsets and extension shrink to zero outboard, so the loft vanishes into the wing at |x| = 150; the
inboard section sits inside the pod and is absorbed by the join. Writes outputs/fusion/fz_root_fairing.py.
"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
from gen_fusion_wing_te import section_points, INC_DEG  # noqa: E402  (same section as the wing)

STATIONS = [  # |x|, d_low, d_up, aft extension e
    (34.0, 12.0, 0.5, 6.0), (60.0, 10.0, 1.5, 25.0), (90.0, 6.0, 1.5, 20.0), (120.0, 2.5, 1.0, 10.0), (150.0, 0.0, 0.0, 0.0)]
# station 34 also gets a small cusp: a round-TE section lofted to a cusp section self-intersects in Fusion
N_PTS = 64

def normalize(Q):
    """same topology for every loft section: start at the aft-most point, then N_PTS points equally spaced by arc length."""
    u = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))])
    i0 = int(np.argmax(Q @ u)); Q = np.roll(Q, -i0, axis=0)
    P = np.vstack([Q, Q[:1]]); seg = np.hypot(*np.diff(P, axis=0).T); s = np.r_[0.0, np.cumsum(seg)]
    t = np.linspace(0, s[-1], N_PTS + 1)[:-1]
    return np.column_stack([np.interp(t, s, P[:, 0]), np.interp(t, s, P[:, 1])])

def closed_section(pts):
    """pts: open Selig loop (upper TE -> LE -> lower TE) in doc (Y, z); close the TE with a semicircle (as in the sketch)."""
    te_mid = 0.5 * (pts[0] + pts[-1]); r = 0.5 * np.hypot(*(pts[0] - pts[-1]))
    u = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))])
    ang = np.linspace(-math.pi / 2, math.pi / 2, 9)[1:-1]
    v = np.array([-u[1], u[0]])                                  # up-normal of the chord
    arc = [te_mid + r * (math.cos(a) * u + math.sin(a) * v) for a in ang[::-1]]   # from the lower TE point round to the upper
    loop = np.vstack([pts, arc])                                 # upper TE -> LE -> lower TE -> arc -> (back to upper TE)
    return loop

def offset_loop(loop, d_low, d_up, ext, n_arc=7):
    """loop = open Selig points + n_arc TE-arc points (closed_section). With an aft extension the arc is dropped and the
    section closes at a single cusp point, so the fitted spline never self-intersects at the tip."""
    if ext > 0: loop = loop[:-n_arc]
    n = len(loop); P = loop
    tang = np.roll(P, -1, axis=0) - np.roll(P, 1, axis=0); tang /= np.linalg.norm(tang, axis=1)[:, None]
    nrm = np.column_stack([tang[:, 1], -tang[:, 0]])              # outward for a clockwise loop (upper -> LE -> lower)
    # make sure normals point outward: the centroid test
    c = P.mean(axis=0)
    if np.mean(np.einsum("ij,ij->i", nrm, P - c)) < 0: nrm = -nrm
    w_up = 0.5 * (1 + nrm[:, 1])                                  # 1 on the upper surface, 0 on the lower
    d = d_low * (1 - w_up) + d_up * w_up
    Q = P + nrm * d[:, None]
    if ext > 0:                                                    # cusp: stretch the aft 35 % of the chord along the chord direction
        u = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))])
        le = P[np.argmin(P @ u)]; s = (Q - le) @ u; L = s.max()
        t = np.clip((s / L - 0.65) / 0.35, 0, 1)
        Q = Q + np.outer(t ** 2 * ext, u)
        # collapse the aft region toward the chord line so the upper/lower curves meet at one cusp point
        v = np.array([-u[1], u[0]]); h = (Q - le) @ v
        Q = Q - np.outer(t ** 2 * h * 0.9, v)
        cusp = le + u * (L + ext + 0.8) + v * float(np.mean(h[t > 0.99])) * 0.1
        Q = np.vstack([Q[:1] * 0 + cusp, Q[1:-1], ])      # loop starts at the cusp: cusp -> upper -> LE -> lower (-> back to cusp)
    return Q

def self_intersects(Q):
    P = np.vstack([Q, Q[:1]]); n = len(P) - 1
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    for i in range(n):
        for j in range(i + 2, n):
            if i == 0 and j == n - 1: continue
            a, b, c, d = P[i], P[i + 1], P[j], P[j + 1]
            if (cross(a, b, c) * cross(a, b, d) < 0) and (cross(c, d, a) * cross(c, d, b) < 0): return (i, j)
    return None

def main():
    pts, _ = section_points()
    loop = closed_section(np.asarray(pts))
    secs = []
    for x, dl, du, e in STATIONS:
        Qk = normalize(offset_loop(loop, dl, du, e))
        secs.append((x, Qk))
        print("station %.0f: %d pts, y[%.1f, %.1f] z[%.1f, %.1f], self-intersection: %s" % (x, len(Qk), Qk[:, 0].min(), Qk[:, 0].max(), Qk[:, 1].min(), Qk[:, 1].max(), self_intersects(Qk)))
    S = r'''import adsk.core, adsk.fusion
SECS = __SECS__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occ = None
    for i in range(root.occurrences.count):
        if root.occurrences.item(i).component.name == 'airframe_fixed': occ = root.occurrences.item(i)
    comp = occ.component; feats = comp.features
    main = None
    for b in comp.bRepBodies:
        if b.name == 'pod_wing_v5': main = b
    if main is None: print('ABORT: state'); return
    for lf in list(feats.loftFeatures):                    # leftovers of a partly failed earlier run
        try:
            if lf.bodies.count and lf.bodies.item(0).name.startswith('root_fairing'): lf.deleteMe()
        except Exception: pass
    for sk in list(comp.sketches):
        if sk.name.startswith('root_fairing'): sk.deleteMe()
    for pl in list(comp.constructionPlanes):
        if pl.name.startswith('root_fairing'):
            try: pl.deleteMe()
            except Exception: pass
    v0 = main.volume
    for s, tag in ((1, 'R'), (-1, 'L')):
        profiles = []
        for x, pts in SECS:
            pin = comp.constructionPlanes.createInput(); pin.setByOffset(comp.yZConstructionPlane, V(s*x)); pl = comp.constructionPlanes.add(pin); pl.name = 'root_fairing_%s_x%.0f' % (tag, x)
            sk = comp.sketches.add(pl); sk.name = 'root_fairing_%s_x%.0f' % (tag, x)
            col = adsk.core.ObjectCollection.create()
            for y, z in pts: col.add(sk.modelToSketchSpace(Pt(s*x, y, z)))
            spl = sk.sketchCurves.sketchFittedSplines.add(col); spl.isClosed = True
            profiles.append(max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area))
        pieces = []; failed = []
        for i in range(len(profiles) - 1):                       # two-section (ruled) lofts
            try:
                li = feats.loftFeatures.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
                li.loftSections.add(profiles[i]); li.loftSections.add(profiles[i + 1]); li.isSolid = True
                lf = feats.loftFeatures.add(li); fb = lf.bodies.item(0); fb.name = 'root_fairing_%s_%d' % (tag, i); pieces.append(fb.name)
            except Exception as ex:
                failed.append((i, str(ex).splitlines()[0][:60]))
        print(tag, 'loft pieces ok:', pieces, '| failed:', failed)
        if failed: continue
        def cb(n):
            for b in comp.bRepBodies:
                if b.name == n: return b
            raise RuntimeError(n)
        col = adsk.core.ObjectCollection.create()
        for n in pieces: col.add(cb(n))
        target = cb('pod_wing_v5'); v1 = target.volume
        ci = feats.combineFeatures.createInput(target, col); ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation; ci.isKeepToolBodies = False
        feats.combineFeatures.add(ci)
        print('%s fairing: %d ruled pieces joined, +%.1f cm3' % (tag, len(pieces), cb('pod_wing_v5').volume - v1))
    main = [b for b in comp.bRepBodies if b.name == 'pod_wing_v5'][0]
    print('pod_wing_v5 volume %.1f -> %.1f cm3 (+%.1f), faces %d | timeline %d' % (v0, main.volume, main.volume - v0, main.faces.count, des.timeline.count))
'''
    lit = "[\n" + ",\n".join("(%.1f, [\n%s\n])" % (x, ",\n".join("(%.3f, %.3f)" % (y, z) for y, z in Q)) for x, Q in secs) + "\n]"
    out = ROOT / "outputs" / "fusion"; (out / "fz_root_fairing.py").write_text(S.replace("__SECS__", lit), encoding="utf-8")
    print("wrote", out / "fz_root_fairing.py")

if __name__ == "__main__":
    main()
