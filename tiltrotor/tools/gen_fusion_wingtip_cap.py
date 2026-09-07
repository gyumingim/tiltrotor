# -*- coding: utf-8 -*-
"""Rounded wing tip cap over the outermost CAP mm (user: "날개끝 5mm"): Hoerner-style roll-over — the lower surface stays,
the upper surface drops onto it along a quarter-ellipse, so the tip edge reads as a ~5 mm round from above/ahead.
Fillets on the tip face fail in Fusion at any radius (split outline, Ø2.5 TE, bore rings), hence the loft cap.

Fusion script (component airframe_fixed): cut x [1000-CAP, 1001] (and the mirror) from pod_wing_v5, the two spars and
the aileron hinge rods; sketch scaled sections at x = 1000-CAP .. 1000 (thickness ratio s = sqrt(1-t^2), floor 0.08),
ruled 2-section lofts, join. Writes outputs/fusion/fz_wingtip_cap.py
"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
CAP = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
DATUM_Z = 21.25
sys.argv = [sys.argv[0], "2.5", str(DATUM_Z)]                 # gen_fusion_wing_te reads argv at import
from gen_fusion_wing_te import section_points, INC_DEG        # noqa: E402
from gen_fusion_root_fairing import closed_section, N_PTS      # noqa: E402

def scaled_section(loop, s):
    """collapse the section onto its lower surface: for each point, z' = z_low(y) + s*(z - z_low(y))."""
    u = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))]); v = np.array([-u[1], u[0]])
    le = loop[np.argmin(loop @ u)]
    c = (loop - le) @ u; h = (loop - le) @ v                    # chordwise / thickness coordinates
    i_le = int(np.argmin(c)); upper = np.arange(0, i_le + 1); lower = np.arange(i_le, len(loop))
    lo_c, lo_h = c[lower], h[lower]; order = np.argsort(lo_c)
    h_low = np.interp(c, lo_c[order], lo_h[order])
    h2 = np.where(np.isin(np.arange(len(loop)), upper), h_low + s * (h - h_low), h)
    # TE arc points (after the lower surface in Selig order) also collapse toward the lower line
    arc = np.arange(len(loop) - 7, len(loop)); h2[arc] = h_low[arc] + s * (h[arc] - h_low[arc])
    return le + np.outer(c, u) + np.outer(h2, v)

def resample(Q, n=N_PTS):
    P = np.vstack([Q, Q[:1]]); seg = np.hypot(*np.diff(P, axis=0).T); sarc = np.r_[0.0, np.cumsum(seg)]
    t = np.linspace(0, sarc[-1], n + 1)[:-1]
    return np.column_stack([np.interp(t, sarc, P[:, 0]), np.interp(t, sarc, P[:, 1])])

def main():
    pts, _ = section_points(); loop = closed_section(np.asarray(pts))
    u = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))])
    i0 = int(np.argmax(loop @ u)); loop = np.roll(loop, -i0, axis=0)   # same start (aft-most) and the SAME point order for every
    fr = [-1.0 / CAP, 0.0, 0.5, 0.8, 0.95, 1.0]                        # section: point-to-point morph, no arc-length resampling;
    secs = []                                                           # the first section sits 1 mm INSIDE the cut so the join overlaps
    for f in fr:
        s = 1.0 if f <= 0.0 else max(0.15, math.sqrt(max(0.0, 1 - f * f)))
        Q = scaled_section(loop, s); secs.append((1000.0 - CAP + f * CAP, s, Q))
        print("x %.2f  thickness ratio %.2f  z[%.1f, %.1f]" % (secs[-1][0], s, Q[:, 1].min(), Q[:, 1].max()))
    S = r'''import adsk.core, adsk.fusion
SECS = __SECS__
CAP = __CAP__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    def cb(n):
        for b in comp.bRepBodies:
            if b.name == n: return b
    if any(s.name.startswith('wingtip_cap') for s in comp.sketches): print('ABORT: cap sketches exist'); return
    v0 = cb('pod_wing_v5').volume
    def slab(x0, x1):
        c = adsk.core.Point3D.create((x0 + x1)/20.0, 44.0, 2.0)
        obb = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), abs(x1 - x0)/10.0, 40.0, 30.0)
        return tmp.createBox(obb)
    def cut(target_name, shape):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: t = comp.bRepBodies.add(shape, bf); t.name = 'tmp_tipcut'
        finally: bf.finishEdit()
        t = bf.bodies.item(0); col = adsk.core.ObjectCollection.create(); col.add(t)
        ci = feats.combineFeatures.createInput(cb(target_name), col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        feats.combineFeatures.add(ci)
    for s in (1, -1):
        x0, x1 = s*(1000.0 - CAP), s*1001.0
        for n in ('pod_wing_v5', 'spar_front_14x12', 'spar_rear_12x10', 'hinge_rod_R' if s > 0 else 'hinge_rod_L'):
            if cb(n): cut(n, slab(x0, x1))
    print('tip slabs cut: pod_wing_v5 %.1f -> %.1f cm3' % (v0, cb('pod_wing_v5').volume))
    for s, tag in ((1, 'R'), (-1, 'L')):
        profiles = []
        for x, ratio, pts in SECS:
            pin = comp.constructionPlanes.createInput(); pin.setByOffset(comp.yZConstructionPlane, V(s*x)); pl = comp.constructionPlanes.add(pin); pl.name = 'wingtip_cap_%s_%.1f' % (tag, x)
            sk = comp.sketches.add(pl); sk.name = 'wingtip_cap_%s_%.1f' % (tag, x)
            col = adsk.core.ObjectCollection.create()
            for y, z in pts: col.add(sk.modelToSketchSpace(Pt(s*x, y, z)))
            spl = sk.sketchCurves.sketchFittedSplines.add(col); spl.isClosed = True
            profiles.append(max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area))
        pieces = []
        for i in range(len(profiles) - 1):
            li = feats.loftFeatures.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            li.loftSections.add(profiles[i]); li.loftSections.add(profiles[i + 1]); li.isSolid = True
            lf = feats.loftFeatures.add(li); fb = lf.bodies.item(0); fb.name = 'tipcap_%s_%d' % (tag, i); pieces.append(fb.name)
        col = adsk.core.ObjectCollection.create()
        for n in pieces: col.add(cb(n))
        ci = feats.combineFeatures.createInput(cb('pod_wing_v5'), col); ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation; ci.isKeepToolBodies = False
        feats.combineFeatures.add(ci)
        print('%s cap: %d ruled pieces joined' % (tag, len(pieces)))
    b = cb('pod_wing_v5'); bb = b.boundingBox
    print('pod_wing_v5: vol %.1f cm3 (was %.1f), lumps %d, x[%.1f,%.1f] | timeline %d' % (b.volume, v0, b.lumps.count, bb.minPoint.x*10, bb.maxPoint.x*10, des.timeline.count))
'''
    lit = "[\n" + ",\n".join("(%.3f, %.3f, [\n%s\n])" % (x, s, ",\n".join("(%.3f, %.3f)" % (y, z) for y, z in Q)) for x, s, Q in secs) + "\n]"
    out = ROOT / "outputs" / "fusion"; (out / "fz_wingtip_cap.py").write_text(S.replace("__SECS__", lit).replace("__CAP__", str(CAP)), encoding="utf-8")
    print("wrote", out / "fz_wingtip_cap.py")

if __name__ == "__main__":
    main()
