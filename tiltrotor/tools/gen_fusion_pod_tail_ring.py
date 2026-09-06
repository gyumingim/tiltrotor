# -*- coding: utf-8 -*-
"""Pod tail ring Ø58.5 (5015 motor) -> Ø42.5 (4110-class motor, Ø41.5 bell): edits the fit points of the existing
'pod_profile_v5' sketch in place (tail stations only), so the revolve/shell/joins/fairing downstream recompute.
Same profile family as build_pod_v5 (cubic tail with zero slope at both ends, tangent to the motor bell).
Writes outputs/fusion/fz_pod_tail_ring.py.
"""
import sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_pod_v5 as P5  # noqa: E402

NEW_R_END = 41.5 / 2 + 0.5           # 21.25: the bell + a 0.5 mm lip of the end ring

def main():
    old = P5.stations()
    P5.R_END = NEW_R_END
    new = P5.stations()
    assert len(old) == len(new) and np.allclose(old[:, 0], new[:, 0])
    moves = [(int(k), float(new[k, 0]), float(old[k, 1]), float(new[k, 1])) for k in range(len(old)) if abs(new[k, 1] - old[k, 1]) > 1e-6]
    print("%d of %d fit points move (tail); end radius %.2f -> %.2f; max tail half-angle %.1f deg" % (
        len(moves), len(old), old[-1, 1], new[-1, 1], np.degrees(np.arctan(1.5 * (P5.R - NEW_R_END) / (P5.Y_END - P5.Y_MID1)))))
    S = r'''import adsk.core, adsk.fusion
MOVES = __MOVES__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    sk = root.sketches.itemByName('pod_profile_v5')
    if sk is None: print('ABORT: pod_profile_v5 sketch not found'); return
    spl = sk.sketchCurves.sketchFittedSplines.item(0); fp = spl.fitPoints
    if fp.count != __NPTS__: print('ABORT: fit point count', fp.count); return
    # sanity: the last point must still be at the old ring radius
    last = sk.sketchToModelSpace(fp.item(fp.count - 1).geometry)
    if abs(last.z*10 - __OLD_END__) > 0.05: print('ABORT: last point z %.2f (already edited?)' % (last.z*10)); return
    n = 0
    for k, y, r_old, r_new in MOVES:
        p = fp.item(k); cur = sk.sketchToModelSpace(p.geometry)
        tgt = sk.modelToSketchSpace(Pt(0.0, y, r_new)); g = p.geometry
        v = adsk.core.Vector3D.create(tgt.x - g.x, tgt.y - g.y, tgt.z - g.z)
        if p.move(v): n += 1
    print('moved', n, 'fit points')
    # health of the downstream timeline
    bad = []
    for i in range(des.timeline.count):
        it = des.timeline.item(i)
        try:
            hs = it.entity.healthState
            if hs != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState: bad.append((i, it.name, it.entity.errorOrWarningMessage[:60]))
        except Exception: pass
    print('unhealthy features:', bad[:10], '(%d total)' % len(bad))
    for i in range(root.occurrences.count):
        for b in root.occurrences.item(i).bRepBodies:
            if b.name == 'pod_wing_v5':
                bb = b.boundingBox; print('pod_wing_v5 vol %.1f faces %d z[%.1f,%.1f] y max %.1f' % (b.volume, b.faces.count, bb.minPoint.z*10, bb.maxPoint.z*10, bb.maxPoint.y*10))
'''
    lit = "[\n" + ",\n".join("(%d, %.4f, %.4f, %.4f)" % m for m in moves) + "\n]"
    out = ROOT / "outputs" / "fusion"
    (out / "fz_pod_tail_ring.py").write_text(S.replace("__MOVES__", lit).replace("__NPTS__", str(len(old))).replace("__OLD_END__", "%.4f" % old[-1, 1]), encoding="utf-8")
    print("wrote", out / "fz_pod_tail_ring.py")

if __name__ == "__main__":
    main()
