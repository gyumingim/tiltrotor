# -*- coding: utf-8 -*-
"""Aileron hinge + actuation for the Fusion document (v12 state: aileron_R/L = aft 25 % chord, x 750..1000).

What it builds (each side, mirrored):
  * tip block: the outer 40 mm (x 960..1000) goes back to the fixed wing, so the hinge rod is held at both ends
  * hinge: aileron LE becomes a half-round of radius r_h about the hinge axis; the fixed TE gets a concave recess r_h + 0.5
  * Ø3 carbon hinge rod (x 740..1000) through a Ø3.2 bore in fixed wing + aileron + tip block
  * 9 g servo pocket in the fixed part of the outer segment (open on the lower surface), servo / arm / pushrod / horn placeholders
  * (script B) components + as-built revolute joint, limits +-25 deg, so the aileron actually swings in Fusion
Writes outputs/fusion/fz_aileron_mech_A.py (geometry) and fz_aileron_mech_B.py (components + joints).
"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402

CHORD, TE_H, INC = 200.0, 2.5, 3.0
LE_Y = 335.0
DATUM_Z = float(sys.argv[1]) if len(sys.argv) > 1 else 31.25            # wing chord datum at the LE (21.25 after the -10 mm move)
HINGE_FRAC = 0.75
X_IN, X_OUT, X_TIP = 750.0, 960.0, 1000.0        # aileron span 750..960, tip block 960..1000
ROD_D, ROD_CLR, HINGE_GAP, LE_MARGIN = 3.0, 0.2, 0.5, 0.3
ROD_X0 = 740.0                                    # rod starts 10 mm inside the fixed wing
SERVO = dict(x=785.0, len_x=22.5, len_y=22.8, h=12.0, x_frac=0.60)   # 9 g servo on its side; chord station of its centre
POCKET_CLR = 0.5
HORN_H, HORN_T, HORN_L = 12.0, 2.0, 12.0

def rot(x, z):
    a = math.radians(INC)
    return LE_Y + x * math.cos(a) + z * math.sin(a), DATUM_Z - x * math.sin(a) + z * math.cos(a)

def section():
    co = np.array(resolve("sd7062").coordinates, float); co = open_trailing_edge(co, TE_H / CHORD) * CHORD
    i_le = int(np.argmin(co[:, 0])); up, lo = co[:i_le + 1][::-1], co[i_le:]
    return (lambda x: float(np.interp(x, up[:, 0], up[:, 1]))), (lambda x: float(np.interp(x, lo[:, 0], lo[:, 1])))

def main():
    zu, zl = section()
    xh = HINGE_FRAC * CHORD
    t_h = zu(xh) - zl(xh); Yh, Zh = rot(xh, 0.5 * (zu(xh) + zl(xh)))
    r_h = t_h / 2 - LE_MARGIN; r_rec = r_h + HINGE_GAP
    xs = SERVO["x_frac"] * CHORD; Ys, Zs_low = rot(xs, zl(xs)); t_s = zu(xs) - zl(xs)
    print("hinge: chord station %.0f, thickness %.1f mm -> axis (Y %.2f, z %.2f), aileron LE radius %.2f, recess %.2f" % (xh, t_h, Yh, Zh, r_h, r_rec))
    print("servo: station %.0f (%.0f %% c), local thickness %.1f mm, lower surface z %.1f at Y %.1f, pocket depth %.1f" % (xs, 100 * SERVO["x_frac"], t_s, Zs_low, Ys, SERVO["h"] + POCKET_CLR))
    assert SERVO["h"] + POCKET_CLR < t_s - 2.0, "servo pocket would break through the upper skin"
    aero_hm = 0.21 * 383.0 * (0.21 * 0.05 * 0.05)          # Ch*q*S_a*c_a at 25 m/s, N m
    print("hinge moment at 25 m/s ~ %.3f N m = %.2f kgf cm (9 g servo: 1.5-1.8 kgf cm)" % (aero_hm, aero_hm * 10.2))
    P = dict(YH=Yh, ZH=Zh, RH=r_h, RREC=r_rec, ROD_R=ROD_D / 2, BORE_R=(ROD_D + ROD_CLR) / 2, X_IN=X_IN, X_OUT=X_OUT, X_TIP=X_TIP, ROD_X0=ROD_X0,
             SX=SERVO["x"], SLX=SERVO["len_x"], SLY=SERVO["len_y"], SH=SERVO["h"], SY=Ys, SZLOW=Zs_low, PCLR=POCKET_CLR,
             HORN_H=HORN_H, HORN_T=HORN_T, HORN_L=HORN_L, HORN_Y=Yh + 12.0, HORN_ZLOW=rot(xh + 12.0, zl(xh + 12.0))[1], GAP=HINGE_GAP)
    A = r'''import adsk.core, adsk.fusion, math
P = __P__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.0f,%.0f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    main = root.bRepBodies.itemByName('pod_wing_v5')
    if not main or root.bRepBodies.itemByName('hinge_rod_R'): print('ABORT: state'); return
    def find(name):                                   # body references go stale after later features: always re-resolve
        for b in root.bRepBodies:
            if b.name == name: return b
        raise RuntimeError('body %s not found' % name)
    def combine(target, tools, op):
        if isinstance(target, str): target = find(target)
        col = adsk.core.ObjectCollection.create()
        for t in tools: col.add(t)
        ci = feats.combineFeatures.createInput(target, col); ci.operation = op; ci.isKeepToolBodies = False
        return feats.combineFeatures.add(ci)
    JOIN, CUT = adsk.fusion.FeatureOperations.JoinFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation
    def cyl_x(x0, x1, y, z, r): return tmp.createCylinderOrCone(Pt(x0, y, z), r/10.0, Pt(x1, y, z), r/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    def tmpbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        out = bf.bodies.item(bf.bodies.count - 1) if bf.bodies.count else None      # itemByName is stale right after finishEdit
        if out is None:
            for cand in root.bRepBodies:
                if cand.name == name: out = cand
        if out is None: raise RuntimeError('temp body %s not found after finishEdit' % name)
        return out
    for s, tag in ((1, 'R'), (-1, 'L')):
        ail = root.bRepBodies.itemByName('aileron_' + tag)
        # 1. tip block back to the wing
        pin = root.constructionPlanes.createInput(); pin.setByOffset(root.yZConstructionPlane, V(s*P['X_OUT'])); pl = root.constructionPlanes.add(pin); pl.name = 'aileron_end_%s' % tag
        sf = feats.splitBodyFeatures.add(feats.splitBodyFeatures.createInput(ail, pl, True))
        pieces = [sf.bodies.item(i) for i in range(sf.bodies.count)]
        outer = max(pieces, key=lambda b: s*b.boundingBox.maxPoint.x); inner = min(pieces, key=lambda b: s*b.boundingBox.maxPoint.x)
        outer.name = 'tmp_tip_' + tag                 # free the name first: a rename onto a name still in use is silently suffixed
        inner.name = 'aileron_' + tag
        combine('pod_wing_v5', [outer], JOIN); main = find('pod_wing_v5'); ail = find('aileron_' + tag)
        # 2. hinge: half-round LE on the aileron, concave recess in the fixed part
        x0, x1 = sorted((s*P['X_IN'], s*P['X_OUT']))
        combine('aileron_' + tag, [tmpbody(cyl_x(x0 + P['GAP'], x1 - P['GAP'], P['YH'], P['ZH'], P['RH']), 'tmp_round')], JOIN); ail = find('aileron_' + tag)
        combine('pod_wing_v5', [tmpbody(cyl_x(x0 - P['GAP'], x1 + P['GAP'], P['YH'], P['ZH'], P['RREC']), 'tmp_recess')], CUT); main = find('pod_wing_v5')
        # 2b. end gaps: trim 0.5 mm off both aileron ends
        for cx in (x0 + P['GAP']/2, x1 - P['GAP']/2):
            combine('aileron_' + tag, [tmpbody(box(cx, P['YH'] + 30, P['ZH'], P['GAP'], 120, 80), 'tmp_endgap')], CUT); ail = find('aileron_' + tag)
        # 3. hinge rod bore + rod
        rx0, rx1 = sorted((s*P['ROD_X0'], s*P['X_TIP']))
        combine('pod_wing_v5', [tmpbody(cyl_x(rx0, rx1, P['YH'], P['ZH'], P['BORE_R']), 'tmp_bore')], CUT); main = find('pod_wing_v5')
        combine('aileron_' + tag, [tmpbody(cyl_x(rx0, rx1, P['YH'], P['ZH'], P['BORE_R']), 'tmp_bore2')], CUT); ail = find('aileron_' + tag)
        tmpbody(cyl_x(rx0, rx1, P['YH'], P['ZH'], P['ROD_R']), 'hinge_rod_' + tag)
        # 4. servo pocket (open on the lower surface) + placeholders: servo, arm, pushrod, horn
        zc = P['SZLOW'] - 1.0 + (P['SH'] + P['PCLR'] + 1.0)/2          # pocket: 1 mm below the skin up to SH + clearance
        combine('pod_wing_v5', [tmpbody(box(s*P['SX'], P['SY'], zc, P['SLX'] + P['PCLR'], P['SLY'] + P['PCLR'], P['SH'] + P['PCLR'] + 1.0), 'tmp_pocket')], CUT); main = find('pod_wing_v5')
        tmpbody(box(s*P['SX'], P['SY'], P['SZLOW'] + P['SH']/2, P['SLX'], P['SLY'], P['SH']), 'servo_9g_' + tag)
        arm_y = P['SY'] + P['SLY']/2; arm_z0 = P['SZLOW'] - 2.0
        tmpbody(box(s*P['SX'], arm_y, arm_z0 - 5.0, 1.5, 3.0, 12.0), 'servo_arm_' + tag)
        hy = P['HORN_Y']; hz = P['HORN_ZLOW']
        tmpbody(box(s*P['SX'], hy, hz - P['HORN_H']/2 + 2.0, P['HORN_T'], P['HORN_L'], P['HORN_H']), 'horn_' + tag)   # 2 mm into the slot
        combine('aileron_' + tag, [tmpbody(box(s*P['SX'], hy, hz + 1.0, P['HORN_T'] + 0.4, P['HORN_L'] + 0.4, 3.0), 'tmp_hornslot')], CUT); ail = find('aileron_' + tag)
        tmpbody(tmp.createCylinderOrCone(Pt(s*P['SX'], arm_y, arm_z0 - 10.0), 0.06, Pt(s*P['SX'], hy, hz - P['HORN_H'] + 2.0), 0.06), 'pushrod_' + tag)
        rods = [b for b in root.bRepBodies if b.name.split(' (')[0] == 'hinge_rod_' + tag]
        print(tag, 'aileron', bbs(ail), '| rod', bbs(rods[-1]) if rods else 'NOT FOUND', [b.name for b in rods])
    print('main', bbs(main), 'faces', main.faces.count, '| bodies', root.bRepBodies.count, '| timeline', des.timeline.count)
'''
    B = r'''import adsk.core, adsk.fusion, math
P = __P__
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    existing = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if 'aileron_R' in existing: print('ABORT: aileron components already exist'); return
    def comp(name, bodies):
        occ = existing.get(name)
        if occ is None:
            occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); occ.component.name = name
        for n in bodies:                                   # match by base name: Fusion may have suffixed "(1)" when an old body held the name
            for b in list(root.bRepBodies):
                if b.name.split(' (')[0] == n and b.isVisible: b.moveToComponent(occ); break
        return occ
    occW = comp('airframe_fixed', ['pod_wing_v5', 'spar_front_14x12', 'spar_rear_12x10', 'hinge_rod_R', 'hinge_rod_L', 'servo_9g_R', 'servo_9g_L', 'servo_arm_R', 'servo_arm_L', 'pushrod_R', 'pushrod_L'])
    for tag in ('R', 'L'):
        occA = comp('aileron_' + tag, ['aileron_' + tag, 'horn_' + tag])
        rod = None
        for b in occW.bRepBodies:
            if b.name.split(' (')[0] == 'hinge_rod_' + tag and b.isVisible: rod = b
        cyl = None
        for f in rod.faces:
            if f.geometry.objectType.split('::')[-1] == 'Cylinder': cyl = f
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cyl, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)   # cylinders: start/middle/end only
        ji = root.asBuiltJoints.createInput(occA, occW, geo)
        ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(ji); j.name = 'hinge_' + tag
        m = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        m.rotationLimits.isMinimumValueEnabled = True; m.rotationLimits.minimumValue = -math.radians(25)
        m.rotationLimits.isMaximumValueEnabled = True; m.rotationLimits.maximumValue = math.radians(25)
        print('joint', j.name, 'revolute, limits +-25 deg, axis via', rod.name)
    print('components', root.occurrences.count, '| joints', root.asBuiltJoints.count)
'''
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    (out / "fz_aileron_mech_A.py").write_text(A.replace("__P__", repr(P)), encoding="utf-8")
    (out / "fz_aileron_mech_B.py").write_text(B.replace("__P__", repr(P)), encoding="utf-8")
    print("wrote", out / "fz_aileron_mech_A.py", "and _B.py")

if __name__ == "__main__":
    main()
