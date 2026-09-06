# -*- coding: utf-8 -*-
"""H-tail control surfaces made real in the Fusion document (v13 state): split elevator, trimmed rudders, hinge rods,
half-round leading edges with recesses, servo placeholders, components and revolute joints.

Tail geometry (Fusion frame, from gen_tail_v2): stab TE Y 1058.5, root chord 100 (LE 958.5) / tip 80 (LE 978.5) at x +-425,
NACA0010 at -2 deg (TE up), stab chord line at the LE z 275.3; hinge plane Y 1028.5 (elevator/rudder chord 30).
Fins at x +-420: root chord 110 (LE 948.5) at z 15.3, tip chord 80 (LE 978.5) at z 275.3, cap to z 287.3.
Writes outputs/fusion/fz_tail_mech_A.py (geometry) and fz_tail_mech_B.py (components + joints).
"""
import math, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]

TE, HINGE = 1058.5, 1028.5
STAB_LE_ROOT, STAB_LE_TIP, C_R, C_T, Z_STAB, INC = 958.5, 978.5, 100.0, 80.0, 275.3, 2.0
FIN_X, FIN_LE_ROOT, FIN_C_R, FIN_C_T, FIN_Z0, FIN_ZT = 420.0, 948.5, 110.0, 80.0, 15.3, 275.3
ROD_D, ROD_CLR, GAP, LE_MARGIN = 3.0, 0.2, 0.5, 0.3        # hinge pins Ø3 carbon (Ø2 was only +10 % stiffness for the elevator strip)
SPAR_D, SPAR_CLR = 5.0, 0.3                                 # structural rods: stab full span + one per fin
SPAR_Y = 978.5 + 0.30 * 80.0                                # 1002.5: max-thickness line of the tip chord (44 % of the root chord)
FIN_SPAR_Z0, FIN_SPAR_Z1 = 26.0, 268.0                      # 2.5 mm above the boom bore (top 23.45) up to below the stab spar
ELEV_X0, ELEV_X1 = 10.5, 415.5            # elevator halves; fixed centre strip |x| <= 10, fin surface at ~416.9
RUD_Z0, RUD_Z1 = 25.8, 270.7              # rudder; fixed root strip 15.3..25.3, stab underside 271.2
SERVO = dict(lx=22.5, ly=22.8, h=12.0)

def naca_t(tc, x):   # full thickness / chord of a NACA 00xx at x/c
    return 2 * 5 * tc * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4)

def main():
    a = math.radians(INC)
    d_r, d_t = (HINGE - STAB_LE_ROOT) / math.cos(a), (HINGE - STAB_LE_TIP) / math.cos(a)
    z_r, z_t = Z_STAB + d_r * math.sin(a), Z_STAB + d_t * math.sin(a)
    z_h = 0.5 * (z_r + z_t)
    t_stab = min(naca_t(0.10, d_r / C_R) * C_R, naca_t(0.10, d_t / C_T) * C_T)
    t_fin = min(naca_t(0.10, (HINGE - FIN_LE_ROOT) / FIN_C_R) * FIN_C_R, naca_t(0.10, (HINGE - (TE - FIN_C_T)) / FIN_C_T) * FIN_C_T)
    r_e, r_f = min(t_stab, t_fin) / 2 - LE_MARGIN, min(t_stab, t_fin) / 2 - LE_MARGIN
    print("elevator hinge axis z %.2f (root %.2f / tip %.2f), stab thickness at hinge %.2f mm, round r %.2f, recess %.2f" % (z_h, z_r, z_t, t_stab, r_e, r_e + GAP))
    print("rudder: fin thickness at hinge %.2f mm, round r %.2f, recess %.2f; rod d %.1f bore %.1f" % (t_fin, r_f, r_f + GAP, ROD_D, ROD_D + ROD_CLR))
    ds_r, ds_t = (SPAR_Y - STAB_LE_ROOT) / math.cos(a), (SPAR_Y - STAB_LE_TIP) / math.cos(a)
    spar_z = Z_STAB + 0.5 * (ds_r + ds_t) * math.sin(a)
    t_spar = min(naca_t(0.10, ds_r / C_R) * C_R, naca_t(0.10, ds_t / C_T) * C_T)
    print("stab spar Ø%.0f at Y %.1f, z %.2f; stab thickness there %.1f mm (wall %.2f each side); fin spar z %.0f..%.0f" % (
        SPAR_D, SPAR_Y, spar_z, t_spar, (t_spar - SPAR_D - SPAR_CLR) / 2, FIN_SPAR_Z0, FIN_SPAR_Z1))
    assert (t_spar - SPAR_D - SPAR_CLR) / 2 >= 1.0, "stab spar wall too thin"
    P = dict(HINGE=HINGE, ZH=z_h, RE=r_e, RECE=r_e + GAP, RF=r_f, RECF=r_f + GAP, ROD_R=ROD_D / 2, BORE_R=(ROD_D + ROD_CLR) / 2, GAP=GAP,
             EX0=ELEV_X0, EX1=ELEV_X1, RZ0=RUD_Z0, RZ1=RUD_Z1, FINX=FIN_X, SLX=SERVO["lx"], SLY=SERVO["ly"], SH=SERVO["h"],
             STAB_TOP=Z_STAB + 6.6, FIN_CAP_TOP=287.3, BOOM_BOT=7.3,
             SPAR_R=SPAR_D / 2, SPAR_BORE_R=(SPAR_D + SPAR_CLR) / 2, SPAR_Y=SPAR_Y, SPAR_Z=spar_z, FZ0=FIN_SPAR_Z0, FZ1=FIN_SPAR_Z1)
    A = r'''import adsk.core, adsk.fusion, math
P = __P__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    def find(name):
        for b in root.bRepBodies:
            if b.name == name: return b
        raise RuntimeError('body %s not found' % name)
    if not root.bRepBodies.itemByName('elevator') or root.bRepBodies.itemByName('elevator_R'): print('ABORT: state'); return
    def combine(target, tools, op):
        if isinstance(target, str): target = find(target)
        col = adsk.core.ObjectCollection.create()
        for t in tools: col.add(t)
        ci = feats.combineFeatures.createInput(target, col); ci.operation = op; ci.isKeepToolBodies = False
        return feats.combineFeatures.add(ci)
    JOIN, CUT = adsk.fusion.FeatureOperations.JoinFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation
    def cyl(p0, p1, r): return tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    def tmpbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        out = bf.bodies.item(bf.bodies.count - 1) if bf.bodies.count else None
        if out is None:
            for cand in root.bRepBodies:
                if cand.name == name: out = cand
        if out is None: raise RuntimeError('temp body %s missing' % name)
        return out
    def plane(base, off, name):
        pin = root.constructionPlanes.createInput(); pin.setByOffset(base, V(off)); p = root.constructionPlanes.add(pin); p.name = name; return p
    def split(body, pl):
        sf = feats.splitBodyFeatures.add(feats.splitBodyFeatures.createInput(body, pl, True))
        return [sf.bodies.item(i) for i in range(sf.bodies.count)]
    YH, ZH = P['HINGE'], P['ZH']
    # ================= ELEVATOR: split into R / L halves inside the fins, fixed centre strip =================
    ev = find('elevator')
    parts = split(ev, plane(root.yZConstructionPlane, 10.0, 'elev_cut_x+10'))
    right = max(parts, key=lambda b: b.boundingBox.maxPoint.x); rest = min(parts, key=lambda b: b.boundingBox.maxPoint.x)
    right.name = 'tmp_elev_R'; rest.name = 'tmp_elev_rest'
    parts = split(find('tmp_elev_rest'), plane(root.yZConstructionPlane, -10.0, 'elev_cut_x-10'))
    left = min(parts, key=lambda b: b.boundingBox.minPoint.x); centre = max(parts, key=lambda b: b.boundingBox.minPoint.x)
    left.name = 'tmp_elev_L'; centre.name = 'tmp_elev_centre'
    combine('hstab', [find('tmp_elev_centre')], JOIN)
    for s, tag in ((1, 'R'), (-1, 'L')):
        parts = split(find('tmp_elev_' + tag), plane(root.yZConstructionPlane, s*P['EX1'], 'elev_cut_x%+.0f' % (s*P['EX1'])))
        outer = max(parts, key=lambda b: s*b.boundingBox.maxPoint.x); half = min(parts, key=lambda b: s*b.boundingBox.maxPoint.x)
        outer.name = 'tmp_elev_outer'; half.name = 'elevator_' + tag
        combine('hstab', [find('tmp_elev_outer')], JOIN)
        x0, x1 = sorted((s*10.0, s*P['EX1']))
        xin = x0 if s > 0 else x1                                   # inboard end sits at |x| = 10: open a 0.5 gap there
        combine('elevator_' + tag, [tmpbody(box(xin + s*P['GAP']/2, YH + 30, ZH, P['GAP'], 120, 80), 'tmp_gap')], CUT)
        xa, xb = (x0 + P['GAP'], x1) if s > 0 else (x0, x1 - P['GAP'])
        combine('elevator_' + tag, [tmpbody(cyl((xa, YH, ZH), (xb, YH, ZH), P['RE']), 'tmp_round')], JOIN)
        xr0, xr1 = (x0, x1 + P['GAP']) if s > 0 else (x0 - P['GAP'], x1)   # recess: half span + 0.5 at the fin end
        combine('hstab', [tmpbody(cyl((xr0, YH, ZH), (xr1, YH, ZH), P['RECE']), 'tmp_recess')], CUT)
    # elevator rod: one Ø2 carbon rod x -425..425 through the stab centre strip, both halves and the fin tips
    combine('hstab', [tmpbody(cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    for tag in ('R', 'L'):
        combine('elevator_' + tag, [tmpbody(cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
        combine('fin_' + tag, [tmpbody(cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    tmpbody(cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['ROD_R']), 'hinge_rod_elevator')
    # ================= RUDDERS: trim to the fin between root strip and stab, hinge round, vertical rod =================
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']
        parts = split(find('rudder_' + tag), plane(root.xYConstructionPlane, P['RZ1'], 'rud_cut_z%.0f' % P['RZ1']))
        top = max(parts, key=lambda b: b.boundingBox.maxPoint.z); low = min(parts, key=lambda b: b.boundingBox.maxPoint.z)
        top.name = 'tmp_rud_top'; low.name = 'tmp_rud_low'
        combine('fin_' + tag, [find('tmp_rud_top')], JOIN)
        parts = split(find('tmp_rud_low'), plane(root.xYConstructionPlane, P['RZ0'], 'rud_cut_z%.0f' % P['RZ0']))
        mid = max(parts, key=lambda b: b.boundingBox.maxPoint.z); base = min(parts, key=lambda b: b.boundingBox.maxPoint.z)
        base.name = 'tmp_rud_base'; mid.name = 'rudder_' + tag
        combine('fin_' + tag, [find('tmp_rud_base')], JOIN)
        for zc in (P['RZ0'] + P['GAP']/2, P['RZ1'] - P['GAP']/2):
            combine('rudder_' + tag, [tmpbody(box(x, YH + 30, zc, 60, 120, P['GAP']), 'tmp_gap')], CUT)
        combine('rudder_' + tag, [tmpbody(cyl((x, YH, P['RZ0'] + P['GAP']), (x, YH, P['RZ1'] - P['GAP']), P['RF']), 'tmp_round')], JOIN)
        combine('fin_' + tag, [tmpbody(cyl((x, YH, P['RZ0'] - P['GAP']), (x, YH, P['RZ1'] + P['GAP']), P['RECF']), 'tmp_recess')], CUT)
        combine('fin_' + tag, [tmpbody(cyl((x, YH, 17.0), (x, YH, 280.0), P['BORE_R']), 'tmp_bore')], CUT)
        combine('rudder_' + tag, [tmpbody(cyl((x, YH, 17.0), (x, YH, 280.0), P['BORE_R']), 'tmp_bore')], CUT)
        tmpbody(cyl((x, YH, 17.0), (x, YH, 280.0), P['ROD_R']), 'hinge_rod_rudder_' + tag)
        # ---- servos (placeholders): elevator servo in a fairing on the fin cap, rudder servo in a bay under the boom end ----
        zf = P['FIN_CAP_TOP'] + P['SH']/2 + 1.0
        tmpbody(box(x, 1000.0, zf, P['SLY'] + 3.0, P['SLX'] + 3.0, P['SH'] + 2.0), 'servo_fairing_elev_' + tag)
        tmpbody(box(x, 1000.0, zf, P['SLY'], P['SLX'], P['SH']), 'servo_9g_elev_' + tag)
        hx = s*(P['FINX'] - 12.0)
        tmpbody(box(hx, YH + 8.0, P['STAB_TOP'] + 4.0, 2.0, 12.0, 12.0), 'horn_elev_' + tag)
        combine('elevator_' + tag, [tmpbody(box(hx, YH + 8.0, P['STAB_TOP'] - 1.5, 2.4, 12.4, 3.0), 'tmp_slot')], CUT)
        tmpbody(cyl((hx, 1012.0, zf + 4.0), (hx, YH + 8.0, P['STAB_TOP'] + 9.0), 0.6), 'pushrod_elev_' + tag)
        zb = P['BOOM_BOT'] - P['SH']/2 - 1.0
        tmpbody(box(x, 1000.0, zb, P['SLY'] + 3.0, P['SLX'] + 3.0, P['SH'] + 2.0), 'servo_bay_rud_' + tag)
        tmpbody(box(x, 1000.0, zb, P['SLY'], P['SLX'], P['SH']), 'servo_9g_rud_' + tag)
        hxr = x + s*8.0
        tmpbody(box(hxr, YH + 8.0, P['RZ0'] + 10.0, 12.0, 12.0, 2.0), 'horn_rud_' + tag)
        combine('rudder_' + tag, [tmpbody(box(x + s*1.5, YH + 8.0, P['RZ0'] + 10.0, 3.0, 12.4, 2.4), 'tmp_slot')], CUT)
        tmpbody(cyl((hxr, 1012.0, zb), (hxr, YH + 8.0, P['RZ0'] + 10.0), 0.6), 'pushrod_rud_' + tag)
    # ================= STRUCTURAL CARBON: Ø5 stab spar through both fin tips, Ø5 vertical spar in each fin =================
    SY, SZ = P['SPAR_Y'], P['SPAR_Z']
    for n in ('hstab', 'fin_R', 'fin_L'):
        combine(n, [tmpbody(cyl((-425.0, SY, SZ), (425.0, SY, SZ), P['SPAR_BORE_R']), 'tmp_bore')], CUT)
    tmpbody(cyl((-425.0, SY, SZ), (425.0, SY, SZ), P['SPAR_R']), 'spar_hstab_5mm')
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']
        combine('fin_' + tag, [tmpbody(cyl((x, SY, P['FZ0']), (x, SY, P['FZ1']), P['SPAR_BORE_R']), 'tmp_bore')], CUT)
        tmpbody(cyl((x, SY, P['FZ0']), (x, SY, P['FZ1']), P['SPAR_R']), 'spar_fin_5mm_' + tag)
    for n in ('hstab', 'elevator_R', 'elevator_L', 'fin_R', 'rudder_R', 'fin_L', 'rudder_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'spar_hstab_5mm', 'spar_fin_5mm_R'):
        print('%-20s %s' % (n, bbs(find(n))))
    print('bodies', root.bRepBodies.count, '| timeline', des.timeline.count)
'''
    B = r'''import adsk.core, adsk.fusion, math
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occW = None
    for i in range(root.occurrences.count):
        if root.occurrences.item(i).component.name == 'airframe_fixed': occW = root.occurrences.item(i)
    if occW is None: print('ABORT: airframe_fixed component missing'); return
    if root.bRepBodies.itemByName('elevator_R') is None: print('ABORT: elevator_R not in root (already done?)'); return
    def move(names, occ):
        for n in names:
            b = root.bRepBodies.itemByName(n)
            if b: b.moveToComponent(occ)
    fixed = ['hstab', 'fin_R', 'fin_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L', 'boom_R_16x14_v2', 'boom_L_16x14_v2',
             'spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L']
    for tag in ('R', 'L'): fixed += ['servo_fairing_elev_' + tag, 'servo_9g_elev_' + tag, 'servo_bay_rud_' + tag, 'servo_9g_rud_' + tag, 'pushrod_elev_' + tag, 'pushrod_rud_' + tag]
    move(fixed, occW)
    def rod_face(name):
        for b in occW.bRepBodies:
            if b.name == name:
                for f in b.faces:
                    if f.geometry.objectType.split('::')[-1] == 'Cylinder': return f
        raise RuntimeError('rod %s not found' % name)
    def joint(occA, rodname, jname):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(rod_face(rodname), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        ji = root.asBuiltJoints.createInput(occA, occW, geo); ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(ji); j.name = jname
        m = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        m.rotationLimits.isMinimumValueEnabled = True; m.rotationLimits.minimumValue = -math.radians(25)
        m.rotationLimits.isMaximumValueEnabled = True; m.rotationLimits.maximumValue = math.radians(25)
        print('joint', jname, 'revolute +-25 deg on', rodname)
    for tag in ('R', 'L'):
        occE = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); occE.component.name = 'elevator_' + tag
        move(['elevator_' + tag, 'horn_elev_' + tag], occE); joint(occE, 'hinge_rod_elevator', 'hinge_elevator_' + tag)
        occR = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); occR.component.name = 'rudder_' + tag
        move(['rudder_' + tag, 'horn_rud_' + tag], occR); joint(occR, 'hinge_rod_rudder_' + tag, 'hinge_rudder_' + tag)
    print('components', root.occurrences.count, '| joints', root.asBuiltJoints.count, '| root bodies left', root.bRepBodies.count)
'''
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    (out / "fz_tail_mech_A.py").write_text(A.replace("__P__", repr(P)), encoding="utf-8")
    (out / "fz_tail_mech_B.py").write_text(B, encoding="utf-8")
    print("wrote", out / "fz_tail_mech_A.py", "and _B.py")

if __name__ == "__main__":
    main()
