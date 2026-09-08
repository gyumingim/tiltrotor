# -*- coding: utf-8 -*-
"""Tail v4 "loop" (user 2026-09-08, after a photo of a commercial VTOL: constant-chord fins + stab forming one rounded
inverted-U): ONE NACA 0014 c100 section swept along a U path in the x-z plane (fin up, R70 corner, stab across, R70
corner, fin down) -> a single body tail_loop. No taper, no stab tips, no fin/stab pocket. The whole loop is rotated -1 deg
about the spar line (Y 1002.5, z 262) for the +1 deg stab incidence (fins lean 1 deg, invisible). Fin roots are seated
on the round Ø18 booms (saddle). Servos (5 g, 21 x 8.6 x 20): rudder servo in each fin root (inboard hatch), elevator
servos inside the stab at x +-330 (hatch on the lower surface). Spars: stab Ø5 x +-350 on the pivot line, fin Ø5 at
12 % chord z 12..190. Elevators x 10.5..340, rudders z 22..185, hinge Y 1028.5, half-round + shoulder caps + recess.

Frame: Fusion document frame, Y aft, x span, z up, mm. Writes outputs/fusion/fz_tail4_s1..s4.py (one transaction each):
  s1 retire the v3 tail (old9_*, hide; delete tail joints/occurrences; bounce-safe)
  s2 loop sweep, TE round, rotation, boom saddles, spars, servo pockets/channels
  s3 elevators + rudders (hinge-axis split, gaps, half-round, caps, recess, rods)
  s4 components + joints + placeholders
"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402
import gen_fusion_tail_v2 as V2  # noqa: E402

# ---------------- design values ----------------
TE, LE, HINGE = 1058.5, 958.5, 1028.5
CHORD, TC, TE_H, TE_R = 100.0, 0.14, 2.5, 1.15
FIN_X, Z_ROOT, Z_STAB, R_CORNER = 420.0, 9.3, 262.0, 70.0
Y_PATH = 1002.5                                  # path plane / spar station (44 % chord)
INC = 1.0                                        # stab LE up: loop rotated -INC about the x axis through (Y_PATH, Z_STAB)
ROD_D, ROD_CLR, GAP, LE_MARGIN, SPAR_D, SPAR_CLR = 3.0, 0.2, 0.5, 0.3, 5.0, 0.3
STAB_SPAR_X = 350.0                              # +-350: up to the corner start
FIN_SPAR = (970.5, 12.0, 190.0)                  # (Y, z0, z1): 12 % chord, ahead of the rudder servo
ELEV_X0, ELEV_X1 = 10.5, 340.0
RUD_Z0, RUD_Z1 = 22.0, 185.0
RODZ0, RODZ1 = 12.0, 200.0
SVL, SVW, SVH, CLR = 21.0, 8.6, 20.0, 0.4
RUD_SV = dict(y=987.5, z=23.2)                   # fin root, shaft +z, body along Y (Y 977..998), inboard hatch
RUD_CH_Z = 37.0
ELEV_SV = dict(x=330.0, y=982.5, z=Z_STAB)       # inside the stab, shaft along x, body along Y (972..993), lower-surface hatch
ELEV_HORN = dict(x=335.0, y=1036.0, z=252.0)
RUD_HORN = dict(dx=7.0, y=1036.0, z=RUD_CH_Z)
BOOM_Z, BOOM_W = 0.3, 18.0


def naca_t(x): return 2 * 5 * TC * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4)


BASE14 = np.array(resolve("naca0014").coordinates, dtype=float)
_step = max(1, len(BASE14) // 80)
_idx = sorted(set(list(range(0, len(BASE14), _step)) + [len(BASE14) - 1, int(np.argmin(BASE14[:, 0]))]))


def section14():
    c = open_trailing_edge(BASE14, TE_H / CHORD)
    return c[_idx]


def profile_poles():
    """root section of the RIGHT fin at z Z_ROOT: chord along Y from LE, thickness along x about FIN_X."""
    pts = section14()
    Y = LE + pts[:, 0] * CHORD; X = FIN_X + pts[:, 1] * CHORD
    poles, knots = V2.bspline(np.column_stack([X, Y]))
    return [(float(p[0]), float(p[1]), Z_ROOT) for p in poles], knots


S1 = V2.COMMON + r'''
OLD_FIXED = ['hstab', 'fin_R', 'fin_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L', 'spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L',
             'servo_5g_elev_R', 'servo_5g_elev_L', 'servo_arm_elev_R', 'servo_arm_elev_L', 'servo_5g_rud_R', 'servo_5g_rud_L', 'servo_arm_rud_R', 'servo_arm_rud_L',
             'pushrod_rud_R', 'pushrod_rud_L', 'pushrod_elev_R_vert', 'pushrod_elev_L_vert', 'pushrod_elev_R_link', 'pushrod_elev_L_link']
SURF = ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L', 'horn_elev_R', 'horn_elev_L', 'horn_rud_R', 'horn_rud_L')
def run(_context: str):
    c = Ctx(); root = c.root
    if 'elevator_R' not in c.occs or c.has('tail_loop'): print('ABORT: state'); return
    n = 0
    for b in c.comp.bRepBodies:
        base = b.name.split(' (')[0]
        if base in OLD_FIXED and b.isVisible: b.name = 'old9_' + base; b.isVisible = False; n += 1
    for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L'):
        for b in c.occs[tag].component.bRepBodies: b.name = 'old9_' + b.name.split(' (')[0]; b.isVisible = False; n += 1
    nj = sum(1 for j in list(root.asBuiltJoints) if j.name in ('hinge_elevator_R', 'hinge_elevator_L', 'hinge_rudder_R', 'hinge_rudder_L') and j.deleteMe())
    no = sum(1 for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L') if c.occs[tag].deleteMe())
    bounced = []
    for comp in (root, c.comp):
        for b in comp.bRepBodies:
            base = b.name.split(' (')[0]
            if base in SURF and b.isVisible: b.name = 'old9_' + base; b.isVisible = False; bounced.append(b.name)
            elif base.startswith('old'): b.isVisible = False
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('hidden %d, joints deleted %d, occurrences deleted %d, bounced %s | bodies %d | joints %d | occ %d | timeline %d' % (n, nj, no, bounced, n_all, root.asBuiltJoints.count, root.occurrences.count, c.des.timeline.count))
'''

S2 = V2.COMMON + r'''
POLES = __POLES__
KNOTS = __KNOTS__
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if c.has('tail_loop') or c.has('hstab'): print('ABORT: state'); return
    th = math.radians(-P['INC']); piv = Pt(0.0, P['YP'], P['ZS'])
    RM = adsk.core.Matrix3D.create(); RM.setToRotation(th, adsk.core.Vector3D.create(1, 0, 0), piv)
    def rp(x, y, z):
        dy, dz = y - P['YP'], z - P['ZS']; ct, st = math.cos(th), math.sin(th)
        return (x, P['YP'] + dy*ct - dz*st, P['ZS'] + dy*st + dz*ct)
    def rot(shape): c.tmp.transform(shape, RM); return shape
    def rcyl(p0, p1, r): return c.cyl(rp(*p0), rp(*p1), r)
    def rbox(*a, **k): return rot(c.box(*a, **k))
    # ---- 1. profile (right fin root section) + U path in the XZ plane at Y_PATH -> sweep ----
    skp = c.sketch_on(c.comp.xYConstructionPlane, P['ZR'], 'loop4_profile'); c.nurbs(skp, POLES, KNOTS); prof = c.biggest(skp)
    sk = c.sketch_on(c.comp.xZConstructionPlane, P['YP'], 'loop4_path')
    X, R, ZR, ZS = P['FINX'], P['R'], P['ZR'], P['ZS']; yp = P['YP']
    Q = lambda x, z: sk.modelToSketchSpace(Pt(x, yp, z))
    m = R*math.sin(math.radians(45)); k = R - m
    def far_end(curve, p):        # the sketch point of the curve that is NOT p (arcs may come back reversed)
        a, b = curve.startSketchPoint, curve.endSketchPoint
        return b if a.worldGeometry.distanceTo(p.worldGeometry) < b.worldGeometry.distanceTo(p.worldGeometry) else a
    l1 = sk.sketchCurves.sketchLines.addByTwoPoints(Q(X, ZR), Q(X, ZS - R)); e = l1.endSketchPoint
    a1 = sk.sketchCurves.sketchArcs.addByThreePoints(e, Q(X - k, ZS - k), Q(X - R, ZS)); e = far_end(a1, e)
    l2 = sk.sketchCurves.sketchLines.addByTwoPoints(e, Q(-X + R, ZS)); e = far_end(l2, e)
    a2 = sk.sketchCurves.sketchArcs.addByThreePoints(e, Q(-X + k, ZS - k), Q(-X, ZS - R)); e = far_end(a2, e)
    l3 = sk.sketchCurves.sketchLines.addByTwoPoints(e, Q(-X, ZR))
    path = feats.createPath(l1, True)
    print('path curves chained:', path.count)
    if path.count != 5: raise RuntimeError('path chain incomplete: %d curves' % path.count)
    si = feats.sweepFeatures.createInput(prof, path, NEW); si.orientation = adsk.fusion.SweepOrientationTypes.PerpendicularOrientationType
    sw = feats.sweepFeatures.add(si); loop = sw.bodies.item(0); loop.name = 'tail_loop'
    print('tail_loop swept:', bbs(loop), '| path curves', sk.sketchCurves.count)
    # ---- 2. TE round on the continuous TE flat (one face around the loop) ----
    c.te_round('tail_loop', lambda f: ext(f.boundingBox)[1] < 1.5 and f.boundingBox.minPoint.y*10 > 1050 and (ext(f.boundingBox)[0] > 1.5 or ext(f.boundingBox)[2] > 1.5), P['TE_R'], 'loop')
    # ---- 3. rotate the loop -INC deg about the x axis through (Y_PATH, Z_STAB): stab LE up, fins lean 1 deg ----
    col = adsk.core.ObjectCollection.create(); col.add(c.body('tail_loop'))
    mi = feats.moveFeatures.createInput2(col); mi.defineAsFreeMove(RM); feats.moveFeatures.add(mi).name = 'loop4_incidence'
    print('rotated:', bbs(c.body('tail_loop')))
    # ---- 4. boom saddles: extrude both root faces 9 mm outward (down), then cut the Ø18.3 tubes ----
    loop = c.body('tail_loop')
    roots = [f for f in loop.faces if f.geometry.objectType.split('::')[-1] == 'Plane' and f.boundingBox.maxPoint.z*10 < 12.0 and f.boundingBox.minPoint.z*10 > 6.0 and ext(f.boundingBox)[1] > 90]
    print('root faces:', len(roots))
    if len(roots) != 2: raise RuntimeError('expected 2 root faces')
    for f in roots:
        ei = feats.extrudeFeatures.createInput(f, JOIN); ei.setDistanceExtent(False, V(P['ZR'] - P['BOOMZ'] + 0.5)); ei.participantBodies = [c.body('tail_loop')]
        feats.extrudeFeatures.add(ei)
    cand = [b for b in c.comp.bRepBodies if b.isVisible and b.boundingBox.maxPoint.z*10 > 250 and ext(b.boundingBox)[0] > 800]
    if len(cand) != 1: raise RuntimeError('loop ambiguous after extrude: %s' % [b.name for b in cand])
    if cand[0].name.split(' (')[0] != 'tail_loop': cand[0].name = 'tail_loop'
    for s in (1, -1):
        c.combine('tail_loop', [c.tmpbody(c.tmp.createCylinderOrCone(Pt(s*X, 880.0, P['BOOMZ']), (P['BW'] + 0.3)/20.0, Pt(s*X, 1085.0, P['BOOMZ']), (P['BW'] + 0.3)/20.0), 'tmp_tube')], CUT)
    print('saddled:', bbs(c.body('tail_loop')))
    # ---- 5. spars: stab Ø5 on the pivot line x +-350; fin Ø5 at 12 % chord z 12..190 (rotated with the fin) ----
    SB, SR = P['SPAR_BORE_R'], P['SPAR_R']
    c.combine('tail_loop', [c.tmpbody(c.cyl((-P['SSX'], yp, ZS), (P['SSX'], yp, ZS), SB), 'tmp_bore')], CUT)
    c.tmpbody(c.cyl((-P['SSX'], yp, ZS), (P['SSX'], yp, ZS), SR), 'spar_hstab_5mm')
    fy, fz0, fz1 = P['FIN_SPAR']
    for s, tag in ((1, 'R'), (-1, 'L')):
        c.combine('tail_loop', [c.tmpbody(rcyl((s*X, fy, fz0), (s*X, fy, fz1), SB), 'tmp_bore')], CUT)
        c.tmpbody(rcyl((s*X, fy, fz0), (s*X, fy, fz1), SR), 'spar_fin_5mm_' + tag)
    # ---- 6. servo pockets: rudder servo in each fin root (inboard hatch), elevator servos inside the stab (lower hatch) ----
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*X; xi = x - s*10.0; ry, rz = P['RSY'], P['RSZ']
        c.combine('tail_loop', [c.tmpbody(rbox(xi, ry, rz, P['SVW'] + P['CLR'] + 20.0, P['SVL'] + P['CLR'], P['SVH'] + P['CLR']), 'tmp_pocket')], CUT)
        c.combine('tail_loop', [c.tmpbody(rbox(x, ry + 6.0, rz + P['SVH']/2 + 3.0, 4.0, 24.0, 6.0), 'tmp_slot')], CUT)
        c.combine('tail_loop', [c.tmpbody(rcyl((x, ry + 12.0, P['RCHZ']), (x, P['HINGE'] - 4.0, P['RCHZ']), 1.6), 'tmp_channel')], CUT)
        c.combine('tail_loop', [c.tmpbody(rbox(x + s*4.0, P['HINGE'] - 8.0, P['RCHZ'], 8.0, 12.0, 8.0), 'tmp_notch')], CUT)
        ex, ey = s*P['ESX'], P['ESY']
        c.combine('tail_loop', [c.tmpbody(rbox(ex, ey, ZS, P['SVH'] + P['CLR'], P['SVL'] + P['CLR'], P['SVW'] + P['CLR']), 'tmp_pocket')], CUT)
        c.combine('tail_loop', [c.tmpbody(rbox(ex, ey, ZS - (P['SVW'] + P['CLR'])/2 - 9.5, P['SVH'] + P['CLR'], P['SVL'] + P['CLR'], 21.0), 'tmp_hatch')], CUT)
    print('tail_loop final:', bbs(c.body('tail_loop')))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S3 = V2.COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if not c.has('tail_loop') or c.has('elevator_R'): print('ABORT: state'); return
    th = math.radians(-P['INC']); piv = Pt(0.0, P['YP'], P['ZS'])
    RM = adsk.core.Matrix3D.create(); RM.setToRotation(th, adsk.core.Vector3D.create(1, 0, 0), piv)
    def rp(x, y, z):
        dy, dz = y - P['YP'], z - P['ZS']; ct, st = math.cos(th), math.sin(th)
        return (x, P['YP'] + dy*ct - dz*st, P['ZS'] + dy*st + dz*ct)
    def rot(shape): c.tmp.transform(shape, RM); return shape
    def rcyl(p0, p1, r): return c.cyl(rp(*p0), rp(*p1), r)
    def rbox(*a, **k): return rot(c.box(*a, **k))
    YH, ZH, X = P['HINGE'], P['ZS'], P['FINX']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x0, x1 = sorted((s*P['EX0'], s*P['EX1'])); xc = 0.5*(x0 + x1)
        keep = c.tmpbody(rbox(xc, YH + 40.0, ZH, x1 - x0, 80.0, 60.0), 'elevator_' + tag)
        c.combine(keep, [c.body('tail_loop')], INTER, keep=True)
        xr0, xr1 = x0 - P['GAP'], x1 + P['GAP']
        c.combine('tail_loop', [c.tmpbody(rbox(0.5*(xr0 + xr1), YH + 40.0, ZH, xr1 - xr0, 80.0, 60.0), 'tmp_remove')], CUT)
        c.combine('elevator_' + tag, [c.tmpbody(rcyl((x0, YH, ZH), (x1, YH, ZH), P['RE']), 'tmp_round')], JOIN)
        c.combine('elevator_' + tag, [c.tmpbody(rbox(xc, YH + P['CAP_L']/2, ZH + P['RE'] + 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap'), c.tmpbody(rbox(xc, YH + P['CAP_L']/2, ZH - P['RE'] - 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap')], CUT)
        c.combine('tail_loop', [c.tmpbody(rcyl((xr0, YH, ZH), (xr1, YH, ZH), P['RECE']), 'tmp_recess')], CUT)
    xe = P['EX1'] + 5.0
    c.combine('tail_loop', [c.tmpbody(rcyl((-xe, YH, ZH), (xe, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    for tag in ('R', 'L'): c.combine('elevator_' + tag, [c.tmpbody(rcyl((-xe, YH, ZH), (xe, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    c.tmpbody(rcyl((-xe, YH, ZH), (xe, YH, ZH), P['ROD_R']), 'hinge_rod_elevator')
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*X; z0, z1 = P['RZ0'], P['RZ1']; zc = 0.5*(z0 + z1)
        keep = c.tmpbody(rbox(x, YH + 40.0, zc, 40.0, 80.0, z1 - z0), 'rudder_' + tag)
        c.combine(keep, [c.body('tail_loop')], INTER, keep=True)
        zr0, zr1 = z0 - P['GAP'], z1 + P['GAP']
        c.combine('tail_loop', [c.tmpbody(rbox(x, YH + 40.0, 0.5*(zr0 + zr1), 40.0, 80.0, zr1 - zr0), 'tmp_remove')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(rcyl((x, YH, z0), (x, YH, z1), P['RF']), 'tmp_round')], JOIN)
        c.combine('rudder_' + tag, [c.tmpbody(rbox(x + P['RF'] + 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap'), c.tmpbody(rbox(x - P['RF'] - 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap')], CUT)
        c.combine('tail_loop', [c.tmpbody(rcyl((x, YH, zr0), (x, YH, zr1), P['RECF']), 'tmp_recess')], CUT)
        c.combine('tail_loop', [c.tmpbody(rcyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(rcyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.tmpbody(rcyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['ROD_R']), 'hinge_rod_rudder_' + tag)
    for n in ('tail_loop', 'elevator_R', 'rudder_R', 'hinge_rod_elevator', 'hinge_rod_rudder_R'): print('%-18s %s' % (n, bbs(c.body(n))))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S4 = V2.COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if 'elevator_R' in c.occs or not c.has('elevator_R'): print('ABORT: state'); return
    th = math.radians(-P['INC']); piv = Pt(0.0, P['YP'], P['ZS'])
    RM = adsk.core.Matrix3D.create(); RM.setToRotation(th, adsk.core.Vector3D.create(1, 0, 0), piv)
    def rp(x, y, z):
        dy, dz = y - P['YP'], z - P['ZS']; ct, st = math.cos(th), math.sin(th)
        return (x, P['YP'] + dy*ct - dz*st, P['ZS'] + dy*st + dz*ct)
    def rot(shape): c.tmp.transform(shape, RM); return shape
    def rcyl(p0, p1, r): return c.cyl(rp(*p0), rp(*p1), r)
    def rbox(*a, **k): return rot(c.box(*a, **k))
    X, ZS = P['FINX'], P['ZS']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*X; ry, rz = P['RSY'], P['RSZ']
        c.tmpbody(rbox(x, ry, rz, P['SVW'], P['SVL'], P['SVH']), 'servo_5g_rud_' + tag)
        c.tmpbody(rbox(x, ry + 6.0, rz + P['SVH']/2 + 1.5, 1.2, 14.0, 2.5), 'servo_arm_rud_' + tag)
        c.tmpbody(rcyl((x, ry + 12.0, P['RCHZ']), (x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z']), 0.6), 'pushrod_rud_' + tag)
        ex, ey = s*P['ESX'], P['ESY']
        c.tmpbody(rbox(ex, ey, ZS, P['SVH'], P['SVL'], P['SVW']), 'servo_5g_elev_' + tag)
        ax = ex + s*(P['SVH']/2 + 0.8)
        c.tmpbody(rbox(ax, ey + 6.0, ZS - 5.0, 1.2, 2.5, 14.0), 'servo_arm_elev_' + tag)
        c.tmpbody(rcyl((ax, ey + 6.0, ZS - 11.0), (s*P['EH']['x'], P['EH']['y'], P['EH']['z']), 0.6), 'pushrod_elev_' + tag)
        c.tmpbody(rbox(s*P['EH']['x'], P['EH']['y'], P['EH']['z'] + 3.0, 2.0, 12.0, 10.0), 'horn_elev_' + tag)
        c.tmpbody(rbox(x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z'], 12.0, 12.0, 2.0), 'horn_rud_' + tag)
    def rod_face(name):
        for f in c.body(name).faces:
            if f.geometry.objectType.split('::')[-1] == 'Cylinder': return f
        raise RuntimeError('rod %s has no cylinder face' % name)
    def joint(occA, rodname, jname):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(rod_face(rodname), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        ji = root.asBuiltJoints.createInput(occA, c.occ, geo); ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(ji); j.name = jname
        m = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        m.rotationLimits.isMinimumValueEnabled = True; m.rotationLimits.minimumValue = -math.radians(25)
        m.rotationLimits.isMaximumValueEnabled = True; m.rotationLimits.maximumValue = math.radians(25)
    for tag in ('R', 'L'):
        occE = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); occE.component.name = 'elevator_' + tag
        c.body('elevator_' + tag).moveToComponent(occE); c.body('horn_elev_' + tag).moveToComponent(occE)
        joint(occE, 'hinge_rod_elevator', 'hinge_elevator_' + tag)
        occR = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); occR.component.name = 'rudder_' + tag
        c.body('rudder_' + tag).moveToComponent(occR); c.body('horn_rud_' + tag).moveToComponent(occR)
        joint(occR, 'hinge_rod_rudder_' + tag, 'hinge_rudder_' + tag)
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('components', root.occurrences.count, '| joints', root.asBuiltJoints.count, '| bodies', n_all, '| timeline', c.des.timeline.count)
'''


def main():
    poles, knots = profile_poles()
    t_h = naca_t((HINGE - LE) / CHORD) * CHORD; r_h = t_h / 2 - LE_MARGIN
    t_max = naca_t(0.30) * CHORD
    def t_at(y): return naca_t(max(1e-4, min(0.999, (y - LE) / CHORD))) * CHORD
    rs_t = min(t_at(RUD_SV["y"] - (SVL + CLR) / 2), t_at(RUD_SV["y"] + (SVL + CLR) / 2)); es_t = min(t_at(ELEV_SV["y"] - (SVL + CLR) / 2), t_at(ELEV_SV["y"] + (SVL + CLR) / 2))
    print("loop: NACA0014 c%.0f, t_max %.1f, hinge t %.2f -> r %.2f; corner R%.0f; stab straight x +-%.0f, fin straight z %.1f..%.0f" % (CHORD, t_max, t_h, r_h, R_CORNER, FIN_X - R_CORNER, Z_ROOT, Z_STAB - R_CORNER))
    print("servo fit: rudder servo pocket min thickness %.2f (need %.2f) | elevator servo (in stab) min thickness %.2f (need %.2f)" % (rs_t, SVW + CLR + 2.0, es_t, SVW + CLR + 2.0))
    assert rs_t >= SVW + CLR + 2.0 and es_t >= SVW + CLR + 2.0
    t_fs = t_at(FIN_SPAR[0]); print("fin spar at Y %.1f: thickness %.2f, wall %.2f" % (FIN_SPAR[0], t_fs, (t_fs - SPAR_D - SPAR_CLR) / 2))
    l_t = Y_PATH - 426.0; S_stab = CHORD * 2 * FIN_X; S_fin = CHORD * (Z_STAB - Z_ROOT)
    print("areas: stab %.0f mm2, fin %.0f -> V_H %.3f, V_V %.3f; elevator span %.0f of %.0f" % (S_stab, S_fin, S_stab * l_t / (0.4e6 * 200.0), 2 * S_fin * l_t / (0.4e6 * 2000.0), 2 * (ELEV_X1 - ELEV_X0), 2 * FIN_X))
    P2 = dict(INC=INC, YP=Y_PATH, ZS=Z_STAB, ZR=Z_ROOT, FINX=FIN_X, R=R_CORNER, TE_R=TE_R, BOOMZ=BOOM_Z, BW=BOOM_W, SPAR_BORE_R=(SPAR_D + SPAR_CLR) / 2, SPAR_R=SPAR_D / 2,
              SSX=STAB_SPAR_X, FIN_SPAR=FIN_SPAR, RSY=RUD_SV["y"], RSZ=RUD_SV["z"], RCHZ=RUD_CH_Z, HINGE=HINGE, ESX=ELEV_SV["x"], ESY=ELEV_SV["y"], SVL=SVL, SVW=SVW, SVH=SVH, CLR=CLR)
    P3 = dict(INC=INC, YP=Y_PATH, ZS=Z_STAB, FINX=FIN_X, HINGE=HINGE, EX0=ELEV_X0, EX1=ELEV_X1, RE=r_h, RECE=r_h + GAP, GAP=GAP, RZ0=RUD_Z0, RZ1=RUD_Z1, RF=r_h, RECF=r_h + GAP,
              RODZ0=RODZ0, RODZ1=RODZ1, ROD_R=ROD_D / 2, BORE_R=(ROD_D + ROD_CLR) / 2, CAP_L=8.0)
    P4 = dict(INC=INC, YP=Y_PATH, ZS=Z_STAB, FINX=FIN_X, RSY=RUD_SV["y"], RSZ=RUD_SV["z"], RCHZ=RUD_CH_Z, ESX=ELEV_SV["x"], ESY=ELEV_SV["y"], SVL=SVL, SVW=SVW, SVH=SVH, EH=ELEV_HORN, RH=RUD_HORN)
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    poles_lit = "[\n" + ",\n".join("(%.5f, %.5f, %.5f)" % tuple(p) for p in poles) + "\n]"
    knots_lit = "[\n" + ",\n".join("%.9f" % t for t in knots) + "\n]"
    (out / "fz_tail4_s1.py").write_text(S1, encoding="utf-8")
    (out / "fz_tail4_s2.py").write_text(S2.replace("__POLES__", poles_lit).replace("__KNOTS__", knots_lit).replace("__P__", repr(P2)), encoding="utf-8")
    (out / "fz_tail4_s3.py").write_text(S3.replace("__P__", repr(P3)), encoding="utf-8")
    (out / "fz_tail4_s4.py").write_text(S4.replace("__P__", repr(P4)), encoding="utf-8")
    for f in sorted(out.glob("fz_tail4_s*.py")): print("wrote", f.name, "longest line", max(len(l) for l in f.read_text(encoding="utf-8").splitlines()))


if __name__ == "__main__":
    main()
