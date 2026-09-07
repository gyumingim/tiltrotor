# -*- coding: utf-8 -*-
"""Tail v2 for the recon quadplane (Fusion v33 -> v34..v38): commercial-style Pi-tail replacing the v13-v18 placeholder tail.

What changes (all measured problems of the old tail): fins with a straight swept LE (root 120 at the boom, 75.5 under the
stab, ventral 35 mm) and rounded bottom-LE corner, NACA 0012 with a 2.5 mm rounded TE; stab NACA 0012 100/79.3 x 880 with
tips overhanging the fins 15 mm and rounded LE-tip corners, +1 deg incidence; fins end flush inside a pocket in the stab's
lower surface (no caps poking through the stab); one streamlined boom-end pod per fin (superellipse loft, 30 x 52 max,
Y 893..1088) holding both servos; elevators/rudders with half-round hinges on Ø3 rods; Ø5 spars; stale placeholders gone.

Frame: Fusion document frame, Y aft, x span, z up, mm. Writes outputs/fusion/fz_tail2_s1..s5.py (one transaction each):
  s1 retire the old tail (rename old6_*, hide; delete tail joints and elevator/rudder occurrences)
  s2 stab + fins (lofts, corner cuts, TE rounds, fin top trim, stab pocket, spar bores + spars)
  s3 boom-end pods (loft, boom bore, join into the fins, servo pockets, pushrod channel)
  s4 elevators + rudders (intersection copies aft of the hinge axis, side gaps, half-round LE r about the axis, shoulder caps
     (thickness 2r for 8 mm aft of the axis so the corners clear the recess at +-25 deg), recess r+0.5 in the fixed part, hinge bores + rods)
  s5 components + revolute joints, servo/horn/pushrod placeholders
"""
import math, sys
from pathlib import Path
import numpy as np
from scipy.interpolate import make_interp_spline
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402

# ---------------- design values ----------------
TE, HINGE = 1058.5, 1028.5
TC, TE_H = 0.12, 2.5                        # NACA 0012, trailing edge opened to 2.5 mm (rounded R 1.15 -> 0.2 mm flat)
TE_R = 1.15
# stab
STAB_LE0, STAB_LE_SLOPE, STAB_XT = 958.5, 20.0 / 425.0, 440.0     # LE(x) = 958.5 + 20/425 |x|; tips at +-440 (fins at 420)
SPAR_Y, SPAR_Z, CHORD_Z, INC = 1002.5, 262.0, 261.5, 1.0            # chord line through (1002.5, 261.5), LE up 1 deg
STAB_TIP_R = 25.0                                                   # planform corner radius at the LE-tip corner
# fins
FIN_X, FIN_ZB, FIN_ZT_LOFT, FIN_ZT = 420.0, -35.0, 263.0, 259.0     # loft to 263, trimmed by the 1 deg plane through (1002.5, 259)
FIN_LE_B, FIN_LE_T = 932.5, 983.0                                   # LE at z -35 and at z 259 (straight line, sweep 9.7 deg)
FIN_CORNER_R = 20.0
FIN_SPAR_Z0, FIN_SPAR_Z1 = 26.0, 253.0
ROD_D, ROD_CLR, GAP, LE_MARGIN = 3.0, 0.2, 0.5, 0.3
SPAR_D, SPAR_CLR = 5.0, 0.3
# pods (superellipse n 2.5): (Y, width, height, z centre)
POD = [(893.0, 19.0, 17.0, 0.3), (915.0, 24.0, 30.0, 4.0), (940.0, 28.0, 46.0, 7.5), (965.0, 30.0, 52.0, 10.0), (990.0, 30.0, 52.0, 10.0),
       (1015.0, 29.0, 46.0, 8.0), (1040.0, 28.0, 36.0, 3.0), (1060.0, 24.0, 26.0, 0.3), (1075.0, 14.0, 15.0, 0.3)]
POD_END = (1088.0, 0.3)
POD_N = 2.5
BOOM_Z, BOOM_W, BOOM_H, BOOM_CLR = 0.3, 18.0, 18.0, 0.3      # 18x16 = OD 18 square tube (ID 16)
BOOM_Y0, BOOM_Y1 = 880.0, 1021.0
# controls
ELEV_X0, ELEV_X1 = 10.5, 415.5
RUD_Z0, RUD_Z1 = 32.0, 244.0                  # top below the elevator TE at full down (245.2)
# servos (9 g class: 22.5 long, 12.2 wide, 22.7 tall to the shaft face), 0.5 clearance
SVL, SVW, SVH, CLR = 22.5, 12.2, 22.7, 0.5
ELEV_SV = dict(y=975.5, z=BOOM_Z + BOOM_H / 2 + BOOM_CLR + 1.5 + (SVL + CLR) / 2)   # standing on the boom, shaft +Y
CH_Y = ELEV_SV["y"] + (SVH + CLR) / 2 + 2.4                                        # 989.5: arm plane / vertical channel
RUD_SV = dict(y=1042.25, z=BOOM_Z)                                                 # behind the boom end, shaft along x
ELEV_HORN = dict(x=409.0, y=1036.0, z=254.0)
RUD_HORN = dict(dx=7.0, y=1036.0, z=36.0)


def naca_t(x):  # thickness / chord of the closed NACA 0012 at x/c
    return 2 * 5 * TC * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4)


BASE = np.array(resolve("naca0012").coordinates, dtype=float)      # Selig order: TE upper -> LE -> TE lower, 399 pts
_step = max(1, len(BASE) // 80)
_idx = sorted(set(list(range(0, len(BASE), _step)) + [len(BASE) - 1, int(np.argmin(BASE[:, 0]))]))


def section(chord):
    """unit-chord points with the TE opened to TE_H mm, thinned to ~80 points (same indices for every section)."""
    c = open_trailing_edge(BASE, TE_H / chord)
    return c[_idx]


def bspline(pts):
    d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]; u = d / d[-1]
    spl = make_interp_spline(u, pts, k=3)
    return spl.c, list(spl.t)


def stab_section(x):
    """3D poles (x, Y, z) of the stab section at span station x: chord line through (SPAR_Y, CHORD_Z), LE up INC."""
    le = STAB_LE0 + STAB_LE_SLOPE * abs(x); c = TE - le
    pts = section(c); a = math.radians(INC)
    fp = (SPAR_Y - le) / c
    s = (pts[:, 0] - fp) * c; h = pts[:, 1] * c
    Y = SPAR_Y + s * math.cos(a) + h * math.sin(a)
    Z = CHORD_Z - s * math.sin(a) + h * math.cos(a)
    poles, knots = bspline(np.column_stack([Y, Z]))
    return [(x, float(p[0]), float(p[1])) for p in poles], knots, c, le


def fin_le(z):
    return FIN_LE_B + (z - FIN_ZB) * (FIN_LE_T - FIN_LE_B) / (FIN_ZT - FIN_ZB)


def fin_section(s, z):
    le = fin_le(z); c = TE - le
    pts = section(c)
    Y = le + pts[:, 0] * c; X = s * FIN_X + pts[:, 1] * c
    poles, knots = bspline(np.column_stack([X, Y]))
    return [(float(p[0]), float(p[1]), z) for p in poles], knots, c, le


def corner_cut(P, d1, d2, R):
    """2D: corner point P, unit directions d1, d2 along the two edges; returns (T1, M, T2) of the fillet arc."""
    d1 = np.asarray(d1, float); d1 /= np.linalg.norm(d1); d2 = np.asarray(d2, float); d2 /= np.linalg.norm(d2)
    th = math.acos(max(-1.0, min(1.0, float(d1 @ d2))))
    d = R / math.tan(th / 2); b = d1 + d2; b /= np.linalg.norm(b)
    P = np.asarray(P, float); C = P + b * R / math.sin(th / 2)
    return (P + d * d1).tolist(), (C - b * R).tolist(), (P + d * d2).tolist()


def superellipse(cx, cz, a, b, n=POD_N, k=32):
    out = []
    for i in range(k):
        t = 2 * math.pi * i / k; c, s = math.cos(t), math.sin(t)
        out.append((cx + a * math.copysign(abs(c) ** (2 / n), c), cz + b * math.copysign(abs(s) ** (2 / n), s)))
    return out


def fmt_list(rows, per_row):
    return "[\n" + ",\n".join(per_row(r) for r in rows) + "\n]"


COMMON = r'''import adsk.core, adsk.fusion, math
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f faces %d' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume, b.faces.count)
JOIN, CUT, INTER, NEW = adsk.fusion.FeatureOperations.JoinFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation, adsk.fusion.FeatureOperations.IntersectFeatureOperation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
class Ctx:
    def __init__(self):
        self.app = adsk.core.Application.get(); self.des = adsk.fusion.Design.cast(self.app.activeProduct); self.root = self.des.rootComponent
        self.tmp = adsk.fusion.TemporaryBRepManager.get()
        self.occs = {self.root.occurrences.item(i).component.name: self.root.occurrences.item(i) for i in range(self.root.occurrences.count)}
        self.occ = self.occs['airframe_fixed']; self.comp = self.occ.component; self.feats = self.comp.features
    def body(self, name, comp=None):
        comp = comp or self.comp
        for b in comp.bRepBodies:
            if b.name.split(' (')[0] == name and b.isVisible: return b
        raise RuntimeError('body %s not found' % name)
    def has(self, name, comp=None):
        comp = comp or self.comp
        return any(b.name.split(' (')[0] == name and b.isVisible for b in comp.bRepBodies)
    def plane(self, base, off):
        pin = self.comp.constructionPlanes.createInput(); pin.setByOffset(base, V(off)); return self.comp.constructionPlanes.add(pin)
    def sketch_on(self, base, off, name):
        sk = self.comp.sketches.add(self.plane(base, off)); sk.name = name; return sk
    def nurbs(self, sk, poles3d, knots):
        cps = [sk.modelToSketchSpace(Pt(*p)) for p in poles3d]
        spl = sk.sketchCurves.sketchFittedSplines.addByNurbsCurve(adsk.core.NurbsCurve3D.createNonRational(cps, 3, knots, False))
        sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, spl.startSketchPoint)     # flat TE closes the loop
        return spl
    def biggest(self, sk):
        return max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    def loft(self, profiles, name, endpoint=None):
        li = self.feats.loftFeatures.createInput(NEW)
        for p in profiles: li.loftSections.add(p)
        if endpoint is not None: li.loftSections.add(endpoint)
        li.isSolid = True
        lf = self.feats.loftFeatures.add(li); b = lf.bodies.item(0); b.name = name; return b
    def combine(self, target, tools, op, keep=False):
        if isinstance(target, str): target = self.body(target)
        col = adsk.core.ObjectCollection.create()
        for t in tools: col.add(t if not isinstance(t, str) else self.body(t))
        ci = self.feats.combineFeatures.createInput(target, col); ci.operation = op; ci.isKeepToolBodies = keep
        return self.feats.combineFeatures.add(ci)
    def cyl(self, p0, p1, r): return self.tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    def box(self, cx, cy, cz, lx, ly, lz, ydir=(0, 1, 0), zdir=None):
        yd = adsk.core.Vector3D.create(*ydir); xd = adsk.core.Vector3D.create(1, 0, 0)
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), xd, yd, lx/10.0, ly/10.0, lz/10.0)
        return self.tmp.createBox(obb)
    def tmpbody(self, shape, name):
        bf = self.feats.baseFeatures.add(); bf.startEdit()
        try: b = self.comp.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        out = bf.bodies.item(bf.bodies.count - 1) if bf.bodies.count else None
        if out is None:
            for cand in self.comp.bRepBodies:
                if cand.name == name: out = cand
        if out is None: raise RuntimeError('temp body %s missing' % name)
        return out
    def te_round(self, bname, pick, r, label):
        b = self.body(bname); n_tl = self.des.timeline.count; v0 = b.volume
        faces = [f for f in b.faces if pick(f)]
        col = adsk.core.ObjectCollection.create(); n = 0
        for f in faces:
            for i in range(f.edges.count):
                e = f.edges.item(i)
                if e.length*10 > 20: col.add(e); n += 1
        if n == 0: print(bname, label, 'no TE face found'); return False
        try:
            fi = self.feats.filletFeatures.createInput()
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(col, V(r), True)
            except Exception: fi.addConstantRadiusEdgeSet(col, V(r), True)
            ff = self.feats.filletFeatures.add(fi)
            if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState: raise RuntimeError(ff.errorOrWarningMessage or 'unhealthy')
            ff.name = 'fillet_TE_round_R%.2f_%s' % (r, label)
            print('%s: TE round R%.2f on %d edges (%d faces) -> %d fillet faces, volume %+.2f cm3' % (bname, r, n, len(faces), ff.faces.count, self.body(bname).volume - v0)); return True
        except Exception as ex:
            print('%s: TE round FAILED: %s' % (bname, str(ex).splitlines()[0][:90]))
            while self.des.timeline.count > n_tl:
                try: self.des.timeline.item(self.des.timeline.count - 1).entity.deleteMe()
                except Exception: break
            return False
'''

S1 = COMMON + r'''
OLD_FIXED = ['hstab', 'fin_R', 'fin_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L', 'spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L',
             'servo_pod_R', 'servo_pod_L', 'servo_9g_elev_R', 'servo_9g_elev_L', 'servo_arm_elev_R', 'servo_arm_elev_L', 'servo_9g_rud_R', 'servo_9g_rud_L',
             'servo_arm_rud_R', 'servo_arm_rud_L', 'pushrod_rud_R', 'pushrod_rud_L', 'pushrod_elev_R_vert', 'pushrod_elev_L_vert', 'pushrod_elev_R_link', 'pushrod_elev_L_link']
OLD_ROOT = ['servo_pod_lid_R', 'servo_pod_lid_L']
def run(_context: str):
    c = Ctx(); root = c.root
    if 'elevator_R' not in c.occs or c.has('old6_hstab'): print('ABORT: already retired'); return
    n = 0
    for b in c.comp.bRepBodies:
        base = b.name.split(' (')[0]
        if base in OLD_FIXED and b.isVisible: b.name = 'old6_' + base; b.isVisible = False; n += 1
    for b in root.bRepBodies:
        base = b.name.split(' (')[0]
        if base in OLD_ROOT and b.isVisible: b.name = 'old6_' + base; b.isVisible = False; n += 1
    for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L'):
        for b in c.occs[tag].component.bRepBodies: b.name = 'old6_' + b.name.split(' (')[0]; b.isVisible = False; n += 1
    nj = sum(1 for j in list(root.asBuiltJoints) if j.name in ('hinge_elevator_R', 'hinge_elevator_L', 'hinge_rudder_R', 'hinge_rudder_L') and j.deleteMe())
    no = sum(1 for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L') if c.occs[tag].deleteMe())
    bounced = []
    for b in root.bRepBodies:
        base = b.name.split(' (')[0]
        if base in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L', 'horn_elev_R', 'horn_elev_L', 'horn_rud_R', 'horn_rud_L'): b.name = 'old6_' + base; b.isVisible = False; bounced.append(b.name)
        elif base.startswith('old'): b.isVisible = False
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('hidden %d, joints deleted %d, occurrences deleted %d, bounced %s | bodies %d | joints %d | occ %d | timeline %d' % (n, nj, no, bounced, n_all, root.asBuiltJoints.count, root.occurrences.count, c.des.timeline.count))
'''

S2 = COMMON + r'''
STAB = __STAB__
FINS = __FINS__
STAB_CORNERS = __STAB_CORNERS__
FIN_CORNER = __FIN_CORNER__
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if c.has('hstab') or not any(b.name.startswith('old6_hstab') for b in c.comp.bRepBodies): print('ABORT: state'); return
    # ---- stab: two ruled lofts (0..440 and -440..0.5) joined, tip corner cuts, TE round ----
    profs = {}
    for x, poles, knots in STAB:
        sk = c.sketch_on(c.comp.yZConstructionPlane, x, 'stab_sec_x%+.0f' % x); c.nurbs(sk, poles, knots); profs[x] = c.biggest(sk)
    pick_te = lambda f: ext(f.boundingBox)[0] > 100 and ext(f.boundingBox)[1] < 1.5 and ext(f.boundingBox)[2] < 4.0 and f.boundingBox.minPoint.y*10 > 1050
    stab = c.loft([profs[0.0], profs[P['XT']]], 'hstab'); c.te_round('hstab', pick_te, P['TE_R'], 'hstab_R')
    left = c.loft([profs[-P['XT']], profs[0.5]], 'tmp_stab_L'); c.te_round('tmp_stab_L', pick_te, P['TE_R'], 'hstab_L')
    c.combine('hstab', [left], JOIN)
    print('hstab lofts joined:', bbs(c.body('hstab')))
    sk = c.sketch_on(c.comp.xYConstructionPlane, P['SPAR_Z'], 'stab_tip_corners')
    for (Pc, T1, M, T2) in STAB_CORNERS:
        z = P['SPAR_Z']
        pc, t1, m, t2 = (sk.modelToSketchSpace(Pt(q[0], q[1], z)) for q in (Pc, T1, M, T2))
        sk.sketchCurves.sketchLines.addByTwoPoints(pc, t1); sk.sketchCurves.sketchArcs.addByThreePoints(t1, m, t2); sk.sketchCurves.sketchLines.addByTwoPoints(t2, pc)
    col = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count): col.add(sk.profiles.item(i))
    ei = feats.extrudeFeatures.createInput(col, CUT); ei.setSymmetricExtent(V(40.0), True)
    pb = adsk.core.ObjectCollection.create(); pb.add(c.body('hstab')); ei.participantBodies = [c.body('hstab')]
    feats.extrudeFeatures.add(ei).name = 'stab_tip_corner_cut'
    print('hstab after tip corners:', bbs(c.body('hstab')))
    # ---- fins: ruled loft root(z -35) -> tip(z 263), bottom-LE corner cut, 1 deg top trim, TE round ----
    for tag, secs in FINS:
        pr = []
        for z, poles, knots in secs:
            sk = c.sketch_on(c.comp.xYConstructionPlane, z, 'fin_%s_sec_z%+.0f' % (tag, z)); c.nurbs(sk, poles, knots); pr.append(c.biggest(sk))
        c.loft(pr, 'fin_' + tag)
        print('fin_%s loft:' % tag, bbs(c.body('fin_' + tag)))
        c.te_round('fin_' + tag, lambda f: ext(f.boundingBox)[2] > 100 and ext(f.boundingBox)[1] < 1.5 and ext(f.boundingBox)[0] < 4.0 and f.boundingBox.minPoint.y*10 > 1050, P['TE_R'], 'fin_' + tag)
    sk = c.sketch_on(c.comp.yZConstructionPlane, 0.0, 'fin_bottom_corner')
    Pc, T1, M, T2 = FIN_CORNER
    pc, t1, m, t2 = (sk.modelToSketchSpace(Pt(0.0, q[0], q[1])) for q in (Pc, T1, M, T2))
    sk.sketchCurves.sketchLines.addByTwoPoints(pc, t1); sk.sketchCurves.sketchArcs.addByThreePoints(t1, m, t2); sk.sketchCurves.sketchLines.addByTwoPoints(t2, pc)
    col = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count): col.add(sk.profiles.item(i))
    print('fin corner sketch profiles:', sk.profiles.count)
    ei = feats.extrudeFeatures.createInput(col, CUT); ei.setSymmetricExtent(V(900.0), True); ei.participantBodies = [c.body('fin_R'), c.body('fin_L')]
    feats.extrudeFeatures.add(ei).name = 'fin_bottom_corner_cut'
    a = math.radians(P['INC']); yd = (0.0, math.cos(a), -math.sin(a))
    for s, tag in ((1, 'R'), (-1, 'L')):
        slab = c.box(s*P['FINX'], P['SPAR_Y'], P['FIN_ZT'] + 20.0, 80.0, 400.0, 40.0, ydir=yd)
        c.combine('fin_' + tag, [c.tmpbody(slab, 'tmp_top_trim')], CUT)
        print('fin_%s trimmed:' % tag, bbs(c.body('fin_' + tag)))
    # ---- stab pocket: the fin tops sit inside the stab's lower surface ----
    v0 = c.body('hstab').volume
    c.combine('hstab', [c.body('fin_R'), c.body('fin_L')], CUT, keep=True)
    print('stab pocket cut: volume %+.2f cm3' % (c.body('hstab').volume - v0))
    # ---- structural carbon: Ø5 stab spar (blind, x +-425) and Ø5 fin spars ----
    SY, SZ, R = P['SPAR_Y'], P['SPAR_Z'], P['SPAR_BORE_R']
    c.combine('hstab', [c.tmpbody(c.cyl((-425.0, SY, SZ), (425.0, SY, SZ), R), 'tmp_bore')], CUT)
    c.tmpbody(c.cyl((-425.0, SY, SZ), (425.0, SY, SZ), P['SPAR_R']), 'spar_hstab_5mm')
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, SY, P['FZ0']), (x, SY, P['FZ1']), R), 'tmp_bore')], CUT)
        c.tmpbody(c.cyl((x, SY, P['FZ0']), (x, SY, P['FZ1']), P['SPAR_R']), 'spar_fin_5mm_' + tag)
    for n in ('hstab', 'fin_R', 'fin_L', 'spar_hstab_5mm', 'spar_fin_5mm_R'): print('%-16s %s' % (n, bbs(c.body(n))))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S3 = COMMON + r'''
PODS = __PODS__
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if not c.has('fin_R') or c.has('pod_R') or c.has('servo_9g_elev_R'): print('ABORT: state'); return
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; xo = x + s*10.0
        profs = []
        for (y, pts) in PODS:
            sk = c.sketch_on(c.comp.xZConstructionPlane, y, 'pod_%s_Y%.0f' % (tag, y))
            col = adsk.core.ObjectCollection.create()
            for (px, pz) in pts: col.add(sk.modelToSketchSpace(Pt(x + s*px, y, pz)))
            sk.sketchCurves.sketchFittedSplines.add(col).isClosed = True
            profs.append(c.biggest(sk))
        ske = c.sketch_on(c.comp.xZConstructionPlane, P['END_Y'], 'pod_%s_end' % tag)
        endpt = ske.sketchPoints.add(ske.modelToSketchSpace(Pt(x, P['END_Y'], P['END_Z'])))
        pod = c.loft(profs, 'pod_' + tag, endpoint=endpt)
        print('pod_%s loft:' % tag, bbs(pod))
        fv = c.body('fin_' + tag).volume
        c.combine('fin_' + tag, [pod], JOIN)
        print('fin_%s + pod: %.1f -> %.1f cm3' % (tag, fv, c.body('fin_' + tag).volume))
        # boom bore (rectangular 18.3 x 16.3) through pod + fin root
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, 0.5*(P['BY0'] + P['BY1']), P['BOOMZ'], P['BW'], P['BY1'] - P['BY0'], P['BH']), 'tmp_bore')], CUT)
        # elevator servo pocket (standing on the boom, shaft +Y), open outboard; arm slot; vertical channel + inboard exit notch
        ey, ez = P['ESY'], P['ESZ']
        c.combine('fin_' + tag, [c.tmpbody(c.box(xo, ey, ez, P['SVW'] + P['CLR'] + 20.0, P['SVH'] + P['CLR'], P['SVL'] + P['CLR']), 'tmp_pocket')], CUT)
        ay = P['CHY']
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, ay, ez + 6.0, 5.0, 6.0, 28.0), 'tmp_slot')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, ay, ez + 8.0), (x, ay, P['CH_Z1']), 1.6), 'tmp_channel')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.box(x - s*4.0, ay + 8.0, P['CH_Z1'] - 5.0, 8.0, 20.0, 10.0), 'tmp_notch')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, P['SPAR_Y'], 20.0), (x, P['SPAR_Y'], P['FZ1']), P['SPAR_BORE_R']), 'tmp_bore')], CUT)   # fin spar bore again: the pod filled it
        # rudder servo pocket behind the boom end (shaft along x, arm up through an outboard wall slot)
        ry, rz = P['RSY'], P['RSZ']
        c.combine('fin_' + tag, [c.tmpbody(c.box(xo, ry, rz, P['SVH'] + P['CLR'] + 20.0, P['SVL'] + P['CLR'], P['SVW'] + P['CLR']), 'tmp_pocket')], CUT)
        ax = x + s*(P['SVH']/2 + 1.0)
        c.combine('fin_' + tag, [c.tmpbody(c.box(ax + s*2.0, ry, rz + 12.0, 8.0, 6.0, 28.0), 'tmp_slot')], CUT)
        print('fin_%s final:' % tag, bbs(c.body('fin_' + tag)))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S4 = COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if not c.has('hstab') or c.has('elevator_R') or not c.has('pod_R') is False and False: pass
    if not c.has('hstab') or c.has('elevator_R'): print('ABORT: state'); return
    YH, ZH = P['HINGE'], P['ZH']
    # ---- elevators: intersection copies of the stab aft of the split plane, gaps by a wider removal box ----
    for s, tag in ((1, 'R'), (-1, 'L')):
        x0, x1 = sorted((s*P['EX0'], s*P['EX1']))
        keep = c.tmpbody(c.box(0.5*(x0 + x1), P['SPLIT_E'] + 40.0, ZH, x1 - x0, 80.0, 60.0), 'elevator_' + tag)
        c.combine(keep, [c.body('hstab')], INTER, keep=True)
        xr0, xr1 = x0 - P['GAP'], x1 + P['GAP']
        c.combine('hstab', [c.tmpbody(c.box(0.5*(xr0 + xr1), P['SPLIT_E'] + 40.0, ZH, xr1 - xr0, 80.0, 60.0), 'tmp_remove')], CUT)
        c.combine('elevator_' + tag, [c.tmpbody(c.cyl((x0, YH, ZH), (x1, YH, ZH), P['RE']), 'tmp_round')], JOIN)
        xc = 0.5*(x0 + x1)
        c.combine('elevator_' + tag, [c.tmpbody(c.box(xc, YH + P['CAP_L']/2, ZH + P['RE'] + 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap'), c.tmpbody(c.box(xc, YH + P['CAP_L']/2, ZH - P['RE'] - 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap')], CUT)   # shoulders: thickness 2r for CAP_L aft of the axis
        c.combine('hstab', [c.tmpbody(c.cyl((xr0, YH, ZH), (xr1, YH, ZH), P['RECE']), 'tmp_recess')], CUT)
    c.combine('hstab', [c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    for tag in ('R', 'L'): c.combine('elevator_' + tag, [c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['ROD_R']), 'hinge_rod_elevator')
    # ---- rudders: same trick on each fin (vertical hinge at x +-420) ----
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; z0, z1 = P['RZ0'], P['RZ1']
        keep = c.tmpbody(c.box(x, P['SPLIT_R'] + 40.0, 0.5*(z0 + z1), 40.0, 80.0, z1 - z0), 'rudder_' + tag)
        c.combine(keep, [c.body('fin_' + tag)], INTER, keep=True)
        zr0, zr1 = z0 - P['GAP'], z1 + P['GAP']
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, P['SPLIT_R'] + 40.0, 0.5*(zr0 + zr1), 40.0, 80.0, zr1 - zr0), 'tmp_remove')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(c.cyl((x, YH, z0), (x, YH, z1), P['RF']), 'tmp_round')], JOIN)
        zc = 0.5*(z0 + z1)
        c.combine('rudder_' + tag, [c.tmpbody(c.box(x + P['RF'] + 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap'), c.tmpbody(c.box(x - P['RF'] - 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, YH, zr0), (x, YH, zr1), P['RECF']), 'tmp_recess')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['ROD_R']), 'hinge_rod_rudder_' + tag)
    for n in ('hstab', 'elevator_R', 'elevator_L', 'fin_R', 'rudder_R', 'rudder_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R'): print('%-18s %s' % (n, bbs(c.body(n))))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S5 = COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if 'elevator_R' in c.occs or not c.has('elevator_R'): print('ABORT: state'); return
    # ---- placeholders in airframe_fixed: servos, arms, pushrods ----
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; ey, ez, ay = P['ESY'], P['ESZ'], P['CHY']
        c.tmpbody(c.box(x, ey, ez, P['SVW'], P['SVH'], P['SVL']), 'servo_9g_elev_' + tag)
        c.tmpbody(c.box(x, ay, ez + 4.0, 1.5, 3.0, 16.0), 'servo_arm_elev_' + tag)
        c.tmpbody(c.cyl((x, ay, ez + 12.0), (x, ay, P['CH_Z1'] - 2.0), 0.6), 'pushrod_elev_%s_vert' % tag)
        hx = s*P['EH']['x']
        c.tmpbody(c.cyl((x, ay, P['CH_Z1'] - 2.0), (hx, P['EH']['y'], P['EH']['z'] - 5.0), 0.6), 'pushrod_elev_%s_link' % tag)
        ry, rz = P['RSY'], P['RSZ']
        c.tmpbody(c.box(x, ry, rz, P['SVH'], P['SVL'], P['SVW']), 'servo_9g_rud_' + tag)
        ax = x + s*(P['SVH']/2 + 1.0)
        c.tmpbody(c.box(ax, ry, rz + 8.0, 1.5, 3.0, 16.0), 'servo_arm_rud_' + tag)
        c.tmpbody(c.cyl((ax, ry, rz + 16.0), (x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z']), 0.6), 'pushrod_rud_' + tag)
    # ---- horns (move with the surfaces) ----
    horns = {}
    for s, tag in ((1, 'R'), (-1, 'L')):
        hx = s*P['EH']['x']
        horns['horn_elev_' + tag] = c.tmpbody(c.box(hx, P['EH']['y'], P['EH']['z'], 2.0, 12.0, 10.0), 'horn_elev_' + tag)
        x = s*P['FINX']
        horns['horn_rud_' + tag] = c.tmpbody(c.box(x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z'], 12.0, 12.0, 2.0), 'horn_rud_' + tag)
    # ---- components + as-built revolute joints on the rods ----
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
    print('components', root.occurrences.count, '| joints', root.asBuiltJoints.count, [root.asBuiltJoints.item(i).name for i in range(root.asBuiltJoints.count)], '| bodies', n_all, '| timeline', c.des.timeline.count)
'''


def main():
    a = math.radians(INC)
    # --- stab sections and numbers ---
    stab_secs = []
    for x in (-STAB_XT, 0.0, 0.5, STAB_XT):
        poles, knots, chord, le = stab_section(x)
        stab_secs.append((x, poles, knots))
    le_t = STAB_LE0 + STAB_LE_SLOPE * STAB_XT; c_t = TE - le_t
    z_h = CHORD_Z - (HINGE - SPAR_Y) * math.tan(a)
    t_h_root = naca_t((HINGE - STAB_LE0) / 100.0) * 100.0; t_h_tip = naca_t((HINGE - le_t) / c_t) * c_t
    t_sp_tip = naca_t((SPAR_Y - le_t) / c_t) * c_t
    r_e = min(t_h_root, t_h_tip) / 2 - LE_MARGIN
    print("stab: tip chord %.1f (LE %.1f), hinge z %.2f, hinge thickness root %.2f / tip %.2f -> half-round r %.2f; spar wall at tip %.2f mm" % (
        c_t, le_t, z_h, t_h_root, t_h_tip, r_e, (t_sp_tip - SPAR_D - SPAR_CLR) / 2 + 0.0))
    assert (t_sp_tip - SPAR_D - SPAR_CLR) / 2 >= 1.0 - 0.2 * 0, "stab spar wall too thin"
    # planform corner cut at each LE-tip corner (XY plane): corner (x=+-440, Y=le_t); edges: tip line (+Y) and LE line towards the root
    corners = []
    for s in (1, -1):
        Pc = (s * STAB_XT, le_t)
        T1, M, T2 = corner_cut(Pc, (0.0, 1.0), (-s * STAB_XT, STAB_LE0 - le_t), STAB_TIP_R)
        corners.append((list(Pc), T1, M, T2))
    # --- fins ---
    fins = []
    for s, tag in ((1, 'R'), (-1, 'L')):
        secs = []
        for z in (FIN_ZB, FIN_ZT_LOFT):
            poles, knots, chord, le = fin_section(s, z); secs.append((z, poles, knots))
        fins.append((tag, secs))
    c_b, c_top = TE - FIN_LE_B, TE - fin_le(FIN_ZT)
    Pc = (FIN_LE_B, FIN_ZB); T1, M, T2 = corner_cut(Pc, (1.0, 0.0), (FIN_LE_T - FIN_LE_B, FIN_ZT - FIN_ZB), FIN_CORNER_R)
    fin_corner = (list(Pc), T1, M, T2)
    le_h_top = fin_le(FIN_ZT); c_h_top = TE - le_h_top
    t_hf_root = naca_t((HINGE - fin_le(0.0)) / (TE - fin_le(0.0))) * (TE - fin_le(0.0)); t_hf_top = naca_t((HINGE - le_h_top) / c_h_top) * c_h_top
    r_f = min(t_hf_root, t_hf_top) / 2 - LE_MARGIN
    t_spar_top = naca_t((SPAR_Y - le_h_top) / c_h_top) * c_h_top
    print("fins: chord %.1f at z %.0f / %.1f at z 0 / %.1f at z %.0f, LE sweep %.1f deg; hinge thickness %.2f (z0) / %.2f (top) -> r %.2f; spar wall at top %.2f" % (
        c_b, FIN_ZB, TE - fin_le(0.0), c_top, FIN_ZT, math.degrees(math.atan((FIN_LE_T - FIN_LE_B) / (FIN_ZT - FIN_ZB))), t_hf_root, t_hf_top, r_f, (t_spar_top - SPAR_D - SPAR_CLR) / 2))
    area_fin = 0.5 * (TE - fin_le(0.0) + c_top) * FIN_ZT + 0.5 * (c_b + (TE - fin_le(0.0))) * (0 - FIN_ZB)
    area_stab = 0.5 * (100.0 + c_t) * 2 * STAB_XT
    l_t = SPAR_Y - 426.0
    print("areas: fin %.0f mm2 each (above boom %.0f), stab %.0f mm2 -> V_H %.3f, V_V %.3f (CG 426, S 0.4 m2, c 200, b 2000)" % (
        area_fin, 0.5 * (TE - fin_le(0.0) + c_top) * FIN_ZT, area_stab, area_stab * l_t / (0.4e6 * 200.0), 2 * area_fin * l_t / (0.4e6 * 2000.0)))
    pods = [(y, superellipse(0.0, zc, w / 2, h / 2)) for (y, w, h, zc) in POD]
    P2 = dict(XT=STAB_XT, SPAR_Y=SPAR_Y, SPAR_Z=SPAR_Z, TE_R=TE_R, INC=INC, FINX=FIN_X, FIN_ZT=FIN_ZT, SPAR_BORE_R=(SPAR_D + SPAR_CLR) / 2, SPAR_R=SPAR_D / 2, FZ0=FIN_SPAR_Z0, FZ1=FIN_SPAR_Z1)
    P3 = dict(FINX=FIN_X, END_Y=POD_END[0], END_Z=POD_END[1], SPAR_Y=SPAR_Y, FZ1=FIN_SPAR_Z1, SPAR_BORE_R=(SPAR_D + SPAR_CLR) / 2, BY0=BOOM_Y0, BY1=BOOM_Y1, BOOMZ=BOOM_Z, BW=BOOM_W + BOOM_CLR, BH=BOOM_H + BOOM_CLR,
              ESY=ELEV_SV["y"], ESZ=ELEV_SV["z"], CHY=CH_Y, CH_Z1=250.0, RSY=RUD_SV["y"], RSZ=RUD_SV["z"], SVL=SVL, SVW=SVW, SVH=SVH, CLR=CLR)
    P4 = dict(HINGE=HINGE, ZH=z_h, EX0=ELEV_X0, EX1=ELEV_X1, SPLIT_E=HINGE, RE=r_e, RECE=r_e + GAP, GAP=GAP, FINX=FIN_X, RZ0=RUD_Z0, RZ1=RUD_Z1,
              SPLIT_R=HINGE, RF=r_f, RECF=r_f + GAP, RODZ0=20.0, RODZ1=258.0, CAP_L=8.0, ROD_R=ROD_D / 2, BORE_R=(ROD_D + ROD_CLR) / 2)
    P5 = dict(FINX=FIN_X, ESY=ELEV_SV["y"], ESZ=ELEV_SV["z"], CHY=CH_Y, CH_Z1=250.0, RSY=RUD_SV["y"], RSZ=RUD_SV["z"], SVL=SVL, SVW=SVW, SVH=SVH, EH=ELEV_HORN, RH=RUD_HORN)
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    def poles_lit(poles): return "[\n" + ",\n".join("(%.5f, %.5f, %.5f)" % tuple(p) for p in poles) + "\n]"
    def knots_lit(kn): return "[\n" + ",\n".join("%.9f" % t for t in kn) + "\n]"
    stab_lit = "[\n" + ",\n".join("(%.1f, %s, %s)" % (x, poles_lit(pl), knots_lit(kn)) for x, pl, kn in stab_secs) + "\n]"
    fins_lit = "[\n" + ",\n".join("('%s', [\n%s\n])" % (tag, ",\n".join("(%.1f, %s, %s)" % (z, poles_lit(pl), knots_lit(kn)) for z, pl, kn in secs)) for tag, secs in fins) + "\n]"
    pods_lit = "[\n" + ",\n".join("(%.1f, [\n%s\n])" % (y, ",\n".join("(%.4f, %.4f)" % p for p in pts)) for y, pts in pods) + "\n]"
    (out / "fz_tail2_s1.py").write_text(S1, encoding="utf-8")
    (out / "fz_tail2_s2.py").write_text(S2.replace("__STAB__", stab_lit).replace("__FINS__", fins_lit).replace("__STAB_CORNERS__", repr(corners)).replace("__FIN_CORNER__", repr(fin_corner)).replace("__P__", repr(P2)), encoding="utf-8")
    (out / "fz_tail2_s3.py").write_text(S3.replace("__PODS__", pods_lit).replace("__P__", repr(P3)), encoding="utf-8")
    (out / "fz_tail2_s4.py").write_text(S4.replace("__P__", repr(P4)), encoding="utf-8")
    (out / "fz_tail2_s5.py").write_text(S5.replace("__P__", repr(P5)), encoding="utf-8")
    for f in sorted(out.glob("fz_tail2_s*.py")):
        longest = max(len(l) for l in f.read_text(encoding="utf-8").splitlines())
        print("wrote", f.name, "longest line", longest)


if __name__ == "__main__":
    main()
