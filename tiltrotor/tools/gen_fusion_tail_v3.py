# -*- coding: utf-8 -*-
"""Tail v3 ("slim", option B, user 2026-09-08): the boom-end pods and the ventral fin of tail v2 are gone. The 5 g servos
(21 x 8.6 x 20) sit INSIDE the fin root (NACA 0012 c140 = 16.8 mm thick) behind inboard hatches, the Ø18 round boom tube runs
under the fin root (which is seated on it as a saddle) and ends in a cone behind the fin, the fin LE is swept 15.7 deg (root 140 at the boom
top z 9.3, tip 70 under the stab), the fin spar and the elevator pushrod channel are tilted along the 30 % / 20 % chord
lines. Stab, hinges, joints, spars, TE rounds, stab pocket as in tail v2 (gen_fusion_tail_v2.py).

Frame: Fusion document frame, Y aft, x span, z up, mm. Writes outputs/fusion/fz_tail3_s1..s5.py (one transaction each):
  s1 retire the v2 tail (rename old8_*, hide; delete tail joints and elevator/rudder occurrences)
  s2 stab + fins (lofts, stab tip corner cut, TE rounds, fin top trim, stab pocket, spars)
  s3 boom extension (cylinder) + cone caps, fin root saddles, servo pockets, pushrod channels and notches in the fin roots
  s4 elevators + rudders (hinge-axis split, side gaps, half-round LE, shoulder caps, recesses, hinge bores + rods)
  s5 components + revolute joints, servo/horn/pushrod placeholders
"""
import math, sys
from pathlib import Path
import numpy as np
from scipy.interpolate import make_interp_spline
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402
import gen_fusion_tail_v2 as V2  # noqa: E402  (shared helpers + COMMON script header)

# ---------------- design values ----------------
TE, HINGE = 1058.5, 1028.5
TC, TE_H, TE_R = 0.12, 2.5, 1.15
STAB_LE0, STAB_LE_SLOPE, STAB_XT = 958.5, 20.0 / 425.0, 440.0
SPAR_Y, SPAR_Z, CHORD_Z, INC = 1002.5, 262.0, 261.5, 1.0
STAB_TIP_R = 25.0
FIN_X, FIN_ZB, FIN_ZT_LOFT, FIN_ZT = 420.0, 9.3, 263.0, 259.0          # root on the boom top (boom z -8.7..9.3)
FIN_C_R, FIN_C_T = 150.0, 70.0
FIN_LE_B, FIN_LE_T = TE - FIN_C_R, TE - FIN_C_T                          # 918.5 -> 988.5: sweep 15.7 deg
FIN_SPAR = ((0.33, 12.0), (0.33, 253.0))                                 # (chord fraction, z) of the tilted Ø5 spar ends
ELEV_CH = ((0.22, 38.0), (0.22, 252.0))                                  # tilted elevator pushrod channel (Ø3.2), 20 % line
ROD_D, ROD_CLR, GAP, LE_MARGIN, SPAR_D, SPAR_CLR = 3.0, 0.2, 0.5, 0.3, 5.0, 0.3
BOOM_Z, BOOM_W, BOOM_Y1_OLD, BOOM_Y1 = 0.3, 18.0, 1020.0, 1075.0
CONE = [(1075.0, 18.0, 18.0, 4.0), (1095.0, 12.5, 12.5, 3.0), (1112.0, 5.0, 5.0, 2.5)]   # (Y, w, h, superellipse n)
CONE_END = 1120.0
ELEV_X0, ELEV_X1 = 10.5, 415.5
RUD_Z0, RUD_Z1 = 22.0, 244.0
RODZ0, RODZ1 = 12.0, 258.0
# 5 g servo: l 21 (body length), w 8.6 (thickness, along x), h 20 (shaft axis incl. boss), 0.4 clearance, hatch inboard
SVL, SVW, SVH, CLR = 21.0, 8.6, 20.0, 0.4
ELEV_SV = dict(y=938.2, z=23.5)      # shaft +Y (arm plane at the aft face Y 952.2), body length along z
RUD_SV = dict(y=975.5, z=23.0)       # shaft +z (arm on top, z 33.2), body along Y; aft of the tilted spar (Y 961..966 at z 12..37)
RUD_CH_Z = 37.0                       # rudder pushrod channel height (Ø3.2, Y 981..1026)
ELEV_HORN = dict(x=409.0, y=1036.0, z=254.0)
RUD_HORN = dict(dx=7.0, y=1036.0, z=RUD_CH_Z)


def naca_t(x): return 2 * 5 * TC * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4)


def fin_le(z): return FIN_LE_B + (z - FIN_ZB) * (FIN_LE_T - FIN_LE_B) / (FIN_ZT - FIN_ZB)


def fin_chord(z): return TE - fin_le(z)


def line_pt(frac, z): return fin_le(z) + frac * fin_chord(z)


def fin_section(s, z):
    le = fin_le(z); c = TE - le; pts = V2.section(c)
    Y = le + pts[:, 0] * c; X = s * FIN_X + pts[:, 1] * c
    poles, knots = V2.bspline(np.column_stack([X, Y]))
    return [(float(p[0]), float(p[1]), z) for p in poles], knots


S1 = V2.COMMON + r'''
OLD_FIXED = ['hstab', 'fin_R', 'fin_L', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L', 'spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L',
             'servo_9g_elev_R', 'servo_9g_elev_L', 'servo_arm_elev_R', 'servo_arm_elev_L', 'servo_9g_rud_R', 'servo_9g_rud_L', 'servo_arm_rud_R', 'servo_arm_rud_L',
             'pushrod_rud_R', 'pushrod_rud_L', 'pushrod_elev_R_vert', 'pushrod_elev_L_vert', 'pushrod_elev_R_link', 'pushrod_elev_L_link']
def run(_context: str):
    c = Ctx(); root = c.root
    if 'elevator_R' not in c.occs or c.has('old8_hstab'): print('ABORT: already retired'); return
    n = 0
    for b in c.comp.bRepBodies:
        base = b.name.split(' (')[0]
        if base in OLD_FIXED and b.isVisible: b.name = 'old8_' + base; b.isVisible = False; n += 1
    for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L'):
        for b in c.occs[tag].component.bRepBodies: b.name = 'old8_' + b.name.split(' (')[0]; b.isVisible = False; n += 1
    nj = sum(1 for j in list(root.asBuiltJoints) if j.name in ('hinge_elevator_R', 'hinge_elevator_L', 'hinge_rudder_R', 'hinge_rudder_L') and j.deleteMe())
    no = sum(1 for tag in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L') if c.occs[tag].deleteMe())
    bounced = []
    for comp in (root, c.comp):                       # deleted occurrences bounce their bodies back to the SOURCE component, visible, original names
        for b in comp.bRepBodies:
            base = b.name.split(' (')[0]
            if base in ('elevator_R', 'elevator_L', 'rudder_R', 'rudder_L', 'horn_elev_R', 'horn_elev_L', 'horn_rud_R', 'horn_rud_L') and b.isVisible: b.name = 'old8_' + base; b.isVisible = False; bounced.append(b.name)
            elif base.startswith('old'): b.isVisible = False
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('hidden %d, joints deleted %d, occurrences deleted %d, bounced %s | bodies %d | joints %d | occ %d | timeline %d' % (n, nj, no, bounced, n_all, root.asBuiltJoints.count, root.occurrences.count, c.des.timeline.count))
'''

S2 = V2.COMMON + r'''
STAB = __STAB__
FINS = __FINS__
STAB_CORNERS = __STAB_CORNERS__
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if c.has('hstab') or not any(b.name.startswith('old8_hstab') for b in c.comp.bRepBodies): print('ABORT: state'); return
    profs = {}
    for x, poles, knots in STAB:
        sk = c.sketch_on(c.comp.yZConstructionPlane, x, 'stab3_sec_x%+.0f' % x); c.nurbs(sk, poles, knots); profs[x] = c.biggest(sk)
    pick_te = lambda f: ext(f.boundingBox)[0] > 100 and ext(f.boundingBox)[1] < 1.5 and ext(f.boundingBox)[2] < 4.0 and f.boundingBox.minPoint.y*10 > 1050
    c.loft([profs[0.0], profs[P['XT']]], 'hstab'); c.te_round('hstab', pick_te, P['TE_R'], 'hstab_R')
    left = c.loft([profs[-P['XT']], profs[0.5]], 'tmp_stab_L'); c.te_round('tmp_stab_L', pick_te, P['TE_R'], 'hstab_L')
    c.combine('hstab', [left], JOIN)
    sk = c.sketch_on(c.comp.xYConstructionPlane, P['SPAR_Z'], 'stab3_tip_corners')
    for (Pc, T1, M, T2) in STAB_CORNERS:
        z = P['SPAR_Z']
        pc, t1, m, t2 = (sk.modelToSketchSpace(Pt(q[0], q[1], z)) for q in (Pc, T1, M, T2))
        sk.sketchCurves.sketchLines.addByTwoPoints(pc, t1); sk.sketchCurves.sketchArcs.addByThreePoints(t1, m, t2); sk.sketchCurves.sketchLines.addByTwoPoints(t2, pc)
    col = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count): col.add(sk.profiles.item(i))
    ei = feats.extrudeFeatures.createInput(col, CUT); ei.setSymmetricExtent(V(40.0), True); ei.participantBodies = [c.body('hstab')]
    feats.extrudeFeatures.add(ei).name = 'stab3_tip_corner_cut'
    print('hstab:', bbs(c.body('hstab')))
    for tag, secs in FINS:
        pr = []
        for z, poles, knots in secs:
            sk = c.sketch_on(c.comp.xYConstructionPlane, z, 'fin3_%s_sec_z%+.0f' % (tag, z)); c.nurbs(sk, poles, knots); pr.append(c.biggest(sk))
        c.loft(pr, 'fin_' + tag)
        c.te_round('fin_' + tag, lambda f: ext(f.boundingBox)[2] > 100 and ext(f.boundingBox)[1] < 1.5 and ext(f.boundingBox)[0] < 4.0 and f.boundingBox.minPoint.y*10 > 1050, P['TE_R'], 'fin_' + tag)
    a = math.radians(P['INC']); yd = (0.0, math.cos(a), -math.sin(a))
    for s, tag in ((1, 'R'), (-1, 'L')):
        c.combine('fin_' + tag, [c.tmpbody(c.box(s*P['FINX'], P['SPAR_Y'], P['FIN_ZT'] + 20.0, 80.0, 400.0, 40.0, ydir=yd), 'tmp_top_trim')], CUT)
        print('fin_%s:' % tag, bbs(c.body('fin_' + tag)))
    v0 = c.body('hstab').volume
    c.combine('hstab', [c.body('fin_R'), c.body('fin_L')], CUT, keep=True)
    print('stab pocket cut: volume %+.2f cm3' % (c.body('hstab').volume - v0))
    SY, SZ, R = P['SPAR_Y'], P['SPAR_Z'], P['SPAR_BORE_R']
    c.combine('hstab', [c.tmpbody(c.cyl((-425.0, SY, SZ), (425.0, SY, SZ), R), 'tmp_bore')], CUT)
    c.tmpbody(c.cyl((-425.0, SY, SZ), (425.0, SY, SZ), P['SPAR_R']), 'spar_hstab_5mm')
    (y0, z0), (y1, z1) = P['FIN_SPAR']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, y0, z0), (x, y1, z1), R), 'tmp_bore')], CUT)
        c.tmpbody(c.cyl((x, y0, z0), (x, y1, z1), P['SPAR_R']), 'spar_fin_5mm_' + tag)
    for n in ('hstab', 'fin_R', 'spar_hstab_5mm', 'spar_fin_5mm_R'): print('%-16s %s' % (n, bbs(c.body(n))))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S3 = V2.COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if not c.has('fin_R') or c.has('boom_cone_R'): print('ABORT: state'); return
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; xi = x - s*10.0                      # xi: pocket centre shifted inboard so the +20 mm box opens the inboard wall (hatch side)
        # boom extension (carbon placeholder) and the rounded-square cone (PLA cap)
        # boom (round Ø18 tube) extended to BY1 with a cylinder; round cone cap Ø18 -> Ø2 to CONE_END
        c.combine('boom_%s_18x16' % tag, [c.tmpbody(c.tmp.createCylinderOrCone(Pt(x, P['BY_OLD'], P['BOOMZ']), P['BW']/20.0, Pt(x, P['BY1'], P['BOOMZ']), P['BW']/20.0), 'tmp_ext')], JOIN)
        cone = c.tmpbody(c.tmp.createCylinderOrCone(Pt(x, P['BY1'], P['BOOMZ']), P['BW']/20.0, Pt(x, P['CONE_END'], P['BOOMZ']), 0.1), 'boom_cone_' + tag)
        print('boom_cone_%s:' % tag, bbs(cone))
        # fin root saddle: extrude the flat root face (z FIN_ZB) down to the boom axis, cut the Ø(BW+0.3) tube out of the fin
        fin = c.body('fin_' + tag); fv = fin.volume
        rootface = [f for f in fin.faces if f.geometry.objectType.split('::')[-1] == 'Plane' and abs(f.boundingBox.maxPoint.z*10 - P['FIN_ZB']) < 0.05 and abs(f.boundingBox.minPoint.z*10 - P['FIN_ZB']) < 0.05 and ext(f.boundingBox)[1] > 100][0]
        ei = feats.extrudeFeatures.createInput(rootface, JOIN); ei.setDistanceExtent(False, V(P['FIN_ZB'] - P['BOOMZ'])); ei.participantBodies = [fin]
        feats.extrudeFeatures.add(ei)
        cand = [b for b in c.comp.bRepBodies if b.isVisible and b.boundingBox.maxPoint.z*10 > 250 and b.boundingBox.minPoint.y*10 < 920 and abs(b.boundingBox.minPoint.x*10 - (x - 9.0)) < 3]
        if len(cand) != 1 or cand[0].boundingBox.minPoint.z*10 > 1.0: raise RuntimeError('fin root extrude failed: %s' % [(b.name, b.boundingBox.minPoint.z*10) for b in cand])
        if cand[0].name.split(' (')[0] != 'fin_' + tag: cand[0].name = 'fin_' + tag
        c.combine('fin_' + tag, [c.tmpbody(c.tmp.createCylinderOrCone(Pt(x, 880.0, P['BOOMZ']), (P['BW'] + 0.3)/20.0, Pt(x, P['CONE_END'] - 35.0, P['BOOMZ']), (P['BW'] + 0.3)/20.0), 'tmp_tube')], CUT)
        print('fin_%s saddle: z min %.1f' % (tag, c.body('fin_' + tag).boundingBox.minPoint.z*10))
        # elevator servo pocket (shaft +Y, body along z), inboard hatch; arm slot; tilted channel along the 20 % line; inboard exit notch at the top
        ey, ez = P['ESY'], P['ESZ']
        c.combine('fin_' + tag, [c.tmpbody(c.box(xi, ey, ez, P['SVW'] + P['CLR'] + 20.0, P['SVH'] + P['CLR'], P['SVL'] + P['CLR']), 'tmp_pocket')], CUT)
        (cy0, cz0), (cy1, cz1) = P['ELEV_CH']
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, cy0 - 1.0, ez + 8.0, 4.0, 5.0, 24.0), 'tmp_slot')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, cy0, cz0), (x, cy1, cz1), 1.6), 'tmp_channel')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.box(x - s*4.0, cy1 + 3.0, cz1 - 7.0, 8.0, 14.0, 10.0), 'tmp_notch')], CUT)
        # rudder servo pocket (shaft +z, body along Y), inboard hatch; arm slot on top; horizontal channel aft to the hinge; outboard exit notch
        ry, rz = P['RSY'], P['RSZ']
        c.combine('fin_' + tag, [c.tmpbody(c.box(xi, ry, rz, P['SVW'] + P['CLR'] + 20.0, P['SVL'] + P['CLR'], P['SVH'] + P['CLR']), 'tmp_pocket')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, ry + 6.0, rz + P['SVH']/2 + 3.0, 4.0, 24.0, 6.0), 'tmp_slot')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, ry + 12.0, P['RCHZ']), (x, P['HINGE'] - 4.0, P['RCHZ']), 1.6), 'tmp_channel')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.box(x + s*4.0, P['HINGE'] - 8.0, P['RCHZ'], 8.0, 12.0, 8.0), 'tmp_notch')], CUT)
        print('fin_%s pockets/channels: %.1f -> %.1f cm3' % (tag, fv, c.body('fin_' + tag).volume))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S4 = V2.COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if not c.has('hstab') or c.has('elevator_R'): print('ABORT: state'); return
    YH, ZH = P['HINGE'], P['ZH']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x0, x1 = sorted((s*P['EX0'], s*P['EX1'])); xc = 0.5*(x0 + x1)
        keep = c.tmpbody(c.box(xc, YH + 40.0, ZH, x1 - x0, 80.0, 60.0), 'elevator_' + tag)
        c.combine(keep, [c.body('hstab')], INTER, keep=True)
        xr0, xr1 = x0 - P['GAP'], x1 + P['GAP']
        c.combine('hstab', [c.tmpbody(c.box(0.5*(xr0 + xr1), YH + 40.0, ZH, xr1 - xr0, 80.0, 60.0), 'tmp_remove')], CUT)
        c.combine('elevator_' + tag, [c.tmpbody(c.cyl((x0, YH, ZH), (x1, YH, ZH), P['RE']), 'tmp_round')], JOIN)
        c.combine('elevator_' + tag, [c.tmpbody(c.box(xc, YH + P['CAP_L']/2, ZH + P['RE'] + 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap'), c.tmpbody(c.box(xc, YH + P['CAP_L']/2, ZH - P['RE'] - 5.0, x1 - x0 + 2.0, P['CAP_L'], 10.0), 'tmp_cap')], CUT)
        c.combine('hstab', [c.tmpbody(c.cyl((xr0, YH, ZH), (xr1, YH, ZH), P['RECE']), 'tmp_recess')], CUT)
    c.combine('hstab', [c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    for tag in ('R', 'L'): c.combine('elevator_' + tag, [c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['BORE_R']), 'tmp_bore')], CUT)
    c.tmpbody(c.cyl((-425.0, YH, ZH), (425.0, YH, ZH), P['ROD_R']), 'hinge_rod_elevator')
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; z0, z1 = P['RZ0'], P['RZ1']; zc = 0.5*(z0 + z1)
        keep = c.tmpbody(c.box(x, YH + 40.0, zc, 40.0, 80.0, z1 - z0), 'rudder_' + tag)
        c.combine(keep, [c.body('fin_' + tag)], INTER, keep=True)
        zr0, zr1 = z0 - P['GAP'], z1 + P['GAP']
        c.combine('fin_' + tag, [c.tmpbody(c.box(x, YH + 40.0, 0.5*(zr0 + zr1), 40.0, 80.0, zr1 - zr0), 'tmp_remove')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(c.cyl((x, YH, z0), (x, YH, z1), P['RF']), 'tmp_round')], JOIN)
        c.combine('rudder_' + tag, [c.tmpbody(c.box(x + P['RF'] + 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap'), c.tmpbody(c.box(x - P['RF'] - 5.0, YH + P['CAP_L']/2, zc, 10.0, P['CAP_L'], z1 - z0 + 2.0), 'tmp_cap')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, YH, zr0), (x, YH, zr1), P['RECF']), 'tmp_recess')], CUT)
        c.combine('fin_' + tag, [c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.combine('rudder_' + tag, [c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['BORE_R']), 'tmp_bore')], CUT)
        c.tmpbody(c.cyl((x, YH, P['RODZ0']), (x, YH, P['RODZ1']), P['ROD_R']), 'hinge_rod_rudder_' + tag)
    for n in ('hstab', 'elevator_R', 'fin_R', 'rudder_R', 'hinge_rod_elevator', 'hinge_rod_rudder_R'): print('%-18s %s' % (n, bbs(c.body(n))))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', c.des.timeline.count)
'''

S5 = V2.COMMON + r'''
P = __P__
def run(_context: str):
    c = Ctx(); root = c.root; feats = c.feats
    if 'elevator_R' in c.occs or not c.has('elevator_R'): print('ABORT: state'); return
    (cy0, cz0), (cy1, cz1) = P['ELEV_CH']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; ey, ez = P['ESY'], P['ESZ']
        c.tmpbody(c.box(x, ey, ez, P['SVW'], P['SVH'], P['SVL']), 'servo_5g_elev_' + tag)
        c.tmpbody(c.box(x, ey + P['SVH']/2 + 1.5, ez + 6.0, 1.2, 2.5, 14.0), 'servo_arm_elev_' + tag)
        c.tmpbody(c.cyl((x, cy0, cz0), (x, cy1, cz1 - 2.0), 0.6), 'pushrod_elev_%s_vert' % tag)
        hx = s*P['EH']['x']
        c.tmpbody(c.cyl((x, cy1, cz1 - 2.0), (hx, P['EH']['y'], P['EH']['z'] - 5.0), 0.6), 'pushrod_elev_%s_link' % tag)
        ry, rz = P['RSY'], P['RSZ']
        c.tmpbody(c.box(x, ry, rz, P['SVW'], P['SVL'], P['SVH']), 'servo_5g_rud_' + tag)
        c.tmpbody(c.box(x, ry + 6.0, rz + P['SVH']/2 + 1.5, 1.2, 14.0, 2.5), 'servo_arm_rud_' + tag)
        c.tmpbody(c.cyl((x, ry + 12.0, P['RCHZ']), (x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z']), 0.6), 'pushrod_rud_' + tag)
    horns = {}
    for s, tag in ((1, 'R'), (-1, 'L')):
        hx = s*P['EH']['x']
        c.tmpbody(c.box(hx, P['EH']['y'], P['EH']['z'], 2.0, 12.0, 10.0), 'horn_elev_' + tag)
        x = s*P['FINX']
        c.tmpbody(c.box(x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z'], 12.0, 12.0, 2.0), 'horn_rud_' + tag)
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
    a = math.radians(INC)
    stab_secs = []
    for x in (-STAB_XT, 0.0, 0.5, STAB_XT):
        poles, knots, chord, le = V2.stab_section(x); stab_secs.append((x, poles, knots))
    le_t = STAB_LE0 + STAB_LE_SLOPE * STAB_XT; c_t = TE - le_t
    z_h = CHORD_Z - (HINGE - SPAR_Y) * math.tan(a)
    t_h_root = naca_t((HINGE - STAB_LE0) / 100.0) * 100.0; t_h_tip = naca_t((HINGE - le_t) / c_t) * c_t
    r_e = min(t_h_root, t_h_tip) / 2 - LE_MARGIN
    corners = []
    for s in (1, -1):
        Pc = (s * STAB_XT, le_t); T1, M, T2 = V2.corner_cut(Pc, (0.0, 1.0), (-s * STAB_XT, STAB_LE0 - le_t), STAB_TIP_R); corners.append((list(Pc), T1, M, T2))
    fins = []
    for s, tag in ((1, 'R'), (-1, 'L')):
        secs = [(z,) + fin_section(s, z) for z in (FIN_ZB, FIN_ZT_LOFT)]; fins.append((tag, secs))
    # fin numbers
    t_root_max = naca_t(0.30) * FIN_C_R; c_top = fin_chord(FIN_ZT)
    t_hf_root = naca_t((HINGE - fin_le(RUD_Z0)) / fin_chord(RUD_Z0)) * fin_chord(RUD_Z0); t_hf_top = naca_t((HINGE - fin_le(FIN_ZT)) / c_top) * c_top
    r_f = min(t_hf_root, t_hf_top) / 2 - LE_MARGIN
    spar = tuple((line_pt(f, z), z) for f, z in FIN_SPAR); ech = tuple((line_pt(f, z), z) for f, z in ELEV_CH)
    t_spar_top = naca_t(0.30) * c_top
    # servo fit: fin thickness over the servo's Y range at its z
    def t_at(y, z): return naca_t(max(1e-4, min(0.999, (y - fin_le(z)) / fin_chord(z)))) * fin_chord(z)
    ev_ys = (ELEV_SV["y"] - (SVH + CLR) / 2, ELEV_SV["y"] + (SVH + CLR) / 2); rd_ys = (RUD_SV["y"] - (SVL + CLR) / 2, RUD_SV["y"] + (SVL + CLR) / 2)
    ev_t = min(t_at(y, z) for y in ev_ys for z in (ELEV_SV["z"] - (SVL + CLR) / 2, ELEV_SV["z"] + (SVL + CLR) / 2))
    rd_t = min(t_at(y, z) for y in rd_ys for z in (RUD_SV["z"] - (SVH + CLR) / 2, RUD_SV["z"] + (SVH + CLR) / 2))
    print("fins: root %.0f (LE %.1f, t_max %.1f) at z %.1f -> tip %.0f (LE %.1f) at z %.0f, sweep %.1f deg; hinge t %.2f/%.2f -> r %.2f; spar (%.1f,%.0f)-(%.1f,%.0f) wall at top %.2f" % (
        FIN_C_R, FIN_LE_B, t_root_max, FIN_ZB, FIN_C_T, FIN_LE_T, FIN_ZT, math.degrees(math.atan((FIN_LE_T - FIN_LE_B) / (FIN_ZT - FIN_ZB))), t_hf_root, t_hf_top, r_f, spar[0][0], spar[0][1], spar[1][0], spar[1][1], (t_spar_top - SPAR_D - SPAR_CLR) / 2))
    print("servo fit: elevator servo Y %.1f..%.1f min fin thickness %.2f (need %.2f) | rudder servo Y %.1f..%.1f min thickness %.2f (need %.2f)" % (
        ev_ys[0], ev_ys[1], ev_t, SVW + CLR + 2.0, rd_ys[0], rd_ys[1], rd_t, SVW + CLR + 2.0))
    assert ev_t >= SVW + CLR + 2.0 and rd_t >= SVW + CLR + 2.0, "servo pocket walls < 1 mm"
    area_fin = 0.5 * (FIN_C_R + c_top) * (FIN_ZT - FIN_ZB); area_stab = 0.5 * (100.0 + c_t) * 2 * STAB_XT; l_t = SPAR_Y - 426.0
    print("areas: fin %.0f mm2, stab %.0f -> V_H %.3f, V_V %.3f" % (area_fin, area_stab, area_stab * l_t / (0.4e6 * 200.0), 2 * area_fin * l_t / (0.4e6 * 2000.0)))
    cones = [(y, V2.superellipse(0.0, BOOM_Z, w / 2, h / 2, n)) for (y, w, h, n) in CONE]
    P2 = dict(XT=STAB_XT, SPAR_Y=SPAR_Y, SPAR_Z=SPAR_Z, TE_R=TE_R, INC=INC, FINX=FIN_X, FIN_ZT=FIN_ZT, SPAR_BORE_R=(SPAR_D + SPAR_CLR) / 2, SPAR_R=SPAR_D / 2, FIN_SPAR=spar)
    P3 = dict(FINX=FIN_X, BOOMZ=BOOM_Z, BW=BOOM_W, BY_OLD=BOOM_Y1_OLD - 1.0, BY1=BOOM_Y1, CONE_END=CONE_END, FIN_ZB=FIN_ZB, ESY=ELEV_SV["y"], ESZ=ELEV_SV["z"], RSY=RUD_SV["y"], RSZ=RUD_SV["z"],
              SVL=SVL, SVW=SVW, SVH=SVH, CLR=CLR, ELEV_CH=ech, RCHZ=RUD_CH_Z, HINGE=HINGE)
    P4 = dict(HINGE=HINGE, ZH=z_h, EX0=ELEV_X0, EX1=ELEV_X1, RE=r_e, RECE=r_e + GAP, GAP=GAP, FINX=FIN_X, RZ0=RUD_Z0, RZ1=RUD_Z1, RF=r_f, RECF=r_f + GAP,
              RODZ0=RODZ0, RODZ1=RODZ1, ROD_R=ROD_D / 2, BORE_R=(ROD_D + ROD_CLR) / 2, CAP_L=8.0)
    P5 = dict(FINX=FIN_X, ESY=ELEV_SV["y"], ESZ=ELEV_SV["z"], RSY=RUD_SV["y"], RSZ=RUD_SV["z"], SVL=SVL, SVW=SVW, SVH=SVH, ELEV_CH=ech, RCHZ=RUD_CH_Z, EH=ELEV_HORN, RH=RUD_HORN)
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    def poles_lit(poles): return "[\n" + ",\n".join("(%.5f, %.5f, %.5f)" % tuple(p) for p in poles) + "\n]"
    def knots_lit(kn): return "[\n" + ",\n".join("%.9f" % t for t in kn) + "\n]"
    stab_lit = "[\n" + ",\n".join("(%.1f, %s, %s)" % (x, poles_lit(pl), knots_lit(kn)) for x, pl, kn in stab_secs) + "\n]"
    fins_lit = "[\n" + ",\n".join("('%s', [\n%s\n])" % (tag, ",\n".join("(%.1f, %s, %s)" % (z, poles_lit(pl), knots_lit(kn)) for z, pl, kn in secs)) for tag, secs in fins) + "\n]"
    cones_lit = "[\n" + ",\n".join("(%.1f, [\n%s\n])" % (y, ",\n".join("(%.4f, %.4f)" % p for p in pts)) for y, pts in cones) + "\n]"
    (out / "fz_tail3_s1.py").write_text(S1, encoding="utf-8")
    (out / "fz_tail3_s2.py").write_text(S2.replace("__STAB__", stab_lit).replace("__FINS__", fins_lit).replace("__STAB_CORNERS__", repr(corners)).replace("__P__", repr(P2)), encoding="utf-8")
    (out / "fz_tail3_s3.py").write_text(S3.replace("__P__", repr(P3)), encoding="utf-8")
    (out / "fz_tail3_s4.py").write_text(S4.replace("__P__", repr(P4)), encoding="utf-8")
    (out / "fz_tail3_s5.py").write_text(S5.replace("__P__", repr(P5)), encoding="utf-8")
    for f in sorted(out.glob("fz_tail3_s*.py")): print("wrote", f.name, "longest line", max(len(l) for l in f.read_text(encoding="utf-8").splitlines()))


if __name__ == "__main__":
    main()
