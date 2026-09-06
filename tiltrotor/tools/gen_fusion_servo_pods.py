# -*- coding: utf-8 -*-
"""Tail servos moved INSIDE printed structure (Nimbus-style): one faired root pod per fin at the boom end, housing the
elevator servo above the boom and the rudder servo below it. Replaces the v15 external placeholders.

Pod: superellipse plan 26 x 91 (x +-420, Y 935..1026, ends 2.5 mm ahead of the rudder hinge), z -11..50, Ø16.3 boom bore,
Ø5.3 fin-spar bore. Elevator servo (9 g, 22.5 x 12.2 x 22.7) lies with its shaft along +Y: the arm swings in the XZ plane
and pushes a vertical rod up a Ø3.2 channel (Y 990, inside the fin) to a horn under the elevator. Rudder servo lies
under the boom with its shaft along X: the arm comes out through a slot in the outboard wall and drives the rudder root
horn with a short rod. Pockets open outboard for insertion. Writes outputs/fusion/fz_servo_pods.py.
"""
import math
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]

FIN_X, BOOM_Z, BOOM_R_BORE = 420.0, 15.3, 8.15
POD_Y0, POD_Y1, POD_W, POD_Z0, POD_Z1, N_SE = 935.0, 1026.0, 26.0, -11.0, 50.0, 2.6
SPAR_Y, SPAR_BORE_R = 1002.5, 2.65
SV_L, SV_W, SV_H, CLR = 22.5, 12.2, 22.7, 0.5          # 9 g servo: length, width (thickness), height along the shaft axis
ELEV_SV = dict(y=976.65, z=BOOM_Z + BOOM_R_BORE + 1.5 + (SV_L + CLR) / 2)     # shaft along +Y, body standing on its length
RUD_SV = dict(y=1000.0, z=BOOM_Z - BOOM_R_BORE - 1.5 - (SV_W + CLR) / 2)      # shaft along X, lying flat under the boom
CHANNEL_Y = ELEV_SV["y"] + SV_H / 2 + 2.0                                    # 990.0: arm plane / vertical pushrod channel
RUD_HORN = dict(dx=8.0, y=1036.5, z=35.8)
ELEV_HORN = dict(x=408.0, y=1036.5, z_top=274.1)

def superellipse(cx, cy, a, b, n, k=28):
    pts = []
    for i in range(k):
        t = 2 * math.pi * i / k
        c, s = math.cos(t), math.sin(t)
        pts.append((cx + a * math.copysign(abs(c) ** (2 / n), c), cy + b * math.copysign(abs(s) ** (2 / n), s)))
    return pts

def half_width(y):
    t = abs(y - 0.5 * (POD_Y0 + POD_Y1)) / (0.5 * (POD_Y1 - POD_Y0))
    return POD_W / 2 * (max(0.0, 1 - t ** N_SE)) ** (1 / N_SE)

def main():
    e_y0, e_y1 = ELEV_SV["y"] - (SV_H + CLR) / 2, ELEV_SV["y"] + (SV_H + CLR) / 2
    r_y0, r_y1 = RUD_SV["y"] - (SV_L + CLR) / 2, RUD_SV["y"] + (SV_L + CLR) / 2
    print("elevator servo pocket Y %.1f..%.1f z %.1f..%.1f | arm/channel Y %.1f | pod half-width at pocket front %.1f (need > %.1f)" % (
        e_y0, e_y1, ELEV_SV["z"] - (SV_L + CLR) / 2, ELEV_SV["z"] + (SV_L + CLR) / 2, CHANNEL_Y, half_width(e_y0), (SV_W + CLR) / 2 + 1.0))
    print("rudder servo pocket Y %.1f..%.1f z %.1f..%.1f (boom bottom %.1f) | fin spar bore Y %.1f..%.1f clear of pockets: %s" % (
        r_y0, r_y1, RUD_SV["z"] - (SV_W + CLR) / 2, RUD_SV["z"] + (SV_W + CLR) / 2, BOOM_Z - BOOM_R_BORE, SPAR_Y - SPAR_BORE_R, SPAR_Y + SPAR_BORE_R,
        e_y1 < SPAR_Y - SPAR_BORE_R and (RUD_SV["z"] + (SV_W + CLR) / 2) < 26.0))
    assert half_width(e_y0) > (SV_W + CLR) / 2 + 1.0 and POD_Z1 - (ELEV_SV["z"] + (SV_L + CLR) / 2) >= 1.0
    P = dict(FINX=FIN_X, BOOMZ=BOOM_Z, BOOMR=BOOM_R_BORE, Y0=POD_Y0, Y1=POD_Y1, Z0=POD_Z0, Z1=POD_Z1, SPARY=SPAR_Y, SPARR=SPAR_BORE_R,
             SVL=SV_L, SVW=SV_W, SVH=SV_H, CLR=CLR, ESY=ELEV_SV["y"], ESZ=ELEV_SV["z"], RSY=RUD_SV["y"], RSZ=RUD_SV["z"], CHY=CHANNEL_Y,
             RH=RUD_HORN, EH=ELEV_HORN)
    plan = superellipse(0.0, 0.5 * (POD_Y0 + POD_Y1), POD_W / 2, 0.5 * (POD_Y1 - POD_Y0), N_SE)
    S = r'''import adsk.core, adsk.fusion, math
P = __P__
PLAN = __PLAN__
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if 'airframe_fixed' not in occs or root.bRepBodies.itemByName('servo_pod_R'): print('ABORT: state'); return
    # ---- 1. delete the v15 external placeholders ----
    old = ['servo_fairing_elev_R', 'servo_fairing_elev_L', 'servo_9g_elev_R', 'servo_9g_elev_L', 'servo_bay_rud_R', 'servo_bay_rud_L',
           'servo_9g_rud_R', 'servo_9g_rud_L', 'pushrod_elev_R', 'pushrod_elev_L', 'pushrod_rud_R', 'pushrod_rud_L', 'horn_elev_R', 'horn_elev_L']
    n_del = 0
    for occ in occs.values():
        for b in list(occ.bRepBodies):
            if b.name in old: b.deleteMe(); n_del += 1
    print('deleted placeholders:', n_del)
    def find(name):
        for b in root.bRepBodies:
            if b.name == name: return b
        raise RuntimeError('body %s not found' % name)
    def combine(target, tools, op):
        if isinstance(target, str): target = find(target)
        col = adsk.core.ObjectCollection.create()
        for t in tools: col.add(t)
        ci = feats.combineFeatures.createInput(target, col); ci.operation = op; ci.isKeepToolBodies = False
        return feats.combineFeatures.add(ci)
    CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
    def cyl(p0, p1, r): return tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    def tmpbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        out = bf.bodies.item(bf.bodies.count - 1) if bf.bodies.count else None
        if out is None: raise RuntimeError('temp body %s missing' % name)
        return out
    made = []; c = P['CLR']
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*P['FINX']; xo = x + s*10.0                        # xo: pocket centre shifted outboard so the +20 mm box opens the wall
        # ---- 2. pod body ----
        pin = root.constructionPlanes.createInput(); pin.setByOffset(root.xYConstructionPlane, V(P['Z0'])); pl = root.constructionPlanes.add(pin); pl.name = 'pod_base_' + tag
        sk = root.sketches.add(pl); sk.name = 'servo_pod_plan_' + tag
        col = adsk.core.ObjectCollection.create()
        for px, py in PLAN: col.add(sk.modelToSketchSpace(Pt(x + px, py, P['Z0'])))
        sk.sketchCurves.sketchFittedSplines.add(col).isClosed = True
        pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
        ei = feats.extrudeFeatures.createInput(pr, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.setDistanceExtent(False, V(P['Z1'] - P['Z0']))
        pod = feats.extrudeFeatures.add(ei).bodies.item(0); pod.name = 'servo_pod_' + tag; pn = pod.name
        combine(pn, [tmpbody(cyl((x, 925.0, P['BOOMZ']), (x, 1030.0, P['BOOMZ']), P['BOOMR']), 'tmp_bore')], CUT)
        combine(pn, [tmpbody(cyl((x, P['SPARY'], 20.0), (x, P['SPARY'], 60.0), P['SPARR']), 'tmp_bore')], CUT)
        # ---- 3. elevator servo above the boom: shaft along +Y (arm aft), vertical pushrod up the fin ----
        ey, ez = P['ESY'], P['ESZ']
        combine(pn, [tmpbody(box(xo, ey, ez, P['SVW'] + c + 20.0, P['SVH'] + c, P['SVL'] + c), 'tmp_pocket')], CUT)
        tmpbody(box(x, ey, ez, P['SVW'], P['SVH'], P['SVL']), 'servo_9g_elev_' + tag)
        ay = P['CHY']
        tmpbody(box(x, ay, ez + 4.0, 1.5, 3.0, 16.0), 'servo_arm_elev_' + tag)
        combine(pn, [tmpbody(box(x, ay, ez + 6.0, 5.0, 6.0, 28.0), 'tmp_slot')], CUT)
        combine(pn, [tmpbody(cyl((x, ay, ez + 8.0), (x, ay, P['Z1'] + 5.0), 1.6), 'tmp_channel')], CUT)
        hx = s*P['EH']['x']
        tmpbody(box(hx, P['EH']['y'], P['EH']['z_top'] - 5.0, 2.0, 12.0, 10.0), 'horn_elev_' + tag)
        tmpbody(cyl((x, ay, ez + 12.0), (hx, P['EH']['y'], P['EH']['z_top'] - 9.0), 0.6), 'pushrod_elev_' + tag)
        # ---- 4. rudder servo below the boom: shaft along X (arm outboard through a wall slot), short rod to the root horn ----
        ry, rz = P['RSY'], P['RSZ']
        combine(pn, [tmpbody(box(xo, ry, rz, P['SVH'] + c + 20.0, P['SVL'] + c, P['SVW'] + c), 'tmp_pocket')], CUT)
        tmpbody(box(x, ry, rz, P['SVH'], P['SVL'], P['SVW']), 'servo_9g_rud_' + tag)
        ax = x + s*(P['SVH']/2 + 1.0)
        tmpbody(box(ax, ry, rz + 4.0, 1.5, 3.0, 16.0), 'servo_arm_rud_' + tag)
        combine(pn, [tmpbody(box(ax + s*2.0, ry, rz + 6.0, 8.0, 6.0, 28.0), 'tmp_slot')], CUT)
        tmpbody(cyl((ax, ry, rz + 12.0), (x + s*P['RH']['dx'], P['RH']['y'], P['RH']['z']), 0.6), 'pushrod_rud_' + tag)
        made += [pn, 'servo_9g_elev_' + tag, 'servo_arm_elev_' + tag, 'pushrod_elev_' + tag, 'servo_9g_rud_' + tag, 'servo_arm_rud_' + tag, 'pushrod_rud_' + tag]
        b = find(pn); bb = b.boundingBox
        print('%s pod x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f faces %d' % (tag, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume, b.faces.count))
    # ---- 5. into the components ----
    for n in made: find(n).moveToComponent(occs['airframe_fixed'])
    for tag in ('R', 'L'): find('horn_elev_' + tag).moveToComponent(occs['elevator_' + tag])
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies total', n_all, '| root', root.bRepBodies.count, '| timeline', des.timeline.count)
'''
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    (out / "fz_servo_pods.py").write_text(S.replace("__P__", repr(P)).replace("__PLAN__", "[\n" + ",\n".join("(%.3f, %.3f)" % p for p in plan) + "\n]"), encoding="utf-8")
    print("wrote", out / "fz_servo_pods.py")

if __name__ == "__main__":
    main()
