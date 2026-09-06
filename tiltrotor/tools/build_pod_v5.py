# -*- coding: utf-8 -*-
"""Pod v5: round section kept, one smooth profile (nose 2.5 D ellipse -> 0.6 mm-bulged mid -> cubic tail tangent to the
motor bell), pod length 900 = 0.45 span (Mugin-2 Pro / Nimbus class proportion). Wing, booms, tail, lift rotors untouched.

Frame: Y aft from the *old* nose (Fusion frame of the user's document); the new nose tip is at Y = -130, tail end at Y = 770.
Writes: outputs/pod_v5/{pod_v5_profile.json, pod_v5_profile.png, pod_v5.step, fz_pod_v5.py (Fusion MCP script)}.
"""
import json, math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False

R = 50.3                    # pod radius: 90 mm FC board + 3 mm clearance + 1.2 mm wall
NOSE_LEN = 250.0            # 2.5 D ellipse
Y_NOSE = 120.0 - NOSE_LEN   # -130: the old nose (Y 0) had a 120 mm ellipse; the cylinder still starts at 120
Y_MID1 = 400.0              # full radius until here (FC board ends at 360)
Y_END = 770.0               # pod length 900 = 0.45 x 2000 span
R_END = 58.5 / 2            # motor bell radius (Tarot 5015 class): the surface meets the bell tangentially
BULGE = 0.6                 # mm, kills the visible curvature break of a straight cylinder
MOTOR_L, PLATE_R, PLATE_L, SPIN_R, SPIN_L = 36.5, 22.5, 5.5, 22.5, 60.0
PROP_R = 228.6
WALL, PLA = 1.2, 1.24e-3
CG, M_TOTAL = 391.0, 4290.0
V, NU = 15.0, 1.46e-5

def r_of_y(y):
    y = np.asarray(y, float); r = np.zeros_like(y)
    n = (y >= Y_NOSE) & (y < 120.0)
    r[n] = R * np.sqrt(np.clip(1 - ((120.0 - y[n]) / NOSE_LEN) ** 2, 0, 1))
    m = (y >= 120.0) & (y <= Y_MID1)
    r[m] = R + BULGE * np.sin(np.pi * (y[m] - 120.0) / (Y_MID1 - 120.0))
    t_ = (y > Y_MID1) & (y <= Y_END)
    t = (y[t_] - Y_MID1) / (Y_END - Y_MID1)
    r[t_] = R + (R_END - R) * (3 * t ** 2 - 2 * t ** 3)          # zero slope at both ends -> tangent to the motor bell
    return r

def stations():
    th = np.linspace(0, np.pi / 2, 22)                         # cosine spacing: dense at the tip
    ys = list(Y_NOSE + NOSE_LEN * (1 - np.cos(th)))[:-1]
    ys += list(np.linspace(120.0, Y_MID1, 8))
    ys += list(np.linspace(Y_MID1, Y_END, 16))[1:]
    ys = np.array(ys); return np.column_stack([ys, r_of_y(ys)])

def stats():
    y = np.linspace(Y_NOSE, Y_END, 6001); r = r_of_y(y); dr = np.gradient(r, y); ds = np.sqrt(1 + dr ** 2)
    area = np.trapezoid(2 * np.pi * r * ds, y); L = Y_END - Y_NOSE; f = L / (2 * R)
    Re = V * L * 1e-3 / NU; Cf = 0.455 / math.log10(Re) ** 2.58; FF = 1 + 60 / f ** 3 + f / 400
    shell_g = area * WALL * PLA; xc = np.trapezoid(2 * np.pi * r * ds * y, y) / area
    slope = np.degrees(np.arctan(-dr[y > Y_MID1])).max()
    return dict(L=L, fineness=f, wetted_cm2=area / 100, Cf=Cf, FF=FF, Dq_m2=Cf * FF * area * 1e-6, shell_g=shell_g,
                shell_xc=xc, tail_half_angle_max_deg=float(slope), nose_tip_radius=R ** 2 / NOSE_LEN)

def cg_budget(s):
    """CG shift vs. the v3 pod: nose/tail shell added, pusher set moved from Y 632 to Y 788 (motor centre)."""
    old_shell, old_xc = 279.0, 344.0                            # v3 shell (from draw_pod_v5_options.py)
    dm = s["shell_g"] - old_shell; x_add = (s["shell_g"] * s["shell_xc"] - old_shell * old_xc) / dm
    pusher_g, d_pusher = 385.0, (Y_END + MOTOR_L / 2) - (650.0 - 18.0)
    d1 = (M_TOTAL * CG + dm * x_add) / (M_TOTAL + dm) - CG
    d2 = pusher_g * d_pusher / (M_TOTAL + dm)
    swap = (800.0 * (50.0 - 130.0) + 100.0 * (135.0 - 45.0)) / (M_TOTAL + dm)   # battery 95-165 -> 15-85, camera 0-90 -> 90-180
    return dict(shell_added_g=dm, shell_added_centroid=x_add, dCG_shell=d1, dCG_pusher=d2, dCG_total=d1 + d2,
                dCG_with_battery_camera_swap=d1 + d2 + swap, static_margin_pct_after=23.0 - (d1 + d2) / 2.0,
                static_margin_pct_after_swap=23.0 - (d1 + d2 + swap) / 2.0)

FUSION_TEMPLATE = r'''import adsk.core, adsk.fusion
STATIONS = __STATIONS__
Y_NOSE, Y_END, R_END = __YNOSE__, __YEND__, __REND__
MOTOR_L, PLATE_R, PLATE_L, SPIN_R, SPIN_L, PROP_R = __MOTOR_L__, __PLATE_R__, __PLATE_L__, __SPIN_R__, __SPIN_L__, __PROP_R__
def P(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)

def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
        print('ABORT: not parametric'); return
    # ---- 1. remove the v3 pod chain (shell -> recess cut -> recess sketch/plane -> revolve -> profile sketch) ----
    tl = des.timeline
    for i in range(tl.count):
        if tl.item(i).entity.objectType.split('::')[-1] == 'ShellFeature':
            print('delete shell ->', tl.item(i).entity.deleteMe()); break
    for e in list(feats.extrudeFeatures):
        try:
            if e.profile.parentSketch.name == 'motor_recess': print('delete recess cut ->', e.deleteMe())
        except Exception: pass
    skr = root.sketches.itemByName('motor_recess')
    if skr: print('delete recess sketch ->', skr.deleteMe())          # its offset plane is left in place (harmless)
    for rv in list(feats.revolveFeatures):
        print('delete revolve ->', rv.deleteMe())
    skp = root.sketches.itemByName('pod_profile_v3')
    if skp: print('delete profile sketch ->', skp.deleteMe())
    for bf in list(feats.baseFeatures):
        names = [bf.bodies.item(k).name for k in range(bf.bodies.count)]
        if 'motor_pusher_M5015_recessed' in names: print('delete old pusher base feature ->', bf.deleteMe())
    if root.bRepBodies.itemByName('pod_v3'): print('WARNING pod_v3 still present')
    # ---- 2. one smooth profile: fitted spline nose tip -> tail end, closed by two lines on/to the axis ----
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = 'pod_profile_v5'
    col = adsk.core.ObjectCollection.create()
    for y, r in STATIONS: col.add(sk.modelToSketchSpace(P(0, y, r)))
    spl = sk.sketchCurves.sketchFittedSplines.add(col)
    l_end = sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, sk.modelToSketchSpace(P(0, Y_END, 0.0)))
    sk.sketchCurves.sketchLines.addByTwoPoints(l_end.endSketchPoint, spl.startSketchPoint)
    pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ri = feats.revolveFeatures.createInput(pr, root.yConstructionAxis, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ri.setAngleExtent(False, adsk.core.ValueInput.createByReal(2*3.141592653589793))
    rv = feats.revolveFeatures.add(ri); pod = rv.bodies.item(0); pod.name = 'pod_v5'
    print('pod_v5 solid: vol %.1f cm3, faces %d' % (pod.volume, pod.faces.count))
    col2 = adsk.core.ObjectCollection.create(); col2.add(pod)
    si = feats.shellFeatures.createInput(col2, False); si.insideThickness = adsk.core.ValueInput.createByReal(0.12)
    feats.shellFeatures.add(si)
    # ---- 3. pusher set behind the tail: motor bell (exposed, continues the surface), spinner backplate, prop disc, spinner ----
    tmp = adsk.fusion.TemporaryBRepManager.get(); base = feats.baseFeatures.add(); base.startEdit()
    try:
        def cyl(name, y0, y1, r0, r1=None):
            nb = root.bRepBodies.add(tmp.createCylinderOrCone(P(0, y0, 0), r0/10.0, P(0, y1, 0), (r0 if r1 is None else r1)/10.0), base); nb.name = name
        y0 = Y_END
        cyl('motor_pusher_M5015_v5', y0, y0 + MOTOR_L, R_END)
        cyl('spinner_plate_v5', y0 + MOTOR_L, y0 + MOTOR_L + PLATE_L, PLATE_R)
        yp = y0 + MOTOR_L + PLATE_L + 1.0
        cyl('prop_disc_18in_v5', yp, yp + 1.5, PROP_R)
        cyl('spinner_v5', yp + 1.5, yp + 1.5 + SPIN_L, SPIN_R, 0.2)
    finally:
        base.finishEdit()
    for b in root.bRepBodies:
        if b.name.endswith('_v5'):
            bb = b.boundingBox
            print('  %-24s vol %7.1f cm3  y[%.1f,%.1f] z[%.1f,%.1f] faces %d' % (b.name, b.volume, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.faces.count))
    print('bodies', root.bRepBodies.count, '| timeline', des.timeline.count)
'''

def main():
    out = Path(__file__).resolve().parents[1] / "outputs" / "pod_v5"; out.mkdir(parents=True, exist_ok=True)
    st = stations(); s = stats(); cg = cg_budget(s)
    (out / "pod_v5_profile.json").write_text(json.dumps(dict(R=R, nose_len=NOSE_LEN, y_nose=Y_NOSE, y_mid1=Y_MID1, y_end=Y_END,
        r_end=R_END, bulge=BULGE, stations=st.round(4).tolist(), stats=s, cg=cg), ensure_ascii=False, indent=1), encoding="utf-8")
    # Fusion script (one station per line: the MCP drops scripts with any line > ~10 kB)
    stl = "[\n" + ",\n".join("[%.4f, %.4f]" % (y, r) for y, r in st) + "\n]"
    code = FUSION_TEMPLATE
    for k, v in {"__STATIONS__": stl, "__YNOSE__": Y_NOSE, "__YEND__": Y_END, "__REND__": R_END, "__MOTOR_L__": MOTOR_L,
                 "__PLATE_R__": PLATE_R, "__PLATE_L__": PLATE_L, "__SPIN_R__": SPIN_R, "__SPIN_L__": SPIN_L, "__PROP_R__": PROP_R}.items():
        code = code.replace(k, str(v))
    (out / "fz_pod_v5.py").write_text(code, encoding="utf-8")
    # picture
    fig, ax = plt.subplots(figsize=(13, 3.6)); y = np.linspace(Y_NOSE, Y_END, 1200); r = r_of_y(y)
    ax.fill_between(y, -r, r, color="#cfd8dc"); ax.plot(y, r, "k", lw=1.2); ax.plot(y, -r, "k", lw=1.2)
    ax.add_patch(plt.Rectangle((Y_END, -R_END), MOTOR_L, 2 * R_END, fc="#90a4ae", ec="k", lw=.6))
    ax.add_patch(plt.Rectangle((Y_END + MOTOR_L, -PLATE_R), PLATE_L, 2 * PLATE_R, fc="#616161", ec="k", lw=.6))
    yp = Y_END + MOTOR_L + PLATE_L + 1.0
    ax.plot([yp + .75] * 2, [-PROP_R, PROP_R], color="#37474f", lw=2, alpha=.4)
    ax.add_patch(plt.Polygon([[yp + 1.5, SPIN_R], [yp + 1.5, -SPIN_R], [yp + 1.5 + SPIN_L, 0]], fc="#616161", ec="k", lw=.6))
    ax.plot([335, 535], [50.3 - 12.7, 50.3 - 12.7 - 10.5], color="#1565c0", lw=6, alpha=.5, solid_capstyle="butt")
    ax.plot([CG], [0], "o", color="#c62828"); ax.text(CG, 8, "CG", color="#c62828", ha="center", fontsize=9)
    for yy, lab in ((Y_NOSE, "노즈 %.0f" % Y_NOSE), (120, "120"), (Y_MID1, "%.0f" % Y_MID1), (Y_END, "포드 끝 %.0f" % Y_END)):
        ax.axvline(yy, color="#999", lw=.5, ls=":"); ax.text(yy, -64, lab, fontsize=8, ha="center")
    ax.set_aspect("equal"); ax.set_ylim(-70, 70); ax.grid(alpha=.25)
    ax.set_title("포드 v5  길이 %.0f (0.45 b), 세장비 %.1f, 노즈 250 타원(끝 반경 %.0f mm), 꼬리 400→770 모터 벨 Ø58.5에 접선, 최대 반각 %.1f°, D/q %.5f m², 껍질 %.0f g" % (
        s["L"], s["fineness"], s["nose_tip_radius"], s["tail_half_angle_max_deg"], s["Dq_m2"], s["shell_g"]), fontsize=10, loc="left")
    ax.set_xlabel("Y [mm]  (퓨전 프레임: 옛 노즈 = 0, 날개 LE 335, CG 391)")
    tag = sys.argv[1] if len(sys.argv) > 1 else ""
    fig.tight_layout(); fig.savefig(out / ("pod_v5_profile%s.png" % tag), dpi=150); plt.close(fig)
    # STEP of the pod alone (build123d revolve) for the repo record
    try:
        import build123d as bd
        pts = [(float(yy), float(rr)) for yy, rr in st]
        with bd.BuildPart() as bp:
            with bd.BuildSketch(bd.Plane.XZ) as sk:
                with bd.BuildLine():
                    bd.Spline([(yy, rr) for yy, rr in pts])
                    bd.Line((Y_END, R_END), (Y_END, 0)); bd.Line((Y_END, 0), (Y_NOSE, 0))
                bd.make_face()
            bd.revolve(axis=bd.Axis.X)
        bd.export_step(bp.part, str(out / "pod_v5.step"))
        print("STEP volume %.1f cm3" % (bp.part.volume / 1000))
    except Exception as ex:
        print("STEP skipped:", ex)
    print(json.dumps(dict(stats=s, cg=cg), indent=1, ensure_ascii=False))
    print("wrote", out)

if __name__ == "__main__":
    main()
