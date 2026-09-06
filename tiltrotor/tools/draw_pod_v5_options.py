# -*- coding: utf-8 -*-
"""Pod profile options: current v3 (Ø100.6 x 650) vs. v5 candidates with a longer nose, one G2 spline, bigger spinner.

Side-by-side profiles + drag (Raymer form factor, Prandtl-Schlichting Cf), PLA shell mass (1.2 mm) and CG shift.
Frame: x aft from the *current* nose (mm); the v5 nose extends to negative x so wing / booms / tail / motor do not move.
"""
import math, json, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.interpolate import PchipInterpolator
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False

R = 50.3                     # pod radius (set by the 90 mm FC board + 3 mm clearance + 1.2 mm wall)
R_END = 30.45                # tail ring (M5015 Ø58.5 + 2.4)
TAIL0, L0 = 400.0, 650.0     # current tail start / pod end
WING_LE, CG, CHORD = 335.0, 391.0, 200.0
V, NU, RHO = 15.0, 1.46e-5, 1.225
M_TOTAL_G = 4290.0
PLA = 1.24e-3                # g/mm3
WALL = 1.2

def hermite_tail(x, x0, x1, r0, r1, slope1_deg=6.0):
    """cubic Hermite from (x0, r0, slope 0) to (x1, r1, slope -tan(slope1))"""
    t = (x - x0) / (x1 - x0); h = x1 - x0
    m1 = -math.tan(math.radians(slope1_deg)) * h
    return (2*t**3 - 3*t**2 + 1)*r0 + (t**3 - 2*t**2 + t)*0 + (-2*t**3 + 3*t**2)*r1 + (t**3 - t**2)*m1

def profile_v3(x):
    """current: ellipse nose 120, cylinder 120-400, cubic tail 400-650"""
    x = np.asarray(x, float); r = np.full_like(x, R)
    n = x < 120.0;  r[n] = R * np.sqrt(np.clip(1 - ((120.0 - x[n]) / 120.0)**2, 0, 1))
    t = x > TAIL0;  r[t] = hermite_tail(x[t], TAIL0, L0, R, R_END)
    return r

def make_v5(nose_len, bulge=0.6):
    """nose ellipse of length nose_len ending at x=-(nose_len-120) ... one PCHIP spline through stations so the
    surface is curvature-continuous (no visible 'pipe with caps' tangent lines). Wing/tail/motor stay where they are."""
    x_nose = 120.0 - nose_len                      # new nose tip (negative = ahead of the current nose)
    xs, rs = [], []
    for xx in np.linspace(120.0, TAIL0, 9):        # mid: 0.6 mm bulge peaking mid-way -> hides the cylinder tangent lines
        k = (xx - 120.0) / (TAIL0 - 120.0)
        xs.append(xx); rs.append(R + bulge * math.sin(math.pi * k))
    for xx in np.linspace(TAIL0, L0, 12)[1:]:      # same cubic tail as v3
        xs.append(xx); rs.append(hermite_tail(xx, TAIL0, L0, R, R_END))
    f = PchipInterpolator(np.array(xs), np.array(rs))
    def prof(x):
        x = np.asarray(x, float); r = np.zeros_like(x)
        n = (x >= x_nose) & (x < 120.0)            # exact ellipse nose (vertical tangent at the tip, tip radius R^2/a)
        r[n] = R * np.sqrt(np.clip(1 - ((120.0 - x[n]) / nose_len)**2, 0, 1))
        ok = (x >= 120.0) & (x <= L0); r[ok] = f(x[ok]); return np.clip(r, 0, None)
    return prof, x_nose

def stats(prof, x0, x1, name):
    x = np.linspace(x0, x1, 4001); r = prof(x); dr = np.gradient(r, x)
    ds = np.sqrt(1 + dr**2)
    area = np.trapezoid(2*np.pi*r*ds, x)                       # mm2 wetted
    vol = np.trapezoid(np.pi*r**2, x)                          # mm3 enclosed
    L = x1 - x0; d = 2*R; f = L / d
    Re = V * L*1e-3 / NU; Cf = 0.455 / math.log10(Re)**2.58
    FF = 1 + 60/f**3 + f/400                                   # Raymer subsonic body
    Dq = Cf * FF * area*1e-6                                   # m2
    mass = area * WALL * PLA                                   # g, shell only
    xc = np.trapezoid(2*np.pi*r*ds*x, x) / area                # shell centroid
    tip_r = None
    return dict(name=name, L=L, fineness=f, wetted_cm2=area/100, vol_cm3=vol/1000, Cf=Cf, FF=FF, Dq_m2=Dq,
                shell_g=mass, shell_xc=xc, nose_x=x0)

def main():
    out = Path(__file__).resolve().parents[1] / "outputs" / "pod_v5_options"; out.mkdir(parents=True, exist_ok=True)
    cands = [("v3 현재  (노즈 120 = 1.2 D)", profile_v3, 0.0, None)]
    for nl in (250.0, 300.0):
        p, x0 = make_v5(nl); cands.append(("v5 노즈 %d = %.1f D" % (nl, nl / (2*R)), p, x0, nl))
    res = []
    for name, p, x0, nl in cands:
        s = stats(p, x0, L0, name)
        s["dCG_mm"] = 0.0
        res.append(s)
    base = res[0]
    for s in res[1:]:
        dm = s["shell_g"] - base["shell_g"]
        # extra shell mass sits ahead: CG shift of the whole aircraft
        m_new = M_TOTAL_G + dm
        s["dCG_mm"] = (dm * s["shell_xc"] - dm * CG) / m_new if dm else 0.0
        # more exact: cg' = (M*CG + m_added*x_added)/(M+m_added) with x_added the centroid of the *added* shell
        x_add = (s["shell_g"]*s["shell_xc"] - base["shell_g"]*base["shell_xc"]) / dm
        s["x_added_centroid"] = x_add
        s["dCG_mm"] = (M_TOTAL_G*CG + dm*x_add) / m_new - CG
        s["dDq_pct_pod"] = 100 * (s["Dq_m2"] / base["Dq_m2"] - 1)
    # ---- figure ----
    fig, axes = plt.subplots(len(cands), 1, figsize=(13, 3.1*len(cands)), sharex=True)
    for ax, (name, p, x0, nl), s in zip(axes, cands, res):
        x = np.linspace(x0, L0, 800); r = p(x)
        ax.fill_between(x, -r, r, color="#cfd8dc", zorder=1); ax.plot(x, r, "k", lw=1.2); ax.plot(x, -r, "k", lw=1.2)
        # wing root (SD7062 c200, +3 deg) simplified as its chord line at the shoulder
        ax.plot([WING_LE, WING_LE + CHORD], [50.3 - 12.7, 50.3 - 12.7 - 10.5], color="#1565c0", lw=6, alpha=.5, solid_capstyle="butt")
        ax.plot([CG], [0], marker="o", color="#c62828", ms=7); ax.text(CG, 8, "CG", color="#c62828", ha="center", fontsize=9)
        # motor (recessed 36) + hub + spinner
        ax.add_patch(plt.Rectangle((L0 - 36, -29.2), 36, 58.5, fc="#90a4ae", ec="k", lw=.6))
        sp_r = 15.0 if nl is None else 22.5
        ax.add_patch(plt.Rectangle((L0 + 2, -sp_r), 12, 2*sp_r, fc="#616161", ec="k", lw=.6))
        ax.add_patch(plt.Polygon([[L0 + 14, sp_r], [L0 + 14, -sp_r], [L0 + 14 + (35 if nl is None else 60), 0]], fc="#616161", ec="k", lw=.6))
        ax.plot([L0 + 8, L0 + 8], [-228.6, 228.6], color="#37474f", lw=2, alpha=.4)   # 18 in prop line
        ax.set_aspect("equal"); ax.set_ylim(-70, 70); ax.grid(alpha=.25)
        ax.set_title("%s  |  길이 %.0f, 세장비 %.1f, 젖은면적 %.0f cm², D/q %.5f m² (%+.0f %%), 껍질 %.0f g, CG 이동 %+.1f mm" % (
            name, s["L"], s["fineness"], s["wetted_cm2"], s["Dq_m2"], s.get("dDq_pct_pod", 0), s["shell_g"], s["dCG_mm"]), fontsize=10, loc="left")
        ax.axvline(x0, color="k", lw=.5, ls=":"); ax.text(x0, -62, "노즈 x=%.0f" % x0, fontsize=8, ha="left")
        ax.axvline(120, color="#999", lw=.5, ls=":"); ax.axvline(TAIL0, color="#999", lw=.5, ls=":")
    axes[-1].set_xlabel("x [mm]  (현재 노즈 = 0, 날개 LE 335, CG 391, 모터 링 650 — 날개·붐·꼬리·모터는 그대로)")
    tag = sys.argv[1] if len(sys.argv) > 1 else ""      # versioned name: the previous PNG may be open in a viewer
    png = out / ("pod_profiles_v3_vs_v5%s.png" % tag)
    fig.tight_layout(); fig.savefig(png, dpi=150); plt.close(fig)
    (out / "pod_v5_options.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    for s in res:
        print("%-28s L %4.0f f %.2f  wet %5.0f cm2  Cf %.5f FF %.3f  D/q %.5f m2 (%+.0f%% pod)  shell %3.0f g  dCG %+.1f mm" % (
            s["name"], s["L"], s["fineness"], s["wetted_cm2"], s["Cf"], s["FF"], s["Dq_m2"], s.get("dDq_pct_pod", 0), s["shell_g"], s["dCG_mm"]))
    print("wrote", png)

if __name__ == "__main__":
    main()
