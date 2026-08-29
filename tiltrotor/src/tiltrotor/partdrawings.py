"""부품별 검정선 제작도면 (Part fabrication drawings — clean black line art).

Each part (wing, boom, fuselage, tail) on its own A4 sheet with precise
dimensions, drawn analytically from the design parameters (no silhouette /
shading). This is the "부품 제작도면" set you build each part from.
"""
from __future__ import annotations

import io

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
import aerosandbox as asb

from .export import (MM, RED, BLACK, _dim_h, _dim_v, _dim_angle, _title_block,
                     airfoil_geo, _wings)
from .geometry import _trapezoid_chords
from .layout import compute_layout
from . import weights


def _sheet(title):
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle(title, fontsize=13, fontweight="bold")
    return fig


def _bl(ax, xs, ys, lw=1.4):
    ax.plot(list(xs), list(ys), "-", color=BLACK, lw=lw, solid_capstyle="round")


def _table(fig, rect, rows):
    ax = fig.add_axes(rect); ax.axis("off")
    ax.table(cellText=rows, colLabels=["param", "value"], cellLoc="left",
             loc="center").scale(1, 1.3)


def _wing_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    from . import solid as _solid
    fig = _sheet("PART 1/4 - WING (main)   [mm]  (planform projected from solid)")
    if parts is None:
        parts = _solid.build_parts(dv, inp, res, lay)
    Cr, Ct = [c * MM for c in _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    sx = b2 * np.tan(np.radians(dv.sweep_deg))

    # ---- planform (full span): horizontal = Y (span), vertical = -X (aft down) ----
    ax = fig.add_axes([0.05, 0.44, 0.90, 0.46])
    for nm in ("wing", "wing_front", "wing_rear", "aileron_R", "aileron_L"):
        if nm not in parts:
            continue
        col = RED if "aileron" in nm else BLACK
        for poly in _solid_hulls(parts[nm], 1, 0):        # (y, x)
            ax.plot(poly[:, 0], -poly[:, 1], "-", color=col, lw=1.3,
                    solid_capstyle="round")
    _dim_h(ax, -b2, b2, 30, f"span={2*b2:.0f}", tside=1)
    _dim_v(ax, 0, -Cr, -b2 - 35, f"Cr={Cr:.1f}", tside=-1)
    _dim_v(ax, -sx, -sx - Ct, b2 + 35, f"Ct={Ct:.1f}", tside=1)
    if sx > 1:
        _dim_angle(ax, 0, 0, 0.34 * b2, np.degrees(np.arctan2(-sx, b2)), 0,
                   f"{dv.sweep_deg:.1f}deg")
        ax.plot([0, b2], [0, 0], color=RED, lw=0.4, ls=":")
    if "aileron_R" in parts:
        ax.text(0.75 * b2, -1.05 * Cr, "AILERON (red)", color=RED, fontsize=7,
                ha="center", va="top")
    ax.set_title("Planform, full span (control surface in red)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    # ---- root airfoil section (analytic from coordinates — exact) ----
    ax2 = fig.add_axes([0.20, 0.31, 0.55, 0.11])
    from .airfoils import resolve
    coords = resolve(dv.airfoil).coordinates * Cr
    g = airfoil_geo(dv.airfoil)
    _bl(ax2, coords[:, 0], coords[:, 1], lw=1.1)
    ax2.plot([0, Cr], [0, 0], color="0.45", lw=0.6, ls="-.")
    tmax = g["t_c"] * Cr; xt = g["x_t"] * Cr
    _dim_h(ax2, 0, Cr, -0.9 * tmax - 10, f"chord={Cr:.1f}", tside=-1)
    ax2.annotate("", (xt, tmax / 2), (xt, -tmax / 2),
                 arrowprops=dict(arrowstyle="<|-|>", color=RED, lw=0.8, mutation_scale=7))
    ax2.text(xt + 6, 0, f"t={tmax:.1f}", color=RED, fontsize=7.5, va="center")
    ax2.set_title(f"Root section: {dv.airfoil.upper()}", loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.05, 0.06, 0.34, 0.26],
           [["Airfoil", dv.airfoil], ["Root chord Cr", f"{Cr:.1f} mm"],
            ["Tip chord Ct", f"{Ct:.1f} mm"], ["Full span b", f"{2*b2:.1f} mm"],
            ["Sweep LE", f"{dv.sweep_deg:.1f} deg"], ["Tip twist", f"{dv.twist_deg:.1f} deg"],
            ["Taper", f"{dv.taper:.2f}"],
            ["Main spar socket", "8.0 mm carbon @ 30% chord"],
            ["Anti-rotation pin", "3.0 mm carbon @ 68% chord"],
            ["Panel retention", "M3 from underside into heat-set insert"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _boom_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    from . import solid as _solid
    fig = _sheet("PART 2/4 - BOOM (prop support) x2   [mm]  (outline projected from solid)")
    if parts is None:
        parts = _solid.build_parts(dv, inp, res, lay)
    L = lay.boom_len_mm; w = 22.0
    xs = sorted({x for x, _ in lay.rotors_xy_mm})
    x0 = (xs[0] + xs[1]) / 2 - L / 2
    m_front, m_rear = xs[0] - x0, xs[1] - x0
    R = lay.rotor_radius_mm
    booms = parts.get("booms")
    one = booms.solids()[0] if booms else None      # a single boom, at +boom_y
    by = lay.boom_y_mm

    ax = fig.add_axes([0.06, 0.50, 0.88, 0.36])
    if one is not None:
        for poly in _shifted(one, 0, 1, dx=-x0, dy=-by):      # top (x, y) centred
            _bl(ax, poly[:, 0], poly[:, 1])
    else:
        _bl(ax, [0, L, L, 0, 0], [-w/2, -w/2, w/2, w/2, -w/2])
    for mx in (m_front, m_rear):
        th = np.linspace(0, 2*np.pi, 44)
        _bl(ax, mx + R*np.cos(th), R*np.sin(th), lw=1.0)      # motor swept-disc ref
        ax.plot(mx, 0, "+", color=BLACK, ms=8)
    _dim_h(ax, 0, L, R + 25, f"boom length={L:.0f}", ext_to=w/2, tside=1)
    _dim_h(ax, m_front, m_rear, -R - 25, f"motor spacing={m_rear-m_front:.0f}", tside=-1)
    ax.set_title("Top view (circles = motor mount / rotor-disc positions)",
                 loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    ax2 = fig.add_axes([0.06, 0.24, 0.60, 0.16])
    if one is not None:
        for poly in _shifted(one, 0, 2, dx=-x0):              # side (x, z)
            _bl(ax2, poly[:, 0], poly[:, 1])
    else:
        _bl(ax2, [0, L, L, 0, 0], [-w/2, -w/2, w/2, w/2, -w/2])
    _dim_v(ax2, -w/2, w/2, L + 30, f"{w:.0f}", tside=1)
    ax2.set_title("Side view (section 22x22)", loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.70, 0.10, 0.26, 0.22],
           [["Boom length", f"{L:.0f} mm"], ["Section", "22 x 22 mm"],
            ["Motor spacing", f"{m_rear-m_front:.0f} mm"],
            ["Lateral offset", f"{lay.boom_y_mm:.0f} mm"], ["Qty", "2 (L/R)"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _shifted(part, ix, iy, dx=0.0, dy=0.0):
    """Projected hull outline(s) of a part, translated by (dx, dy) in the view."""
    return [poly + np.array([dx, dy]) for poly in _solid_hulls(part, ix, iy)]


def _fuselage_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    from . import solid as _solid
    fig = _sheet("PART 3/4 - FUSELAGE (pod)   [mm]  (outline projected from solid)")
    L, W, H = lay.fus_len_mm, lay.fus_width_mm, lay.fus_height_mm
    fus = (parts or {}).get("fuselage") or _solid._fuselage(lay)
    x0 = lay.x_cg_mm - L / 2          # nose x in the assembly frame -> shift to 0

    ax = fig.add_axes([0.06, 0.55, 0.88, 0.32])
    for poly in _shifted(fus, 0, 2, dx=-x0):        # side: (x, z), nose at 0
        _bl(ax, poly[:, 0], poly[:, 1])
    _dim_h(ax, 0, L, H / 2 + 25, f"length={L:.0f}", ext_to=H / 2, tside=1)
    _dim_v(ax, -H / 2, H / 2, L + 25, f"H={H:.0f}", tside=1)
    ax.set_title("Side profile (streamlined pod)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    ax2 = fig.add_axes([0.06, 0.22, 0.88, 0.28])
    for poly in _shifted(fus, 0, 1, dx=-x0):        # top: (x, y), nose at 0
        _bl(ax2, poly[:, 0], poly[:, 1])
    _dim_v(ax2, -W / 2, W / 2, L + 25, f"W={W:.0f}", tside=1)
    ax2.set_title("Top profile", loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.06, 0.03, 0.30, 0.15],
           [["Length", f"{L:.0f} mm"], ["Max width", f"{W:.0f} mm"],
            ["Max height", f"{H:.0f} mm"], ["Type", "streamlined pod"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _tandem_fin_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    """PART 4/4 for a TANDEM: the fin and the boom that carries it.

    This sheet used to read "Tandem config: rear wing is the stabiliser (no separate
    tail)." That was true until 2026-08-29 and then stopped being true: the tandem has a
    fin the analysis sizes (V_V matched to the monoplane's), `mission` charges 166 g for,
    the BOM lists and `solid` draws. A builder holding the parts list and this sheet
    would have found the list asking for a 240x240 mm fin and the drawing saying there
    isn't one.
    """
    from . import solid as _solid
    from .layout import tandem_fin
    fig = _sheet("PART 4/4 - FIN + TAIL BOOM (tandem)   [mm]  (projected from solid)")
    if not (inp.add_tail and int(getattr(inp, "n_wings", 1)) == 2):
        fig.text(0.5, 0.5, "No tail surfaces on this configuration.",
                 ha="center", fontsize=11)
        _title_block(fig, dv, inp, res, date_str, designer)
        return fig
    if parts is None:
        parts = _solid.build_parts(dv, inp, res, lay)
    fin = tandem_fin(dv, inp, res.battery_kg)
    from .solid import TAIL_TAPER
    cvr = 2 * fin.c_v_mm / (1 + TAIL_TAPER)
    cvt = TAIL_TAPER * cvr
    x0 = fin.x_le_mm

    # ---- fin, side view: screen x = (X - fin LE), y = Z ----
    ax = fig.add_axes([0.06, 0.50, 0.55, 0.38])
    for s_ in (parts["fin"].solids() if "fin" in parts else []):
        for poly in _solid_hulls(s_, 0, 2):
            ax.plot(poly[:, 0] - x0, poly[:, 1], "-", color=BLACK, lw=1.3)
    _dim_v(ax, 0, fin.b_v_mm, -0.45 * cvr, f"height={fin.b_v_mm:.0f}", tside=-1)
    _dim_h(ax, 0, cvr, -0.16 * fin.b_v_mm, f"root chord={cvr:.0f}", tside=-1)
    ax.set_title("Fin - side view (NACA0012, taper "
                 f"{TAIL_TAPER:.1f})", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    # ---- boom, side view: screen x = X, y = Z ----
    ax2 = fig.add_axes([0.06, 0.34, 0.90, 0.13])
    for nm in ("tail_boom", "fin"):
        for s_ in (parts[nm].solids() if nm in parts else []):
            for poly in _solid_hulls(s_, 0, 2):
                ax2.plot(poly[:, 0], poly[:, 1], "-", color=BLACK,
                         lw=1.0 if nm == "tail_boom" else 1.3)
    _dim_h(ax2, fin.x_rear_te_mm, fin.x_rear_te_mm + fin.boom_len_mm,
           -0.9 * fin.b_v_mm, f"boom={fin.boom_len_mm:.0f}", tside=-1)
    ax2.set_title("Boom + fin in place - side view (X aft of front-wing LE)",
                  loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.06, 0.06, 0.42, 0.24],
           [["Fin height b_v", f"{fin.b_v_mm:.0f} mm"],
            ["Fin root/tip chord", f"{cvr:.0f} / {cvt:.0f} mm"],
            ["Fin area S_v", f"{fin.S_v_m2 * 1e4:.0f} cm2"],
            ["Airfoil", "NACA0012"],
            ["Fin LE (aft of front-wing LE)", f"{fin.x_le_mm:.0f} mm"],
            ["Fin arm (CG -> AC)", f"{fin.arm_mm:.0f} mm"],
            ["Tail volume V_V", f"{fin.V_V:.3f}"],
            ["Boom length", f"{fin.boom_len_mm:.0f} mm"],
            ["Boom OD", f"{weights.BOOM_CARBON_OD_MM:.0f} mm"],
            ["Fin / boom mass", f"{fin.fin_mass_kg * 1000:.0f} / "
                                f"{fin.boom_mass_kg * 1000:.0f} g"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _tail_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    from . import solid as _solid
    if lay.tail is None:
        return _tandem_fin_sheet(dv, inp, res, lay, date_str, designer, parts)
    fig = _sheet("PART 4/4 - TAIL (H-stab + V-stab)   [mm]  (projected from solid)")
    from .solid import TAIL_TAPER
    if parts is None:
        parts = _solid.build_parts(dv, inp, res, lay)
    t = lay.tail
    x_ac = lay.tail_x_ac_mm

    def tap(cm):
        cr = 2 * cm / (1 + TAIL_TAPER)
        return cr, TAIL_TAPER * cr
    chr_, cht = tap(t.c_h_mm); b2 = t.b_h_mm / 2
    cvr, cvt = tap(t.c_v_mm); hv = t.b_v_mm

    def is_horizontal(s):                       # H-stab spans Y; V-stab spans Z
        bb = s.bounding_box()
        return bb.size.Y >= bb.size.Z

    # ---- H-stab planform (top): horizontal = Y, vertical = -(X - x_ac) ----
    ax = fig.add_axes([0.06, 0.50, 0.55, 0.38])
    for nm in ("tail", "elevator"):
        col = RED if nm == "elevator" else BLACK
        for s in (parts[nm].solids() if nm in parts else []):
            if not is_horizontal(s):
                continue
            for poly in _solid_hulls(s, 1, 0):
                ax.plot(poly[:, 0], -(poly[:, 1] - x_ac), "-", color=col, lw=1.2)
    _dim_h(ax, -b2, b2, 0.3 * chr_, f"span={t.b_h_mm:.0f}", tside=1)
    ax.text(0, -0.9 * chr_, "ELEVATOR (red)", color=RED, fontsize=6.5, ha="center", va="top")
    ax.set_title("Horizontal stab - planform (elevator red)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    # ---- V-stab side: horizontal = (X - x_ac), vertical = Z ----
    ax2 = fig.add_axes([0.66, 0.50, 0.30, 0.38])
    for nm in ("tail", "rudder"):
        col = RED if nm == "rudder" else BLACK
        for s in (parts[nm].solids() if nm in parts else []):
            if is_horizontal(s):
                continue
            for poly in _solid_hulls(s, 0, 2):
                ax2.plot(poly[:, 0] - x_ac, poly[:, 1], "-", color=col, lw=1.2)
    _dim_v(ax2, 0, hv, -0.55 * cvr, f"h={hv:.0f}", tside=-1)
    ax2.text(0.15 * cvr, 0.5 * hv, "RUDDER (red)", color=RED, fontsize=6.5,
             rotation=90, va="center")
    ax2.set_title("Vertical stab - side (rudder red)", loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.06, 0.06, 0.42, 0.30],
           [["H-stab span", f"{t.b_h_mm:.0f} mm"], ["H root/tip", f"{chr_:.0f} / {cht:.0f} mm"],
            ["V-stab height", f"{t.b_v_mm:.0f} mm"], ["V root/tip", f"{cvr:.0f} / {cvt:.0f} mm"],
            ["Airfoil", "NACA0012"], ["Tail arm", f"{t.arm_mm:.0f} mm"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _solid_hulls(part, ix, iy):
    """Per-solid convex-hull outline of a part in the (ix,iy) projection plane.

    Uses the REAL solid's vertices (build123d), so every line is a true outline
    of the 3D model — the drawing cannot silently disagree with the CAD/STL. All
    the aircraft's bodies are convex (fuselage, wing, blades, stabs), so the hull
    equals the exact silhouette; the aileron/elevator/rudder are separate solids
    and draw as their own outlines."""
    from scipy.spatial import ConvexHull
    out = []
    for s in part.solids():
        try:                                    # tessellated surface points: a
            verts, _ = s.tessellate(0.8)        # loft's topological vertices sit
            vv = np.array([(v.X, v.Y, v.Z) for v in verts])   # only at end caps,
        except Exception:                        # missing the curved mid-body, so
            vv = np.array([(v.X, v.Y, v.Z) for v in s.vertices()])  # tessellate.
        if len(vv) < 3:
            continue
        p = vv[:, [ix, iy]]
        if np.ptp(p[:, 0]) < 1e-6 or np.ptp(p[:, 1]) < 1e-6:
            continue
        try:
            poly = p[ConvexHull(p).vertices]
            out.append(np.vstack([poly, poly[:1]]))
        except Exception:
            pass
    return out


_CTRL_PARTS = {"aileron_R", "aileron_L", "elevator", "rudder"}
_LW_BY_PART = {"wing": 1.5, "fuselage": 1.5, "tail": 1.4, "wing_front": 1.5,
               "wing_rear": 1.5, "booms": 1.0, "tail_boom": 1.0,
               "fin": 1.4}


def _cg_marker(ax, x, y, r=14.0):
    """Standard CG symbol (circle + crosshair) at (x, y)."""
    th = np.linspace(0, 2 * np.pi, 48)
    ax.plot(x + r * np.cos(th), y + r * np.sin(th), color=BLACK, lw=0.9)
    ax.plot([x - r, x + r], [y, y], color=BLACK, lw=0.9)
    ax.plot([x, x], [y - r, y + r], color=BLACK, lw=0.9)
    ax.text(x, y + r + 6, "CG", color=BLACK, fontsize=7, ha="center", va="bottom")


def assembly_3view_sheet(dv, inp, res, lay, date_str, designer, parts=None):
    """Whole-aircraft 3-view PROJECTED FROM THE ACTUAL SOLID + exact dimension table.

    Each line is a convex-hull outline of a real 3D body (not an independent
    sketch), so the drawing is guaranteed to match the STEP/STL model. Control
    surfaces are drawn in red. A numeric table gives every key dimension for
    re-drawing in Fusion."""
    from . import solid as _solid
    fig = _sheet("TILTROTOR - 3-VIEW (projected from actual solid; "
                 "black=structure, red=control surfaces)   [mm]")
    if parts is None:
        parts = _solid.build_parts(dv, inp, res, lay)

    def draw(ax, ix, iy):
        for nm, p in parts.items():
            col = RED if nm in _CTRL_PARTS else BLACK
            lw = _LW_BY_PART.get(nm, 0.9)
            for poly in _solid_hulls(p, ix, iy):
                ax.plot(poly[:, 0], poly[:, 1], "-", color=col, lw=lw,
                        solid_capstyle="round")

    Cr, Ct = [c * MM for c in _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    b = dv.span_m * MM
    L, W, H = lay.fus_len_mm, lay.fus_width_mm, lay.fus_height_mm
    xs = sorted({x for x, _ in lay.rotors_xy_mm})
    by, R = lay.boom_y_mm, lay.rotor_radius_mm
    t = lay.tail
    _fin = None
    if t is None and int(getattr(inp, "n_wings", 1)) == 2 and inp.add_tail:
        from .layout import tandem_fin
        _fin = tandem_fin(dv, inp, res.battery_kg)
    hv = t.b_v_mm if t else (_fin.b_v_mm if _fin else 0.0)
    bh = t.b_h_mm if t else 0.0
    x_nose = xs[0] - R
    x_tail = lay.x_cg_mm + lay.total_length_mm / 2
    Ltot = lay.total_length_mm
    cg_x = lay.cg_actual_mm
    MAC = dv.mean_chord_m * MM
    th = np.linspace(0, 2 * np.pi, 60)

    # ---- TOP (screen x = X aft, y = Y span); nose at left ----
    axT = fig.add_axes([0.03, 0.45, 0.60, 0.47])
    for x in xs:                                   # faint rotor-disc swept-area refs
        for s in (1, -1):
            axT.plot(x + R * np.cos(th), s * by + R * np.sin(th),
                     color="0.65", lw=0.5, ls=":")
    draw(axT, 0, 1)
    _cg_marker(axT, cg_x, 0)
    _dim_v(axT, -b2, b2, x_nose - 45, f"span={b:.0f}", tside=-1)
    _dim_h(axT, xs[0], xs[1], by + R + 45, f"rotor long.={xs[1]-xs[0]:.0f}", tside=1)
    _dim_v(axT, by, -by, x_tail + 35, f"rotor lat.={2*by:.0f}", tside=1)
    _dim_h(axT, x_nose, cg_x, -b2 - 30, f"nose->CG={cg_x-x_nose:.0f}", tside=-1)
    axT.set_title("TOP", fontsize=10, fontweight="bold")
    axT.set_aspect("equal"); axT.axis("off")

    # ---- FRONT (screen x = Y span, y = Z height) ----
    axF = fig.add_axes([0.65, 0.60, 0.33, 0.31])
    draw(axF, 1, 2)
    _dim_h(axF, -b2, b2, -H - 35, f"span={b:.0f}", tside=-1)
    if hv > 0:
        _dim_v(axF, 0, hv, b2 + 45, f"V-tail h={hv:.0f}", tside=1)
    axF.set_title("FRONT", fontsize=10, fontweight="bold")
    axF.set_aspect("equal"); axF.axis("off")

    # ---- SIDE (screen x = X aft, y = Z height) ----
    axS = fig.add_axes([0.03, 0.07, 0.60, 0.30])
    draw(axS, 0, 2)
    _cg_marker(axS, cg_x, 0)
    _dim_h(axS, x_nose, x_tail, -H - 28, f"length={Ltot:.0f}", tside=-1)
    _dim_h(axS, lay.x_cg_mm - L / 2, lay.x_cg_mm + L / 2, H + 22,
           f"fuselage L={L:.0f}", tside=1)
    axS.set_title("SIDE", fontsize=10, fontweight="bold")
    axS.set_aspect("equal"); axS.axis("off")

    # ---- exact dimension table (the numbers you type into Fusion) ----
    rows = [["Wing span b", f"{b:.0f}"], ["Root chord Cr", f"{Cr:.1f}"],
            ["Tip chord Ct", f"{Ct:.1f}"], ["Mean aero chord (MAC)", f"{MAC:.1f}"],
            ["Sweep (LE) / twist", f"{dv.sweep_deg:.1f} / {dv.twist_deg:.1f} deg"],
            ["Fuselage L x W x H", f"{L:.0f} x {W:.0f} x {H:.0f}"],
            ["Rotor diameter", f"{2*R:.0f}"],
            ["Rotor long. / lat.", f"{xs[1]-xs[0]:.0f} / {2*by:.0f}"],
            ["Rotor hub X (fr/rr)*", f"{xs[0]:.0f} / {xs[1]:.0f}"],
            ["CG (aft of wing LE)*", f"{cg_x:.0f}"],
            ["Boom length", f"{lay.boom_len_mm:.0f}"]]
    if t:
        rows += [["H-stab span", f"{bh:.0f}"], ["V-stab height", f"{hv:.0f}"],
                 ["Tail arm (CG->AC)", f"{t.arm_mm:.0f}"], ["Overall length", f"{Ltot:.0f}"]]
    elif _fin is not None:
        rows += [["Fin height", f"{hv:.0f}"], ["Fin LE*", f"{_fin.x_le_mm:.0f}"],
                 ["Fin arm (CG->AC)", f"{_fin.arm_mm:.0f}"],
                 ["Tail boom length", f"{_fin.boom_len_mm:.0f}"],
                 ["Overall length", f"{Ltot:.0f}"]]
    axtab = fig.add_axes([0.65, 0.245, 0.33, 0.315]); axtab.axis("off")
    axtab.set_title("EXACT DIMENSIONS (for Fusion)  [mm]   *aft of wing LE",
                    fontsize=8.5, loc="left")
    tb = axtab.table(cellText=rows, colLabels=["dimension", "mm"],
                     cellLoc="left", loc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(7.5); tb.scale(1, 1.02)

    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def build_part_drawings_pdf(dv, inp, res, date_str=None, designer="Tiltrotor Designer") -> bytes:
    """4-sheet part fabrication drawings (outlines projected from the solid model):
    wing, boom, fuselage, tail. The solid is built once and shared across sheets."""
    from . import solid as _solid
    lay = compute_layout(dv, inp, res)
    parts = _solid.build_parts(dv, inp, res, lay)
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        for fig in (_wing_sheet(dv, inp, res, lay, date_str, designer, parts),
                    _boom_sheet(dv, inp, res, lay, date_str, designer, parts),
                    _fuselage_sheet(dv, inp, res, lay, date_str, designer, parts),
                    _tail_sheet(dv, inp, res, lay, date_str, designer, parts)):
            pdf.savefig(fig); plt.close(fig)
    return buf.getvalue()
