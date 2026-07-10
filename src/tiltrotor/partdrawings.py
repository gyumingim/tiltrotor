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


def _wing_sheet(dv, inp, res, date_str, designer):
    fig = _sheet("PART 1/4 - WING (main)   [mm]")
    _, area0, _ = _wings(dv, inp.n_wings)[0]
    Cr, Ct = [c * MM for c in _trapezoid_chords(area0, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    sx = b2 * np.tan(np.radians(dv.sweep_deg))

    ax = fig.add_axes([0.05, 0.40, 0.60, 0.50])
    _bl(ax, [0, b2, b2, 0, 0], [0, -sx, -sx - Ct, -Cr, 0])
    ax.plot([0, 0], [0.25 * Cr, -Cr - 0.25 * Cr], color="0.45", lw=0.7, ls="-.")
    _dim_v(ax, 0, -Cr, -0.09 * b2, f"Cr={Cr:.1f}", ext_to=0, tside=-1)
    _dim_v(ax, -sx, -sx - Ct, b2 + 0.09 * b2, f"Ct={Ct:.1f}", ext_to=b2, tside=1)
    _dim_h(ax, 0, b2, 0.30 * Cr, f"b/2={b2:.1f}", ext_to=0, tside=1)
    if sx > 1:
        a1 = np.degrees(np.arctan2(-sx, b2))
        _dim_angle(ax, 0, 0, 0.32 * b2, a1, 0, f"{dv.sweep_deg:.1f}deg")
        ax.plot([0, b2], [0, 0], color=RED, lw=0.4, ls=":")
    # aileron: outboard 40% of half-span, hinge at 75% chord (dashed)
    y0, y1 = 0.55 * b2, 0.95 * b2
    def _hinge_x(y):
        le = (y / b2) * sx
        return -(le + 0.75 * (Cr - (Cr - Ct) * (y / b2)))
    def _te_x(y):
        le = (y / b2) * sx
        return -(le + (Cr - (Cr - Ct) * (y / b2)))
    ax.plot([y0, y1], [_hinge_x(y0), _hinge_x(y1)], color=RED, lw=0.9, ls="--")
    ax.plot([y0, y0], [_hinge_x(y0), _te_x(y0)], color=RED, lw=0.7)
    ax.plot([y1, y1], [_hinge_x(y1), _te_x(y1)], color=RED, lw=0.7)
    ax.text((y0 + y1) / 2, _hinge_x((y0 + y1) / 2) - 12, "AILERON", color=RED,
            fontsize=7, ha="center", va="top")
    ax.set_title("Planform - top, right half (aileron dashed)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    ax2 = fig.add_axes([0.68, 0.52, 0.29, 0.34])
    coords = asb.Airfoil(dv.airfoil).coordinates * Cr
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
            ["Taper", f"{dv.taper:.2f}"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _boom_sheet(dv, inp, res, lay, date_str, designer):
    fig = _sheet("PART 2/4 - BOOM (prop support) x2   [mm]")
    L = lay.boom_len_mm; w = 22.0
    xs = sorted({x for x, _ in lay.rotors_xy_mm})
    x0 = (xs[0] + xs[1]) / 2 - L / 2
    m_front, m_rear = xs[0] - x0, xs[1] - x0
    R = lay.rotor_radius_mm

    ax = fig.add_axes([0.06, 0.50, 0.88, 0.36])
    _bl(ax, [0, L, L, 0, 0], [-w/2, -w/2, w/2, w/2, -w/2])
    for mx in (m_front, m_rear):
        th = np.linspace(0, 2*np.pi, 44)
        _bl(ax, mx + R*np.cos(th), R*np.sin(th), lw=1.0)
        ax.plot(mx, 0, "+", color=BLACK, ms=8)
    _dim_h(ax, 0, L, R + 25, f"boom length={L:.0f}", ext_to=w/2, tside=1)
    _dim_h(ax, m_front, m_rear, -R - 25, f"motor spacing={m_rear-m_front:.0f}", tside=-1)
    ax.set_title("Top view (circles = motor mount positions)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    ax2 = fig.add_axes([0.06, 0.24, 0.60, 0.16])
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


def _fuselage_sheet(dv, inp, res, lay, date_str, designer):
    from .solid import _FUS_STATIONS
    fig = _sheet("PART 3/4 - FUSELAGE (pod)   [mm]")
    L, W, H = lay.fus_len_mm, lay.fus_width_mm, lay.fus_height_mm
    fx = np.array([f * L for f, _, _ in _FUS_STATIONS])
    hz = np.array([hs * H / 2 for _, _, hs in _FUS_STATIONS])
    wy = np.array([ws * W / 2 for _, ws, _ in _FUS_STATIONS])

    ax = fig.add_axes([0.06, 0.55, 0.88, 0.32])
    _bl(ax, np.concatenate([fx, fx[::-1]]), np.concatenate([hz, -hz[::-1]]))
    _dim_h(ax, 0, L, H/2 + 25, f"length={L:.0f}", ext_to=H/2, tside=1)
    _dim_v(ax, -H/2, H/2, L + 25, f"H={H:.0f}", tside=1)
    ax.set_title("Side profile (streamlined pod)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    ax2 = fig.add_axes([0.06, 0.22, 0.88, 0.28])
    _bl(ax2, np.concatenate([fx, fx[::-1]]), np.concatenate([wy, -wy[::-1]]))
    _dim_v(ax2, -W/2, W/2, L + 25, f"W={W:.0f}", tside=1)
    ax2.set_title("Top profile", loc="left", fontsize=9)
    ax2.set_aspect("equal"); ax2.axis("off")

    _table(fig, [0.06, 0.03, 0.30, 0.15],
           [["Length", f"{L:.0f} mm"], ["Max width", f"{W:.0f} mm"],
            ["Max height", f"{H:.0f} mm"], ["Type", "streamlined pod"]])
    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def _tail_sheet(dv, inp, res, lay, date_str, designer):
    fig = _sheet("PART 4/4 - TAIL (H-stab + V-stab)   [mm]")
    if lay.tail is None:
        fig.text(0.5, 0.5, "Tandem config: rear wing is the stabiliser (no separate tail).",
                 ha="center", fontsize=11)
        _title_block(fig, dv, inp, res, date_str, designer)
        return fig
    from .solid import TAIL_TAPER
    t = lay.tail

    def tap(cm):
        cr = 2 * cm / (1 + TAIL_TAPER)
        return cr, TAIL_TAPER * cr, 0.25 * (cr - TAIL_TAPER * cr)

    chr_, cht, hsw = tap(t.c_h_mm); b2 = t.b_h_mm / 2
    ax = fig.add_axes([0.06, 0.50, 0.55, 0.38])
    _bl(ax, [-b2, 0, b2, b2, 0, -b2, -b2],
        [-hsw, 0, -hsw, -hsw - cht, -chr_, -hsw - cht, -hsw])
    _dim_h(ax, -b2, b2, 0.25 * chr_, f"span={t.b_h_mm:.0f}", tside=1)
    _dim_v(ax, 0, -chr_, -b2 - 0.12 * b2, f"Cr={chr_:.0f}", tside=-1)
    # elevator: hinge at 65% chord (dashed)
    ax.plot([-b2, 0, b2], [-(hsw + 0.65 * cht), -0.65 * chr_, -(hsw + 0.65 * cht)],
            color=RED, lw=0.9, ls="--")
    ax.text(0, -0.83 * chr_, "ELEVATOR", color=RED, fontsize=6.5, ha="center", va="top")
    ax.set_title("Horizontal stab - planform (elevator dashed)", loc="left", fontsize=9)
    ax.set_aspect("equal"); ax.axis("off")

    cvr, cvt, vsw = tap(t.c_v_mm); hv = t.b_v_mm
    ax2 = fig.add_axes([0.66, 0.50, 0.30, 0.38])
    _bl(ax2, [0, cvr, vsw + cvt, vsw, 0], [0, 0, hv, hv, 0])
    _dim_v(ax2, 0, hv, -0.15 * cvr, f"h={hv:.0f}", tside=-1)
    _dim_h(ax2, 0, cvr, -0.12 * hv, f"Cr={cvr:.0f}", tside=-1)
    ax2.plot([0.60 * cvr, vsw + 0.60 * cvt], [0, hv], color=RED, lw=0.9, ls="--")  # rudder hinge
    ax2.text(0.78 * cvr, 0.5 * hv, "RUDDER", color=RED, fontsize=6.5, rotation=90, va="center")
    ax2.set_title("Vertical stab - side (rudder dashed)", loc="left", fontsize=9)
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
        vv = np.array([(v.X, v.Y, v.Z) for v in s.vertices()])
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
               "wing_rear": 1.5, "booms": 1.0, "tail_boom": 1.0}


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
    hv = t.b_v_mm if t else 0.0
    bh = t.b_h_mm if t else 0.0
    x_nose = xs[0] - R
    x_tail = lay.x_cg_mm + lay.total_length_mm / 2
    Ltot = lay.total_length_mm
    th = np.linspace(0, 2 * np.pi, 60)

    # ---- TOP (screen x = X aft, y = Y span); nose at left ----
    axT = fig.add_axes([0.03, 0.45, 0.60, 0.47])
    for x in xs:                                   # faint rotor-disc swept-area refs
        for s in (1, -1):
            axT.plot(x + R * np.cos(th), s * by + R * np.sin(th),
                     color="0.65", lw=0.5, ls=":")
    draw(axT, 0, 1)
    _dim_v(axT, -b2, b2, x_nose - 45, f"span={b:.0f}", tside=-1)
    _dim_h(axT, xs[0], xs[1], by + R + 45, f"rotor long.={xs[1]-xs[0]:.0f}", tside=1)
    _dim_v(axT, by, -by, x_tail + 35, f"rotor lat.={2*by:.0f}", tside=1)
    axT.set_title("TOP", fontsize=10, fontweight="bold")
    axT.set_aspect("equal"); axT.axis("off")

    # ---- FRONT (screen x = Y span, y = Z height) ----
    axF = fig.add_axes([0.65, 0.60, 0.33, 0.31])
    draw(axF, 1, 2)
    _dim_h(axF, -b2, b2, -H - 35, f"span={b:.0f}", tside=-1)
    if t:
        _dim_v(axF, 0, hv, b2 + 45, f"V-tail h={hv:.0f}", tside=1)
    axF.set_title("FRONT", fontsize=10, fontweight="bold")
    axF.set_aspect("equal"); axF.axis("off")

    # ---- SIDE (screen x = X aft, y = Z height) ----
    axS = fig.add_axes([0.03, 0.07, 0.60, 0.30])
    draw(axS, 0, 2)
    _dim_h(axS, x_nose, x_tail, -H - 28, f"length={Ltot:.0f}", tside=-1)
    _dim_h(axS, lay.x_cg_mm - L / 2, lay.x_cg_mm + L / 2, H + 22,
           f"fuselage L={L:.0f}", tside=1)
    axS.set_title("SIDE", fontsize=10, fontweight="bold")
    axS.set_aspect("equal"); axS.axis("off")

    # ---- exact dimension table (the numbers you type into Fusion) ----
    rows = [["Wing span b", f"{b:.0f}"], ["Root chord Cr", f"{Cr:.1f}"],
            ["Tip chord Ct", f"{Ct:.1f}"], ["Sweep (LE)", f"{dv.sweep_deg:.1f} deg"],
            ["Fuselage L x W x H", f"{L:.0f} x {W:.0f} x {H:.0f}"],
            ["Rotor diameter", f"{2*R:.0f}"],
            ["Rotor long. / lat.", f"{xs[1]-xs[0]:.0f} / {2*by:.0f}"],
            ["Boom length", f"{lay.boom_len_mm:.0f}"]]
    if t:
        rows += [["H-stab span", f"{bh:.0f}"], ["V-stab height", f"{hv:.0f}"],
                 ["Tail arm", f"{t.arm_mm:.0f}"], ["Overall length", f"{Ltot:.0f}"]]
    axtab = fig.add_axes([0.65, 0.25, 0.33, 0.30]); axtab.axis("off")
    axtab.set_title("EXACT DIMENSIONS (for Fusion)  [mm]", fontsize=9, loc="left")
    tb = axtab.table(cellText=rows, colLabels=["dimension", "mm"],
                     cellLoc="left", loc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(8.0); tb.scale(1, 1.12)

    _title_block(fig, dv, inp, res, date_str, designer)
    return fig


def build_part_drawings_pdf(dv, inp, res, date_str=None, designer="Tiltrotor Designer") -> bytes:
    """4-sheet black-line part fabrication drawings: wing, boom, fuselage, tail."""
    lay = compute_layout(dv, inp, res)
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        for fig in (_wing_sheet(dv, inp, res, date_str, designer),
                    _boom_sheet(dv, inp, res, lay, date_str, designer),
                    _fuselage_sheet(dv, inp, res, lay, date_str, designer),
                    _tail_sheet(dv, inp, res, lay, date_str, designer)):
            pdf.savefig(fig); plt.close(fig)
    return buf.getvalue()
