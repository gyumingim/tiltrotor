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


def assembly_3view_sheet(dv, inp, res, lay, date_str, designer):
    """Whole-aircraft 3-view as clean BLACK line art (replaces blue silhouette)."""
    from .solid import _FUS_STATIONS, TAIL_TAPER
    fig = _sheet("TILTROTOR - 3-VIEW ASSEMBLY (black line)   [mm]")
    _, area0, _ = _wings(dv, inp.n_wings)[0]
    Cr, Ct = [c * MM for c in _trapezoid_chords(area0, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    sx = b2 * np.tan(np.radians(dv.sweep_deg))
    L, W, H = lay.fus_len_mm, lay.fus_width_mm, lay.fus_height_mm
    fx0 = lay.x_cg_mm - L / 2
    fx = np.array([fx0 + f * L for f, _, _ in _FUS_STATIONS])
    wy = np.array([ws * W / 2 for _, ws, _ in _FUS_STATIONS])
    hz = np.array([hs * H / 2 for _, _, hs in _FUS_STATIONS])
    xs = sorted({x for x, _ in lay.rotors_xy_mm}); by = lay.boom_y_mm; R = lay.rotor_radius_mm
    t = lay.tail
    if t is not None:
        chr_ = 2 * t.c_h_mm / (1 + TAIL_TAPER); cht = TAIL_TAPER * chr_; hsw = 0.25 * (chr_ - cht)
        tb2 = t.b_h_mm / 2; tx = lay.tail_x_ac_mm - 0.25 * chr_
        cvr = 2 * t.c_v_mm / (1 + TAIL_TAPER); cvt = TAIL_TAPER * cvr; vsw = 0.25 * (cvr - cvt)
        hv = t.b_v_mm; vx = lay.tail_x_ac_mm - 0.25 * cvr
    th = np.linspace(0, 2 * np.pi, 44)

    # ---- TOP: screen x = Y(lateral), y = -X(aft) ----
    ax = fig.add_axes([0.04, 0.46, 0.56, 0.46])
    _bl(ax, [-b2, 0, b2, b2, 0, -b2, -b2], [-sx, 0, -sx, -sx - Ct, -Cr, -sx - Ct, -sx])
    _bl(ax, np.concatenate([wy, -wy[::-1]]), -np.concatenate([fx, fx[::-1]]))
    for s in (1, -1):
        _bl(ax, [s*by-11, s*by+11, s*by+11, s*by-11, s*by-11],
            [-(xs[0]-R), -(xs[0]-R), -(xs[1]+R), -(xs[1]+R), -(xs[0]-R)], lw=0.8)
        for x in xs:
            _bl(ax, s*by + R*np.cos(th), -x + R*np.sin(th), lw=0.8)
    if t is not None:
        _bl(ax, [0, 0], [-(fx0 + L - 30), -tx], lw=0.9)   # tail boom (connects to fuselage)
        _bl(ax, [-tb2, 0, tb2, tb2, 0, -tb2, -tb2],
            [-(tx+hsw), -tx, -(tx+hsw), -(tx+hsw+cht), -(tx+chr_), -(tx+hsw+cht), -(tx+hsw)], lw=1.0)
        _bl(ax, [0, 0], [-vx, -(vx+cvr)], lw=1.2)     # V-stab edge-on
    _dim_h(ax, -b2, b2, 0.22 * Cr, f"span={2*b2:.0f}", tside=1)
    ax.set_title("TOP", loc="center", fontsize=10, fontweight="bold")
    ax.set_aspect("equal"); ax.axis("off")

    # ---- FRONT: screen x = Y, y = Z ----
    ax2 = fig.add_axes([0.62, 0.60, 0.34, 0.30])
    _bl(ax2, np.concatenate([wy, -wy[::-1]]), np.concatenate([hz, -hz[::-1]]))  # fus ellipse-ish
    _bl(ax2, [-b2, b2], [0, 0], lw=1.2)               # wing span line
    for s in (1, -1):
        _bl(ax2, [s*by-R, s*by+R], [0, 0], lw=0.8)     # rotor discs edge-on
    if t is not None:
        _bl(ax2, [-tb2, tb2], [0, 0], lw=0.9)
        _bl(ax2, [0, 0], [0, hv], lw=1.2)              # V-stab
    _dim_v(ax2, -H/2, H/2 if t is None else hv, b2 + 0.12 * b2, f"H={H if t is None else hv:.0f}", tside=1)
    ax2.set_title("FRONT", loc="center", fontsize=10, fontweight="bold")
    ax2.set_aspect("equal"); ax2.axis("off")

    # ---- SIDE: screen x = X(aft), y = Z ----
    ax3 = fig.add_axes([0.04, 0.10, 0.56, 0.30])
    _bl(ax3, np.concatenate([fx, fx[::-1]]), np.concatenate([hz, -hz[::-1]]))  # fus side
    _bl(ax3, [0, Cr], [0, 0], lw=1.0)                  # wing chord edge-on
    _bl(ax3, [xs[0]-R, xs[1]+R], [0, 0], lw=0.8)       # motor boom line
    if t is not None:
        _bl(ax3, [fx0 + L - 30, tx], [0, 0], lw=0.9)   # tail boom
    if t is not None:
        _bl(ax3, [vx, vx+cvr, vsw+vx+cvt, vx+vsw, vx], [0, 0, hv, hv, 0], lw=1.0)  # V-stab
        _bl(ax3, [tx, tx+chr_], [0, 0], lw=0.9)        # H-stab edge-on
    _dim_h(ax3, 0, xs[1]+R, -H, f"length={xs[1]+R:.0f}", tside=-1)
    ax3.set_title("SIDE", loc="center", fontsize=10, fontweight="bold")
    ax3.set_aspect("equal"); ax3.axis("off")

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
