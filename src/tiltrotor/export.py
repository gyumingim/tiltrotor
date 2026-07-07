"""CAD-ready exports: a dimensioned PDF and airfoil coordinate files.

Everything a user needs to redraw the optimized wing in Fusion 360:
  - `geometry_dims`      : all key lengths in mm (Fusion's default unit)
  - `airfoil_dat`        : unit-chord Selig .dat (import as sketch, scale to chord)
  - `build_pdf`          : one-page dimensioned drawing + number tables (bytes)

The planform math matches geometry.py exactly (same `_trapezoid_chords`), so
the PDF and the analyzed geometry are guaranteed to be the same shape.
"""
from __future__ import annotations

import io

import matplotlib
matplotlib.use("Agg")  # headless: no display needed inside Streamlit/server
import matplotlib.pyplot as plt
import numpy as np
import aerosandbox as asb

from .config import DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result

MM = 1000.0  # m -> mm
RED = "#b91c1c"   # dimension colour (engineering red)


def airfoil_geo(name: str) -> dict:
    """Exact section geometry: max thickness/camber and their chordwise locations."""
    af = asb.Airfoil(name)
    xs = np.linspace(0, 1, 401)
    t = np.array([af.local_thickness(x) for x in xs])
    c = np.array([af.local_camber(x) for x in xs])
    it, ic = int(np.argmax(t)), int(np.argmax(c))
    return {
        "t_c": float(af.max_thickness()), "x_t": float(xs[it]),
        "camber": float(af.max_camber()), "x_camber": float(xs[ic]),
    }


def _wings(dv: DesignVars, n_wings: int):
    """Per-wing (name, area_m2, x_le_m), mirroring geometry.build_airplane."""
    if n_wings == 1:
        return [("Main wing", dv.wing_area_m2, 0.0)]
    half = dv.wing_area_m2 / 2
    c_root, _ = _trapezoid_chords(half, dv.span_m, dv.taper)
    return [("Front wing", half, 0.0), ("Rear wing", half, 2.5 * c_root)]


def geometry_dims(dv: DesignVars, inp: DesignInputs) -> dict:
    """All dimensions a CAD user needs, in mm / deg."""
    wings = []
    for name, area, x_le in _wings(dv, inp.n_wings):
        c_root, c_tip = _trapezoid_chords(area, dv.span_m, dv.taper)
        half = dv.span_m / 2
        sweep_off = half * np.tan(np.radians(dv.sweep_deg))
        wings.append({
            "name": name,
            "root_chord_mm": c_root * MM,
            "tip_chord_mm": c_tip * MM,
            "half_span_mm": half * MM,
            "full_span_mm": dv.span_m * MM,
            "sweep_LE_offset_mm": sweep_off * MM,   # tip LE moved downstream
            "x_LE_offset_mm": x_le * MM,             # wing datum from nose
            "area_mm2": area * MM * MM,
        })
    return {
        "airfoil": dv.airfoil,
        "sweep_deg": dv.sweep_deg,
        "twist_tip_deg": dv.twist_deg,
        "aspect_ratio": dv.aspect_ratio,
        "taper": dv.taper,
        "rotor_radius_mm": dv.rotor_radius_m * MM,
        "rotor_diameter_mm": 2 * dv.rotor_radius_m * MM,
        "n_rotors": inp.n_rotors,
        "tilt": inp.tilt.value,
        "wings": wings,
    }


def airfoil_dat(dv: DesignVars) -> str:
    """Unit-chord Selig .dat text. Scale to root/tip chord in CAD."""
    coords = asb.Airfoil(dv.airfoil).coordinates
    lines = [dv.airfoil]
    lines += [f"{x:.6f} {y:.6f}" for x, y in coords]
    return "\n".join(lines) + "\n"


# ---- engineering dimension primitives (extension lines + arrowed dim line + value) ----
def _dim_h(ax, x0, x1, y, text, ext_to=None, tick=6, tside=1):
    """Horizontal linear dimension at height y between x0 and x1."""
    ax.annotate("", (x1, y), (x0, y), arrowprops=dict(arrowstyle="<|-|>", color=RED,
                lw=0.9, mutation_scale=8))
    if ext_to is not None:  # extension lines from feature up/down to the dim line
        for x in (x0, x1):
            ax.plot([x, x], [ext_to, y], color=RED, lw=0.5)
    ax.text((x0 + x1) / 2, y + tside * tick, text, color=RED, ha="center",
            va="bottom" if tside > 0 else "top", fontsize=7.5)


def _dim_v(ax, y0, y1, x, text, ext_to=None, tick=6, tside=1):
    """Vertical linear dimension at x between y0 and y1."""
    ax.annotate("", (x, y1), (x, y0), arrowprops=dict(arrowstyle="<|-|>", color=RED,
                lw=0.9, mutation_scale=8))
    if ext_to is not None:
        for y in (y0, y1):
            ax.plot([ext_to, x], [y, y], color=RED, lw=0.5)
    ax.text(x + tside * tick, (y0 + y1) / 2, text, color=RED, ha="left" if tside > 0
            else "right", va="center", fontsize=7.5, rotation=90)


def _dim_angle(ax, vx, vy, r, a0_deg, a1_deg, text):
    """Angular dimension: arc from a0 to a1 about vertex (vx,vy) with a value label."""
    th = np.radians(np.linspace(a0_deg, a1_deg, 40))
    ax.plot(vx + r * np.cos(th), vy + r * np.sin(th), color=RED, lw=0.9)
    tm = np.radians((a0_deg + a1_deg) / 2)
    ax.text(vx + (r + 8) * np.cos(tm), vy + (r + 8) * np.sin(tm), text,
            color=RED, ha="center", va="center", fontsize=7.5)


def _draw_planform(ax, dv: DesignVars, inp: DesignInputs):
    """Dimensioned right half-wing top view (mm): Cr, Ct, span, sweep angle."""
    name, area, _ = _wings(dv, inp.n_wings)[0]
    c_root, c_tip = _trapezoid_chords(area, dv.span_m, dv.taper)
    half = dv.span_m / 2
    dx = half * np.tan(np.radians(dv.sweep_deg))
    Cr, Ct, b2, sx = c_root * MM, c_tip * MM, half * MM, dx * MM

    poly_x = [0, b2, b2, 0, 0]      # streamwise downstream = -y, LE at y=0 at root
    poly_y = [0, -sx, -sx - Ct, -Cr, 0]
    ax.fill(poly_x, poly_y, color="#dbeafe", edgecolor="#1d4ed8", lw=1.4, zorder=2)
    ax.plot([0, 0], [0.25 * Cr, -Cr - 0.25 * Cr], color="#334155", lw=0.7,
            ls="-.", zorder=1)  # centreline (symmetry)
    ax.text(0, 0.30 * Cr, "℄", color="#334155", ha="center", fontsize=9)

    _dim_v(ax, 0, -Cr, -0.10 * b2, f"Cr = {Cr:.1f}", ext_to=0, tside=-1)
    _dim_v(ax, -sx, -sx - Ct, b2 + 0.10 * b2, f"Ct = {Ct:.1f}", ext_to=b2, tside=1)
    _dim_h(ax, 0, b2, 0.30 * Cr, f"b/2 = {b2:.1f}", ext_to=0, tside=1)
    if sx > 1:  # LE sweep angle at the root leading edge
        a1 = np.degrees(np.arctan2(-sx, b2))  # angle of LE ray below the spanwise axis
        _dim_angle(ax, 0, 0, 0.35 * b2, a1, 0, f"Λ = {dv.sweep_deg:.1f}°")
        ax.plot([0, b2], [0, 0], color=RED, lw=0.4, ls=":")  # spanwise reference

    ax.set_title(f"{name} — PLANFORM (top view)   [mm]", fontsize=10, fontweight="bold")
    ax.set_aspect("equal"); ax.axis("off")


def _draw_airfoil(ax, dv: DesignVars, chord_mm: float):
    """Airfoil scaled to the root chord (mm) with thickness / camber dimensions.

    All linear dimensions are stacked below the section so the top stays clear
    for the title; thickness is dimensioned between the actual surfaces at x(t).
    """
    af = asb.Airfoil(dv.airfoil)
    coords = af.coordinates * chord_mm
    g = airfoil_geo(dv.airfoil)
    ymin, ymax = float(coords[:, 1].min()), float(coords[:, 1].max())
    ax.fill(coords[:, 0], coords[:, 1], color="#dcfce7", edgecolor="#15803d",
            lw=1.3, zorder=2)
    ax.plot([0, chord_mm], [0, 0], color="#334155", lw=0.6, ls="-.", zorder=1)  # chord

    tmax_mm = g["t_c"] * chord_mm
    xt = g["x_t"] * chord_mm
    yc = float(af.local_camber(g["x_t"])) * chord_mm  # camber line height at x(t)
    yu, yl = yc + tmax_mm / 2, yc - tmax_mm / 2
    ax.plot([xt, xt], [yl, yu], color=RED, lw=0.4, ls=":")
    ax.annotate("", (xt, yu), (xt, yl), arrowprops=dict(arrowstyle="<|-|>", color=RED,
                lw=0.9, mutation_scale=8))
    ax.text(xt + 0.03 * chord_mm, yu + 0.04 * chord_mm,
            f"t = {tmax_mm:.1f} ({g['t_c']*100:.1f}%)", color=RED, fontsize=7.5, va="bottom")

    _dim_h(ax, 0, chord_mm, ymin - 0.10 * chord_mm, f"chord = {chord_mm:.1f}",
           ext_to=ymin, tside=-1)
    _dim_h(ax, 0, xt, ymin - 0.20 * chord_mm,
           f"x(t) = {xt:.1f} ({g['x_t']*100:.0f}%)", ext_to=ymin, tside=-1)

    ax.set_title(f"AIRFOIL {dv.airfoil.upper()} @ root chord   [mm]", fontsize=10,
                 fontweight="bold", pad=10)
    ax.text(0.0, 1.0, f"camber {g['camber']*100:.1f}% @ {g['x_camber']*100:.0f}% c",
            transform=ax.transAxes, fontsize=7.5, color="#15803d", va="top")
    ax.set_xlim(-0.08 * chord_mm, 1.08 * chord_mm)
    ax.set_ylim(ymin - 0.30 * chord_mm, ymax + 0.10 * chord_mm)
    ax.set_aspect("equal"); ax.axis("off")


def _title_block(fig, dv, inp, res, date_str, designer):
    """Standard engineering title block in the bottom-right corner."""
    ax = fig.add_axes([0.66, 0.03, 0.30, 0.20]); ax.axis("off")
    ax.add_patch(plt.Rectangle((0, 0), 1, 1, fill=False, ec="#111", lw=1.2,
                               transform=ax.transAxes))
    rows = [("TITLE", "Tiltrotor conceptual wing"),
            ("MATERIAL", f"{inp.material.name}  (walls {inp.material.n_walls}, "
                         f"infill {inp.material.infill_fraction*100:.0f}%)"),
            ("UNITS", "mm  /  degrees"),
            ("MTOW", f"{res.mtow_kg:.2f} kg"),
            ("DATE", date_str or "-"),
            ("DESIGNER", designer)]
    for i, (k, v) in enumerate(rows):
        y = 1 - (i + 0.5) / len(rows)
        ax.plot([0, 1], [1 - i / len(rows)] * 2, color="#111", lw=0.5,
                transform=ax.transAxes)
        ax.text(0.03, y, k, fontsize=7, fontweight="bold", va="center",
                transform=ax.transAxes)
        ax.text(0.34, y, v, fontsize=7.5, va="center", transform=ax.transAxes)
    ax.plot([0.32, 0.32], [0, 1], color="#111", lw=0.5, transform=ax.transAxes)


def _build_figure(dv: DesignVars, inp: DesignInputs, res: Result,
                  date_str: str | None, designer: str):
    """Assemble the one-page A4-landscape drawing figure (shared by PDF/PNG)."""
    dims = geometry_dims(dv, inp)
    root_chord_mm = dims["wings"][0]["root_chord_mm"]
    fig = plt.figure(figsize=(11.7, 8.3))  # A4 landscape (inches)
    fig.suptitle("TILTROTOR — CONCEPTUAL DESIGN DRAWING",
                 fontsize=13, fontweight="bold")

    ax_pf = fig.add_axes([0.05, 0.40, 0.54, 0.50])
    _draw_planform(ax_pf, dv, inp)
    ax_af = fig.add_axes([0.64, 0.52, 0.32, 0.36])
    _draw_airfoil(ax_af, dv, root_chord_mm)

    # ---- geometry table (mm) ----
    geo_rows = [["Airfoil", dims["airfoil"]],
                ["Aspect ratio", f"{dims['aspect_ratio']:.2f}"],
                ["Taper ratio", f"{dims['taper']:.2f}"],
                ["Sweep (LE)", f"{dims['sweep_deg']:.1f} deg"],
                ["Tip twist (washout)", f"{dims['twist_tip_deg']:.1f} deg"],
                ["Rotor diameter", f"{dims['rotor_diameter_mm']:.0f} mm"],
                ["Rotors / tilt", f"{dims['n_rotors']} / {dims['tilt']}"]]
    for w in dims["wings"]:
        geo_rows += [[f"— {w['name']} —", ""],
                     ["  root chord Cr", f"{w['root_chord_mm']:.0f} mm"],
                     ["  tip chord Ct", f"{w['tip_chord_mm']:.0f} mm"],
                     ["  full span b", f"{w['full_span_mm']:.0f} mm"],
                     ["  tip LE sweep offset", f"{w['sweep_LE_offset_mm']:.0f} mm"],
                     ["  wing x from nose", f"{w['x_LE_offset_mm']:.0f} mm"]]
    ax_gt = fig.add_axes([0.06, 0.04, 0.52, 0.30]); ax_gt.axis("off")
    ax_gt.set_title("Geometry (mm) — redraw these in Fusion", loc="left", fontsize=10)
    t1 = ax_gt.table(cellText=geo_rows, colLabels=["parameter", "value"],
                     cellLoc="left", loc="center")
    t1.auto_set_font_size(False); t1.set_fontsize(8); t1.scale(1, 1.15)

    # ---- performance table ----
    perf_rows = [["MTOW", f"{res.mtow_kg:.2f} kg"],
                 ["Hover power", f"{res.hover_power_W:.0f} W"],
                 ["Cruise power", f"{res.cruise_power_W:.0f} W"],
                 ["Cruise L/D", f"{res.cruise_LD:.2f}"],
                 ["Cruise CL", f"{res.cruise_CL:.3f}"],
                 ["Battery", f"{res.battery_kg:.2f} kg"],
                 ["Payload", f"{inp.mission.payload_kg:.2f} kg"],
                 ["Cruise speed", f"{inp.mission.cruise_speed_ms:.1f} m/s"],
                 ["Target endurance", f"{inp.mission.target_endurance_min:.0f} min"]]
    ax_pt = fig.add_axes([0.64, 0.26, 0.32, 0.20]); ax_pt.axis("off")
    ax_pt.set_title("Performance (estimated)", loc="left", fontsize=10)
    t2 = ax_pt.table(cellText=perf_rows, colLabels=["metric", "value"],
                     cellLoc="left", loc="center")
    t2.auto_set_font_size(False); t2.set_fontsize(7.5); t2.scale(1, 1.1)

    _title_block(fig, dv, inp, res, date_str, designer)

    fig.text(0.05, 0.005,
             "Low-fidelity conceptual estimate (AeroSandbox VLM+NeuralFoil). "
             "Airfoil .dat exported separately — scale to Cr/Ct. Fillets/spars/mounts = detail design.",
             fontsize=6.5, color="#555")
    return fig


def build_pdf(dv: DesignVars, inp: DesignInputs, res: Result,
              date_str: str | None = None, designer: str = "Tiltrotor Designer") -> bytes:
    """One-page A4-landscape dimensioned drawing + numeric tables. Returns PDF bytes."""
    fig = _build_figure(dv, inp, res, date_str, designer)
    buf = io.BytesIO()
    fig.savefig(buf, format="pdf")
    plt.close(fig)
    return buf.getvalue()
