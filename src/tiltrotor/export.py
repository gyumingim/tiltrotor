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


def _draw_planform(ax, dv: DesignVars, inp: DesignInputs):
    """Right half-wing top view with Cr / Ct / half-span / sweep dimensions (mm)."""
    name, area, _ = _wings(dv, inp.n_wings)[0]
    c_root, c_tip = _trapezoid_chords(area, dv.span_m, dv.taper)
    half = dv.span_m / 2
    dx = half * np.tan(np.radians(dv.sweep_deg))
    Cr, Ct, b2, sx = c_root * MM, c_tip * MM, half * MM, dx * MM

    # streamwise downstream = negative y; leading edge at y=0 at root
    poly_x = [0, b2, b2, 0, 0]
    poly_y = [0, -sx, -sx - Ct, -Cr, 0]
    ax.fill(poly_x, poly_y, color="#93c5fd", edgecolor="#1d4ed8", lw=1.5)

    def dim(x0, y0, x1, y1, text, off=(0, 0)):
        ax.annotate("", (x1, y1), (x0, y0),
                    arrowprops=dict(arrowstyle="<->", color="#b91c1c", lw=1))
        ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], text,
                color="#b91c1c", ha="center", va="center", fontsize=8,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))

    dim(-0.06 * b2, 0, -0.06 * b2, -Cr, f"Cr\n{Cr:.0f} mm")          # root chord
    dim(1.06 * b2, -sx, 1.06 * b2, -sx - Ct, f"Ct\n{Ct:.0f} mm")     # tip chord
    dim(0, 0.08 * Cr, b2, 0.08 * Cr, f"b/2 = {b2:.0f} mm")           # half span
    if sx > 1:
        dim(0, -1.15 * Cr, b2, -1.15 * Cr - sx, "")
        ax.text(b2 * 0.5, -1.25 * Cr - sx / 2,
                f"sweep {dv.sweep_deg:.1f}°  (tip LE +{sx:.0f} mm)",
                color="#b91c1c", ha="center", fontsize=8)

    ax.set_title(f"{name} — planform (right half, top view)", fontsize=10)
    ax.set_xlabel("span [mm]"); ax.set_ylabel("chord [mm]")
    ax.set_aspect("equal"); ax.grid(True, ls=":", alpha=0.4)


def _draw_airfoil(ax, dv: DesignVars):
    coords = asb.Airfoil(dv.airfoil).coordinates
    ax.fill(coords[:, 0], coords[:, 1], color="#bbf7d0", edgecolor="#15803d", lw=1.2)
    ax.set_title(f"airfoil: {dv.airfoil} (unit chord)", fontsize=10)
    ax.set_aspect("equal"); ax.grid(True, ls=":", alpha=0.4)
    ax.set_xlabel("x/c"); ax.set_ylabel("y/c")


def build_pdf(dv: DesignVars, inp: DesignInputs, res: Result) -> bytes:
    """One-page A4-landscape dimensioned drawing + numeric tables. Returns bytes."""
    dims = geometry_dims(dv, inp)
    fig = plt.figure(figsize=(11.7, 8.3))  # A4 landscape (inches)
    fig.suptitle("Tiltrotor conceptual design — dimensioned output",
                 fontsize=13, fontweight="bold")

    ax_pf = fig.add_axes([0.06, 0.40, 0.52, 0.50])
    _draw_planform(ax_pf, dv, inp)
    ax_af = fig.add_axes([0.66, 0.55, 0.30, 0.32])
    _draw_airfoil(ax_af, dv)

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
    ax_pt = fig.add_axes([0.66, 0.04, 0.30, 0.42]); ax_pt.axis("off")
    ax_pt.set_title("Performance (estimated)", loc="left", fontsize=10)
    t2 = ax_pt.table(cellText=perf_rows, colLabels=["metric", "value"],
                     cellLoc="left", loc="center")
    t2.auto_set_font_size(False); t2.set_fontsize(8); t2.scale(1, 1.3)

    fig.text(0.06, 0.005,
             "Low-fidelity conceptual estimate (AeroSandbox VLM+NeuralFoil). "
             "Airfoil .dat exported separately — scale to Cr/Ct.", fontsize=7, color="#555")

    buf = io.BytesIO()
    fig.savefig(buf, format="pdf")
    plt.close(fig)
    return buf.getvalue()
