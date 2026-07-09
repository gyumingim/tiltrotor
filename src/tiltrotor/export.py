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
import struct

import matplotlib
matplotlib.use("Agg")  # headless: no display needed inside Streamlit/server
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.collections import PolyCollection
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
import aerosandbox as asb

from .config import DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .layout import Layout, compute_layout, compute_tail
from .mission import Result

BLACK = "#111111"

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


def _draw_assembly(ax, dv: DesignVars, inp: DesignInputs, lay: Layout):
    """Top-view general arrangement: wing, fuselage, 4 rotor disks, booms + dims.

    Plot frame: horizontal = lateral y (centreline 0), vertical = -x_aft so the
    nose is up. All dimensions in mm.
    """
    _, area, _ = _wings(dv, inp.n_wings)[0]
    Cr, Ct = [c * MM for c in _trapezoid_chords(area, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    sx = b2 * np.tan(np.radians(dv.sweep_deg))
    R, by = lay.rotor_radius_mm, lay.boom_y_mm

    # wing (both halves): points in (y_lat, x_aft) -> plot (y, -x)
    for s in (1, -1):
        ys = [0, s * b2, s * b2, 0]
        xa = [0, sx, sx + Ct, Cr]
        ax.fill([y for y in ys], [-x for x in xa], color="#dbeafe",
                ec="#1d4ed8", lw=1.2, zorder=2)

    # fuselage box centred at x_cg
    fx0, fx1 = lay.x_cg_mm - lay.fus_len_mm / 2, lay.x_cg_mm + lay.fus_len_mm / 2
    fw = lay.fus_width_mm / 2
    ax.fill([-fw, fw, fw, -fw], [-fx0, -fx0, -fx1, -fx1], color="#e5e7eb",
            ec="#374151", lw=1.2, zorder=3)

    # booms (two side rails) + rotor disks
    xs = sorted({x for x, _ in lay.rotors_xy_mm})
    for s in (1, -1):
        ax.plot([s * by, s * by], [-xs[0], -xs[1]], color="#374151", lw=2.4, zorder=1)
    for (x, y) in lay.rotors_xy_mm:
        ax.add_patch(Circle((y, -x), R, fill=False, ec="#b45309", lw=1.4, zorder=4))
        ax.plot(y, -x, "o", color="#b45309", ms=3, zorder=5)

    # tail: central boom + horizontal stab (planform) + vertical stab (edge-on)
    if lay.tail is not None:
        t = lay.tail
        fx1 = lay.x_cg_mm + lay.fus_len_mm / 2
        ax.plot([0, 0], [-fx1, -lay.tail_x_ac_mm], color="#374151", lw=2.0, zorder=1)
        h_le = lay.tail_x_ac_mm - 0.25 * t.c_h_mm      # AC at 25% chord
        ax.fill([-t.b_h_mm / 2, t.b_h_mm / 2, t.b_h_mm / 2, -t.b_h_mm / 2],
                [-h_le, -h_le, -(h_le + t.c_h_mm), -(h_le + t.c_h_mm)],
                color="#fee2e2", ec="#b91c1c", lw=1.1, zorder=3)     # H-stab
        tv = 0.12 * t.c_v_mm
        v_le = lay.tail_x_ac_mm - 0.25 * t.c_v_mm
        ax.fill([-tv, tv, tv, -tv], [-v_le, -v_le, -(v_le + t.c_v_mm), -(v_le + t.c_v_mm)],
                color="#94a3b8", ec="#334155", lw=1.0, zorder=4)     # V-stab (edge-on)

    # dimensions
    top = -(min(xs) - R)
    _dim_h(ax, -by, by, top + 0.10 * lay.boom_len_mm,
           f"rotor lateral = {lay.rotor_lat_sep_mm:.0f}", ext_to=top, tside=1)
    _dim_v(ax, -(-xs[0]), -(-xs[1]), by + 0.14 * lay.boom_len_mm,
           f"boom = {lay.boom_len_mm:.0f}", tside=1)
    _dim_v(ax, -xs[0], -xs[1], -by - 0.14 * lay.boom_len_mm,
           f"rotor long = {lay.rotor_long_sep_mm:.0f}", tside=-1)
    _dim_v(ax, -fx0, -fx1, -fw - 0.06 * lay.boom_len_mm,
           f"fus L = {lay.fus_len_mm:.0f}", tside=-1)
    _dim_h(ax, -fw, fw, -fx0 + 0.03 * lay.boom_len_mm,
           f"fus W = {lay.fus_width_mm:.0f}", ext_to=-fx0, tside=1)
    ax.plot(0, -lay.x_cg_mm, "+", color="#111", ms=10, mew=1.5, zorder=6)  # CG marker
    ax.text(0.02, 0.02, "+ = CG (25% MAC)", transform=ax.transAxes, fontsize=7,
            color="#111")

    ax.set_title("GENERAL ARRANGEMENT — top view   [mm]", fontsize=10, fontweight="bold")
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
    fig.suptitle("TILTROTOR — WING DETAIL (Sheet 1/2)",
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


def _build_assembly_sheet(dv, inp, res, date_str, designer):
    """Sheet 2: general-arrangement top view + layout table + title block."""
    lay = compute_layout(dv, inp, res)
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle("TILTROTOR — GENERAL ARRANGEMENT (Sheet 2/2)",
                 fontsize=13, fontweight="bold")

    ax = fig.add_axes([0.04, 0.30, 0.60, 0.60])
    _draw_assembly(ax, dv, inp, lay)

    lay_rows = [["Overall length", f"{lay.total_length_mm:.0f} mm"],
                ["Rotor diameter", f"{2*lay.rotor_radius_mm:.0f} mm"],
                ["Rotor long. spacing", f"{lay.rotor_long_sep_mm:.0f} mm"],
                ["Rotor lateral spacing", f"{lay.rotor_lat_sep_mm:.0f} mm"],
                ["Boom length", f"{lay.boom_len_mm:.0f} mm"],
                ["Boom y (each side)", f"{lay.boom_y_mm:.0f} mm"],
                ["Fuselage L x W x H",
                 f"{lay.fus_len_mm:.0f} x {lay.fus_width_mm:.0f} x {lay.fus_height_mm:.0f}"],
                ["CG aft of wing LE", f"{lay.x_cg_mm:.0f} mm (25% MAC)"]]
    for i, (x, y) in enumerate(lay.rotors_xy_mm):
        lay_rows.append([f"Rotor {i+1} (x, y)", f"({x:.0f}, {y:.0f}) mm"])
    if lay.tail is not None:
        t = lay.tail
        lay_rows += [["— Tail —", ""],
                     ["  H-stab (span x chord)", f"{t.b_h_mm:.0f} x {t.c_h_mm:.0f} mm"],
                     ["  V-stab (span x chord)", f"{t.b_v_mm:.0f} x {t.c_v_mm:.0f} mm"],
                     ["  Tail arm", f"{t.arm_mm:.0f} mm"],
                     ["  Static margin", f"{t.static_margin*100:.1f}% MAC"]]
    lay_rows += [["— Weight & Balance —", ""],
                 ["  CG (actual)", f"wing LE +{lay.cg_actual_mm:.0f} mm"],
                 ["  Battery position", f"+{lay.battery_x_mm:.0f} mm"],
                 ["  Balance", "OK" if lay.balance_ok else "PROBLEM (CG fwd)"]]
    ax_t = fig.add_axes([0.66, 0.30, 0.30, 0.58]); ax_t.axis("off")
    ax_t.set_title("Layout (mm) — packaging/CG rules", loc="left", fontsize=10)
    t = ax_t.table(cellText=lay_rows, colLabels=["parameter", "value"],
                   cellLoc="left", loc="center")
    t.auto_set_font_size(False); t.set_fontsize(7.5); t.scale(1, 1.15)

    _title_block(fig, dv, inp, res, date_str, designer)
    _, area0, _ = _wings(dv, inp.n_wings)[0]
    root_c = _trapezoid_chords(area0, dv.span_m, dv.taper)[0] * MM
    fig.text(0.04, 0.02,
             "Constraint-driven layout (prop clearance + hover CG balance), not aero-optimized. "
             f"Suggested wing-root fillet R ~ {0.08*root_c:.0f} mm (8% root chord rule of thumb, "
             "NOT aero-optimized — tune in CAD; true fillet drag needs 3D RANS/CFD).",
             fontsize=6.5, color="#555")
    return fig


def build_pdf(dv: DesignVars, inp: DesignInputs, res: Result,
              date_str: str | None = None, designer: str = "Tiltrotor Designer") -> bytes:
    """Two-sheet A4-landscape drawing set (wing detail + general arrangement)."""
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        for fig in (_build_figure(dv, inp, res, date_str, designer),
                    _build_assembly_sheet(dv, inp, res, date_str, designer)):
            pdf.savefig(fig)
            plt.close(fig)
    return buf.getvalue()


# ---------------------------------------------------------------- full set
def _stl_triangles(stl_bytes: bytes) -> np.ndarray:
    """Parse a binary STL into an (n, 3, 3) triangle-vertex array (mm)."""
    n = struct.unpack("<I", stl_bytes[80:84])[0]
    tris = np.empty((n, 3, 3), dtype=np.float32)
    off = 84
    for i in range(n):
        vals = struct.unpack("<12f", stl_bytes[off:off + 48]); off += 50
        tris[i] = np.array(vals[3:12]).reshape(3, 3)
    return tris


def _silhouette(ax, tris, ix, iy, sx=1, sy=1, title=""):
    """Shaded orthographic view (depth-sorted, normal-lit) -> CAD-like look.

    Returns the (xmin, xmax, ymin, ymax) data extent so the caller can add
    dimension lines around the view.
    """
    v = tris.astype(float)
    nrm = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True); ln[ln == 0] = 1
    nrm = nrm / ln
    light = np.array([0.3, 0.4, 0.85]); light = light / np.linalg.norm(light)
    shade = 0.55 + 0.45 * np.abs(nrm @ light)
    colors = np.clip(shade[:, None] * np.array([0.60, 0.73, 0.90]), 0, 1)
    depth_axis = ({0, 1, 2} - {ix, iy}).pop()
    order = np.argsort(v[:, :, depth_axis].mean(axis=1))  # far -> near
    polys = v[:, :, [ix, iy]].copy()
    polys[:, :, 0] *= sx; polys[:, :, 1] *= sy
    ax.add_collection(PolyCollection(polys[order], facecolors=colors[order],
                                     edgecolors="none"))
    xs, ys = polys[:, :, 0], polys[:, :, 1]
    x0, x1, y0, y1 = float(xs.min()), float(xs.max()), float(ys.min()), float(ys.max())
    mx, my = 0.22 * (x1 - x0), 0.22 * (y1 - y0)
    ax.set_xlim(x0 - mx, x1 + mx); ax.set_ylim(y0 - my, y1 + my)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=9, fontweight="bold", pad=6)
    return x0, x1, y0, y1


def _build_threeview_sheet(dv, inp, res, date_str, designer, stl_bytes):
    """Sheet: shaded 3-view engineering drawing with overall dimensions."""
    tris = _stl_triangles(stl_bytes)
    p = tris.reshape(-1, 3)
    L, W, H = (float(np.ptp(p[:, i])) for i in range(3))  # X aft, Y span, Z up
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle("TILTROTOR — 3-VIEW ENGINEERING DRAWING   [mm]",
                 fontsize=13, fontweight="bold")

    # TOP: span (horizontal) x length (vertical)
    ax = fig.add_axes([0.05, 0.50, 0.55, 0.40])
    x0, x1, y0, y1 = _silhouette(ax, tris, 1, 0, 1, -1, "TOP")
    _dim_h(ax, x0, x1, y1 + 0.12 * (y1 - y0), f"span {W:.0f}", ext_to=y1, tside=1)
    _dim_v(ax, y0, y1, x1 + 0.10 * (x1 - x0), f"L {L:.0f}", tside=1)

    # FRONT: span x height
    ax = fig.add_axes([0.63, 0.50, 0.33, 0.40])
    x0, x1, y0, y1 = _silhouette(ax, tris, 1, 2, 1, 1, "FRONT")
    _dim_h(ax, x0, x1, y1 + 0.14 * (y1 - y0), f"span {W:.0f}", ext_to=y1, tside=1)
    _dim_v(ax, y0, y1, x1 + 0.12 * (x1 - x0), f"H {H:.0f}", tside=1)

    # SIDE: length x height
    ax = fig.add_axes([0.05, 0.13, 0.55, 0.32])
    x0, x1, y0, y1 = _silhouette(ax, tris, 0, 2, -1, 1, "SIDE")
    _dim_h(ax, x0, x1, y1 + 0.16 * (y1 - y0), f"length {L:.0f}", ext_to=y1, tside=1)
    _dim_v(ax, y0, y1, x1 + 0.10 * (x1 - x0), f"H {H:.0f}", tside=1)

    ax_t = fig.add_axes([0.66, 0.30, 0.30, 0.14]); ax_t.axis("off")
    ax_t.set_title("Overall envelope", loc="left", fontsize=10)
    ax_t.table(cellText=[["Length", f"{L:.0f} mm"], ["Span", f"{W:.0f} mm"],
                         ["Height", f"{H:.0f} mm"]], loc="center", cellLoc="left"
               ).scale(1, 1.4)
    _title_block(fig, dv, inp, res, date_str, designer)
    fig.text(0.05, 0.02, "Shaded views projected from the STEP/STL solid. Import the STEP "
             "into Fusion (Drawing) for a fully dimensioned/toleranced production drawing.",
             fontsize=6.5, color="#555")
    return fig


def _build_struct_bom_sheet(dv, inp, res, date_str, designer):
    """Sheet: structural beam-model check + bill of materials."""
    from .structures import compute_structures
    from .bom import compute_bom, bom_total_g
    s = compute_structures(dv, inp, res)
    rows = compute_bom(dv, inp, res)

    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle("TILTROTOR — STRUCTURE & BOM", fontsize=13, fontweight="bold")

    verdict = "OK" if s.safety_factor >= 1.5 else "UNDER-STRENGTH"
    st_rows = [["Load factor", f"{s.load_factor:.1f} g"],
               ["Root bending stress", f"{s.root_bending_stress_MPa:.1f} MPa"],
               ["Material yield", f"{inp.material.yield_strength_MPa:.0f} MPa"],
               ["Safety factor", f"{s.safety_factor:.2f}  ({verdict})"],
               ["Tip deflection", f"{s.tip_deflection_mm:.0f} mm"],
               ["Spar box h x w", f"{s.spar_height_mm:.0f} x {s.spar_width_mm:.0f} mm"],
               ["Shell wall", f"{s.wall_thickness_mm:.1f} mm"]]
    ax_s = fig.add_axes([0.06, 0.55, 0.40, 0.32]); ax_s.axis("off")
    ax_s.set_title("Wing structure (beam model)", loc="left", fontsize=10)
    t = ax_s.table(cellText=st_rows, colLabels=["parameter", "value"],
                   cellLoc="left", loc="center")
    t.auto_set_font_size(False); t.set_fontsize(8); t.scale(1, 1.25)

    bom_rows = [[r.category, r.item, str(r.qty), f"{r.unit_mass_g:.0f}",
                 f"{r.total_mass_g:.0f}", r.spec] for r in rows]
    bom_rows.append(["", "TOTAL", "", "", f"{bom_total_g(rows):.0f}", ""])
    ax_b = fig.add_axes([0.06, 0.05, 0.90, 0.42]); ax_b.axis("off")
    ax_b.set_title("Bill of materials (mass in g, conceptual)", loc="left", fontsize=10)
    tb = ax_b.table(cellText=bom_rows,
                    colLabels=["Category", "Item", "Qty", "Unit(g)", "Total(g)", "Spec/Note"],
                    cellLoc="left", loc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(8); tb.scale(1, 1.25)

    fig.text(0.50, 0.53, f"MTOW {res.mtow_kg:.2f} kg   ·   {date_str or ''}   ·   {designer}",
             fontsize=9, ha="center", color="#333")
    fig.text(0.06, 0.01, "Beam-model first-pass sizing (not 3D FEM). BOM masses are conceptual "
             "estimates — confirm against selected hardware.", fontsize=6.5, color="#555")
    return fig


def build_full_design_pdf(dv: DesignInputs, inp, res, stl_bytes: bytes,
                          date_str: str | None = None,
                          designer: str = "Tiltrotor Designer") -> bytes:
    """Complete drawing set: wing detail, GA, black-line 3-view, structure+BOM."""
    from .partdrawings import assembly_3view_sheet   # lazy: avoids import cycle
    lay = compute_layout(dv, inp, res)
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        sheets = [
            _build_figure(dv, inp, res, date_str, designer),
            _build_assembly_sheet(dv, inp, res, date_str, designer),
            assembly_3view_sheet(dv, inp, res, lay, date_str, designer),
            _build_struct_bom_sheet(dv, inp, res, date_str, designer),
        ]
        for fig in sheets:
            pdf.savefig(fig)
            plt.close(fig)
    return buf.getvalue()
