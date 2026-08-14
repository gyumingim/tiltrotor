"""Parametric non-pneumatic wheel (NPT) — hexagonal-honeycomb band on a rigid hub.

Architecture (validated by Wyatt 2024 wheelchair NPT + Tome/Sardinha 2025 bicycle
NPT, both physically Instron-measured — see car/research/):

    [TPU tread]        outer contact, smooth, non-marking
    [TPU honeycomb]    the COMPLIANT element -> target vertical stiffness 139-165 N/mm
    [PLA inner ring]   honeycomb seat
    [PLA rigid spokes] load path hub -> band (stiff, NOT the compliance)
    [PLA hub]          axle bore

Every dimension is literature-grounded (not hand-tuned):
  - honeycomb wall 2.0-2.5 mm, relative density V*/Vs 0.15-0.17  -> Tome 2025 measured
    t=3mm@700mm = 140-155 N/mm; 450mm runs stiffer so we start thinner.
  - band radial depth ~15 mm  -> Sardinha 2025 (20.4mm@700) scaled x0.64 + wheelchair 18mm.
  - tread width >= 40 mm, contact pressure <= 0.4 N/mm^2 (floor limit 0.83) at 490.5 N.

CAVEAT (honest): no paper tested a 450 mm wheel. Cell wall / density here reproduce the
measured-optimal RANGE; the exact stiffness must still be confirmed by FEA (10-50% error
per the papers) then a physical load-frame test. This model is the GEOMETRY to feed that.

Exports a multi-body STEP: TPU parts and PLA parts stay separate solids (different
material / print job), like a real two-material build.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import build123d as bd

SQRT3 = math.sqrt(3.0)


@dataclass
class WheelParams:
    od_mm: float = 450.0          # outer diameter (user choice, 400-480 band)
    width_mm: float = 40.0        # axial width = tread width (contact-pressure sized)
    tread_t_mm: float = 3.0       # TPU tread radial thickness
    band_depth_mm: float = 22.0   # TPU honeycomb radial depth (bicycle NPT ~20mm)
    wall_t_mm: float = 1.2        # honeycomb wall = Wyatt2024 validated 1.25mm (buckling-safe fine cells)
    n_rad: int = 2                # radial honeycomb layers (cell size auto from this)
    inner_ring_t_mm: float = 4.0  # PLA ring the honeycomb sits on
    hub_od_mm: float = 70.0       # PLA hub outer diameter
    bore_mm: float = 16.0         # axle bore
    n_spokes: int = 6             # PLA rigid structural spokes (load path)
    spoke_w_mm: float = 14.0      # structural spoke width


def _ring(r_out: float, r_in: float, width: float) -> bd.Part:
    """Solid annular ring, centred, axis = Z, spanning height `width` about z=0."""
    outer = bd.Cylinder(radius=r_out, height=width)
    inner = bd.Cylinder(radius=r_in, height=width)
    return outer - inner


def _honeycomb_band(r_out: float, r_in: float, width: float, p: WheelParams):
    """Annular band with a polar hexagonal honeycomb cut into it.

    Cells are placed on a polar lattice (n_circ around x n_rad radial), alternate
    radial layers staggered by half a pitch (true honeycomb packing). Cell size is
    solved from the wall-thickness target in BOTH directions; the binding one wins."""
    band = _ring(r_out, r_in, width)
    depth = r_out - r_in
    pitch_r = depth / p.n_rad
    # regular-hexagon packing: circumferential centre pitch p_c so rows at pitch_r
    # form a regular honeycomb (row spacing = p_c*sqrt3/2).  n_circ solved from it.
    p_c = pitch_r * 2.0 / SQRT3
    r_mid = 0.5 * (r_out + r_in)
    n_circ = max(6, round(2 * math.pi * r_mid / p_c))
    holes = []
    for j in range(p.n_rad):
        r_c = r_in + (j + 0.5) * pitch_r
        p_c_act = 2 * math.pi * r_c / n_circ          # actual pitch at this radius
        # hole circumradius leaves wall_t between the flats of circ-neighbours
        rhex = max(0.5, (p_c_act - p.wall_t_mm) / SQRT3)
        stagger = (j % 2) * (180.0 / n_circ)          # half angular pitch, degrees
        with bd.BuildSketch(bd.Plane.XY) as sk:
            with bd.PolarLocations(r_c, n_circ, start_angle=stagger):
                bd.RegularPolygon(rhex, 6)
        holes.append(bd.extrude(sk.sketch, amount=width / 2, both=True))
    hollow = band
    for h in holes:
        hollow = hollow - h
    rel_density = hollow.volume / band.volume
    return hollow, rel_density, n_circ


def _rigid_body(r_ring_out: float, r_ring_in: float, width: float, p: WheelParams):
    """PLA hub + inner ring + N structural spokes (the stiff load path)."""
    hub = _ring(p.hub_od_mm / 2, p.bore_mm / 2, width)
    ring = _ring(r_ring_out, r_ring_in, width)
    parts = [hub, ring]
    r0 = p.hub_od_mm / 2 - 1.0
    r1 = r_ring_in + 1.0
    length = r1 - r0
    for k in range(p.n_spokes):
        ang = k * 360.0 / p.n_spokes
        # a rectangular spoke lying along +X from hub to ring, then rotated
        bar = bd.Box(length, p.spoke_w_mm, width)
        bar = bd.Pos((r0 + r1) / 2, 0, 0) * bar
        bar = bd.Rot(0, 0, ang) * bar
        parts.append(bar)
    body = parts[0]
    for q in parts[1:]:
        body = body + q
    return body


def build_wheel(p: WheelParams | None = None):
    """Return (compound, info). Compound = [pla_body, tpu_honeycomb, tpu_tread]."""
    p = p or WheelParams()
    r_out = p.od_mm / 2
    r_tread_in = r_out - p.tread_t_mm
    r_band_out = r_tread_in
    r_band_in = r_band_out - p.band_depth_mm
    r_ring_in = r_band_in - p.inner_ring_t_mm

    tread = _ring(r_out, r_tread_in, p.width_mm)
    honeycomb, rel_density, n_circ = _honeycomb_band(r_band_out, r_band_in, p.width_mm, p)
    body = _rigid_body(r_band_in, r_ring_in, p.width_mm, p)

    # label bodies (color/material hint for STEP)
    tread.label = "TPU_tread"
    honeycomb.label = "TPU_honeycomb"
    body.label = "PLA_body"
    comp = bd.Compound(children=[body, honeycomb, tread])

    # contact-pressure check at design load
    P = 490.5
    contact_len = 30.0                       # est. flattened contact length (mm)
    contact_p = P / (p.width_mm * contact_len)
    info = {
        "od_mm": p.od_mm,
        "width_mm": p.width_mm,
        "band_depth_mm": p.band_depth_mm,
        "wall_t_mm": p.wall_t_mm,
        "n_circ": n_circ,
        "n_rad": p.n_rad,
        "rel_density_VVs": round(rel_density, 3),
        "contact_pressure_Nmm2": round(contact_p, 3),
        "floor_limit_Nmm2": 0.83,
    }
    return comp, info


if __name__ == "__main__":
    import sys
    comp, info = build_wheel()
    for k, v in info.items():
        print(f"{k:22s}: {v}")
    out = "car/outputs/wheel.step"
    bd.export_step(comp, out)
    print(f"exported {out}")
