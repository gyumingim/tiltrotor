"""Independent preliminary analysis for ``generate_recon_vtol.py``.

This is intentionally concise and traceable. It screens the new H-tail baseline
before any legacy optimizer assumptions are allowed to influence it. It does not
replace the repository's later 3-D stability, FEM, bench, and flight validation.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import aerosandbox as asb

from generate_recon_vtol import OUT, P

RHO = 1.225
MU = 1.81e-5
G = 9.80665
OSWALD_E = 0.80


def tube_I_mm4(od_mm: float, id_mm: float) -> float:
    return math.pi / 64.0 * (od_mm**4 - id_mm**4)


def main() -> None:
    S = P.wing_area_mm2 / 1e6
    b = P.span_mm / 1000.0
    cbar = S / b
    ar = b * b / S
    weight = P.design_mtow_kg * G
    wing_loading = weight / S

    # The chosen 1.3 is an intentionally conservative finite-wing CLmax. The
    # NeuralFoil section polar below is recorded as evidence, but 2-D CLmax is
    # not silently used as whole-wing CLmax.
    clmax_design = 1.30
    vs = math.sqrt(2 * weight / (RHO * S * clmax_design))
    q_cruise = 0.5 * RHO * P.cruise_speed_ms**2
    cl_cruise = weight / (q_cruise * S)
    re_root = RHO * P.cruise_speed_ms * (P.root_chord_mm / 1000.0) / MU
    re_tip = RHO * P.cruise_speed_ms * (P.tip_chord_mm / 1000.0) / MU

    # Exact three-station CAD planform, evaluated independently in AeroBuildup.
    # This is wing-only: fuselage, stopped lift props, booms and H-tail are purposely
    # not hidden inside this number and remain in the conservative all-up CD0 screen.
    z_tip = P.wing_z_mm / 1000.0 + b / 2 * math.tan(math.radians(P.dihedral_deg))
    wing = asb.Wing(
        name="exact_recon_main_wing", symmetric=True,
        xsecs=[
            asb.WingXSec(xyz_le=[0, 0, P.wing_z_mm / 1000.0],
                           chord=P.root_chord_mm / 1000.0, twist=P.wing_incidence_deg,
                           airfoil=asb.Airfoil(P.airfoil)),
            asb.WingXSec(xyz_le=[0, P.straight_panel_mm / 1000.0,
                                  P.wing_z_mm / 1000.0 + P.straight_panel_mm / 1000.0
                                  * math.tan(math.radians(P.dihedral_deg))],
                           chord=P.root_chord_mm / 1000.0, twist=P.wing_incidence_deg,
                           airfoil=asb.Airfoil(P.airfoil)),
            asb.WingXSec(xyz_le=[0, b / 2, z_tip], chord=P.tip_chord_mm / 1000.0,
                           twist=P.wing_incidence_deg + P.washout_deg,
                           airfoil=asb.Airfoil(P.airfoil)),
        ],
    )
    plane = asb.Airplane(name="recon_main_wing_only", wings=[wing])
    aero_scan = []
    for alpha_deg in (-2.0, 0.0, 2.0, 4.0):
        raw = asb.AeroBuildup(plane, asb.OperatingPoint(velocity=P.cruise_speed_ms,
                                                          alpha=alpha_deg, beta=0.0)).run()
        aero_scan.append({"alpha_deg": alpha_deg,
                          "CL": float(np.ravel(raw["CL"])[0]),
                          "CD": float(np.ravel(raw["CD"])[0]),
                          "Cm": float(np.ravel(raw["Cm"])[0])})
    alpha_for_target_cl = float(np.interp(cl_cruise,
                                           [row["CL"] for row in aero_scan],
                                           [row["alpha_deg"] for row in aero_scan]))

    af = asb.Airfoil(P.airfoil)
    alpha = np.linspace(-6.0, 16.0, 89)
    polar = af.get_aero_from_neuralfoil(alpha=alpha, Re=re_root)
    cl_2d_max = float(np.max(polar["CL"]))
    cd_at_cruise = float(af.get_aero_from_neuralfoil(alpha=4.0, Re=re_root)["CD"][0])

    # Tail areas and volume coefficients. CG is first placed at wing 25% MAC.
    x_cg = 0.25 * cbar
    sh = (P.tail_span_mm * P.tail_chord_mm) / 1e6
    sv_one = 0.5 * (P.fin_root_chord_mm + P.fin_tip_chord_mm) * P.fin_height_mm / 1e6
    sv = 2 * sv_one
    x_tail_ac = (P.tail_x_le_mm + 0.25 * P.tail_chord_mm) / 1000.0
    arm = x_tail_ac - x_cg
    vh = sh * arm / (S * cbar)
    vv = sv * arm / (S * b)

    # Induced drag and a deliberately conservative all-up CD0 screen. It includes
    # pod, stopped props, booms, five nacelles, joints and camera housings in a way a
    # wing-only polar cannot. Bench/CAD/CFD work will replace the 0.040 assumption.
    cdi = cl_cruise**2 / (math.pi * OSWALD_E * ar)
    cd0_all_up = 0.040
    drag = q_cruise * S * (cd0_all_up + cdi)
    cruise_electrical_W = drag * P.cruise_speed_ms / 0.60 + 45.0  # prop eta + avionics

    # Hover screen: actuator-disk ideal power divided by 0.60 figure of merit, plus
    # avionics. It deliberately does not pretend the seller's full-throttle current is
    # hover current; the latter must come from an 11-in prop bench test.
    disk_area = 4 * math.pi * (P.rotor_radius_mm / 1000.0)**2
    p_hover_ideal = weight**1.5 / math.sqrt(2 * RHO * disk_area)
    hover_electrical_W = p_hover_ideal / 0.60 + 35.0
    mission_wh = (hover_electrical_W * (2.0 / 60.0)
                  + cruise_electrical_W * (18.0 / 60.0) + 3.0)
    required_nominal_wh = mission_wh / 0.80

    # Ultimate root bending screen: +3.5g manoeuvre times 1.5 ultimate factor,
    # uniform half-wing load (more conservative than an elliptic distribution).
    m_root = (weight * 3.5 * 1.5 / 2) * (b / 2) / 2
    I_pair_mm4 = 2 * (tube_I_mm4(P.spar_od_mm, P.spar_id_mm)
                      + (math.pi / 4 * (P.spar_od_mm**2 - P.spar_id_mm**2))
                      * (P.spar_pair_separation_mm / 2)**2)
    c_pair_mm = P.spar_od_mm / 2 + P.spar_pair_separation_mm / 2
    stress_pair_mpa = m_root * (c_pair_mm / 1000.0) / (I_pair_mm4 * 1e-12) / 1e6
    I_single12_mm4 = tube_I_mm4(12.0, 10.0)
    stress_single12_mpa = m_root * 0.006 / (I_single12_mm4 * 1e-12) / 1e6

    result = {
        "geometry": {"span_m": b, "area_m2": S, "aspect_ratio": ar,
                     "mean_chord_m": cbar, "wing_loading_N_m2": wing_loading},
        "aerodynamics": {
            "cruise_speed_ms": P.cruise_speed_ms, "cruise_CL": cl_cruise,
            "stall_speed_ms_conservative": vs, "stall_speed_kmh_conservative": vs * 3.6,
            "Re_root_cruise": re_root, "Re_tip_cruise": re_tip,
            "NACA4415_2D_CLmax_NeuralFoil": cl_2d_max,
            "NACA4415_2D_CD_at_alpha4_Re_root": cd_at_cruise,
            "exact_planform_AeroBuildup_wing_only": aero_scan,
            "wing_only_body_alpha_for_cruise_CL_deg": alpha_for_target_cl,
            "all_up_CD0_assumption": cd0_all_up, "induced_CD": cdi,
        },
        "tail": {"tail_arm_m": arm, "horizontal_area_m2": sh,
                 "total_vertical_area_m2": sv, "Vh": vh, "Vv": vv},
        "energy_screen": {
            "total_lift_disk_area_m2": disk_area,
            "hover_power_electrical_W": hover_electrical_W,
            "cruise_power_electrical_W": cruise_electrical_W,
            "mission_energy_Wh": mission_wh,
            "required_nominal_Wh_at_80pct_DOD": required_nominal_wh,
            "candidate_4S_8Ah_nominal_Wh": 14.8 * 8.0,
            "candidate_4S_8Ah_pass": (14.8 * 8.0) >= required_nominal_wh,
        },
        "structure_screen": {
            "ultimate_root_moment_Nm": m_root,
            "single_12x10_tube_stress_MPa": stress_single12_mpa,
            "selected_pair_10x8_stress_MPa": stress_pair_mpa,
            "screen_allowable_MPa": 250.0,
            "selected_pair_passes_screen": stress_pair_mpa <= 250.0,
            "warning": "This is a root-section beam screen only. Tube supplier data, printed socket bearing, joints, torsion and 3-D FEM remain mandatory.",
        },
        "verification_status": "Screen-level analysis only; no certification or flight release.",
    }
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "recon_quadplane_analysis.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
