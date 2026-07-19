"""Hover-download (rotor wake on wing) tests for the literature-grounded model in
tiltrotor.download_model, INCLUDING the side-by-side-rotor fountain -- run:
    .venv/Scripts/python.exe tests/test_download.py

Plain asserts, no pytest (mirrors test_turbulence.py). Skips cleanly if numpy is
unavailable. Anchors: XV-15 clean download lands in the published 10-15% band
([Felker&Light88]/[NATO-DL]); a quad with rotors fore/aft of the wing reads far
lower; the fountain switches on only for a centreline-straddling immersed wing.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor import download_model as dm
    from tiltrotor import propulsion
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_download (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

# tool's reference (quad) design, same as test_turbulence.py
DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
INP = DesignInputs()


def test_wake_dynamic_pressure_derivation():
    """KEY correctness check of the physics FORM: momentum theory gives a fully
    contracted far-wake dynamic pressure q_wake = T/A_disk (w_far = 2 v_i), which
    is what makes D/T = CD*S_imm/A thrust-independent. Verify the identity."""
    rho = 1.225
    for T, A in [(500.0, 2.0), (5.8e4, 91.2), (30.0, 0.25)]:
        v_i = math.sqrt(T / (2 * rho * A))       # induced velocity at the disk
        w_far = 2 * v_i                          # fully contracted far wake
        q_wake = 0.5 * rho * w_far ** 2
        assert abs(q_wake - T / A) / (T / A) < 1e-12, f"q_wake {q_wake} != T/A {T/A}"


def test_xv15_download_in_published_band():
    """VALIDATION anchor: XV-15 (side-by-side tip rotors, wing inside the wake)
    clean-wing download lands in the published 10-15% of thrust band, and drops
    with flaperons deflected (both grounded in [Felker&Light88]/[NATO-DL])."""
    clean = dm.hover_download_xv15()
    flap = dm.hover_download_xv15(cd_plate=dm.CD_PLATE_FLAP)
    assert 0.10 <= clean["download_fraction"] <= 0.15, \
        f"XV-15 clean download {clean['download_fraction']:.3f} out of 10-15% band"
    assert 0.08 <= flap["download_fraction"] <= 0.11, \
        f"XV-15 flap download {flap['download_fraction']:.3f} not ~9-10%"
    assert flap["download_fraction"] < clean["download_fraction"]   # flaps alleviate
    assert clean["immersed_fraction"] > 0.6                         # wing inside the wake


def test_quad_much_smaller_than_xv15():
    """This design (quad, rotors fore/aft of a slender wing) has the wing mostly
    OUT of the wake -> much smaller download than the wingtip-rotor tiltrotor."""
    quad = dm.hover_download(DV, INP)
    xv15 = dm.hover_download_xv15()
    assert quad["download_fraction"] < 0.5 * xv15["download_fraction"]
    assert quad["download_fraction"] < 0.05          # only a few % of thrust
    assert quad["immersed_fraction"] < 0.2           # wing largely clear of the disks


def test_fountain_zero_without_centerline_overlap():
    """The fountain needs disks on BOTH sides of the centreline: with both rotors
    on one side (no right-hand disk) the increment must be exactly zero."""
    R, span, area = 3.81, 9.8, 15.7
    dv = DesignVars(span_m=span, aspect_ratio=span ** 2 / area, taper=1.0,
                    sweep_deg=0.0, twist_deg=0.0, rotor_radius_m=R, airfoil="naca4412")
    inp = DesignInputs(n_rotors=2)
    one_side = [(0.5 * dv.mean_chord_m, span / 2), (0.5 * dv.mean_chord_m, span / 2)]
    s_ov, s_w, s_d, s_f, s_b = propulsion._wing_wake_overlap(
        dv, inp, rotors=one_side, fountain_band=dm.FOUNTAIN_BAND)
    out = dm._assemble(s_ov, s_d, s_f, s_b, dm.CD_PLATE_CLEAN, None)
    assert out["download_fountain"] == 0.0 and out["fountain_scale"] == 0.0


def test_fountain_active_for_side_by_side():
    """XV-15's wing crosses the centreline flanked by both disks -> the fountain is
    fully active (~3% of thrust, [Potsdam02]) and adds to the direct impingement."""
    xv15 = dm.hover_download_xv15()
    assert xv15["fountain_scale"] > 0.9
    assert abs(xv15["download_fountain"] - dm.FOUNTAIN_DT) < 1e-6
    assert xv15["download_fraction"] > xv15["download_direct"]     # fountain adds load


def test_download_monotonic_in_immersed_area():
    """Direct impingement D/T = CD*S_imm/A_disk must rise with immersed area: under
    the SAME rotors/disk, a bigger wing (more area in the wake) reads higher."""
    R, span = 3.81, 9.8
    rotors = [(0.8, span / 2), (0.8, -span / 2)]
    prev = -1.0
    for area in (10.0, 15.7, 22.0):                  # growing wing area, same rotors
        dv = DesignVars(span_m=span, aspect_ratio=span ** 2 / area, taper=1.0,
                        sweep_deg=0.0, twist_deg=0.0, rotor_radius_m=R, airfoil="naca4412")
        s_ov, s_w, s_d, s_f, s_b = propulsion._wing_wake_overlap(
            dv, DesignInputs(n_rotors=2), rotors=rotors, fountain_band=dm.FOUNTAIN_BAND)
        out = dm._assemble(s_ov, s_d, s_f, s_b, dm.CD_PLATE_CLEAN, None)
        assert out["download_direct"] > prev, "direct download not monotonic in area"
        prev = out["download_direct"]


def test_backward_compat_unchanged():
    """The higher-fidelity module must NOT perturb the legacy geometry helper: the
    3-tuple call and hover_download_factor still return their original values."""
    triple = propulsion._wing_wake_overlap(DV, INP)
    assert len(triple) == 3
    f = propulsion.hover_download_factor(DV, INP)
    assert 1.0 < f < 1.1 and math.isfinite(f)


def test_all_outputs_finite_and_sane():
    """Reference design: every reported quantity finite; thrust augmentation > 1;
    references cite the grounding sources."""
    from tiltrotor.mission import Result
    res = Result(feasible=True, mtow_kg=5.0, hover_power_W=0.0, cruise_power_W=0.0,
                 cruise_LD=0.0, battery_kg=0.0, cruise_CL=0.0)
    o = dm.hover_download(DV, INP, res)
    for key in ("download_direct", "download_fountain", "download_fraction",
                "fountain_scale", "cd_plate", "thrust_augmentation",
                "extra_thrust_fraction_of_weight", "extra_thrust_N"):
        v = o[key]
        assert math.isfinite(v) and v >= 0.0, f"{key}={v} not finite/non-negative"
    assert o["thrust_augmentation"] > 1.0                     # download costs thrust
    assert abs(o["thrust_augmentation"] - 1.0 / (1.0 - o["download_fraction"])) < 1e-9
    assert "Felker" in o["references"] and "Potsdam" in o["references"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
