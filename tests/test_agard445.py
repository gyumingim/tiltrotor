"""AGARD 445.6 flutter-benchmark harness tests — run:
    .venv/Scripts/python.exe tests/test_agard445.py

Plain asserts, no pytest (mirror tests/test_turbulence.py).  These test that the
VALIDATION HARNESS works and is internally consistent -- they do NOT hard-assert
the benchmark "passes".  The honest pass/fail verdict is the validation script's
job (validation/validate_agard445.py); here we check:
  * the V* definition arithmetic reproduces the docs' printed values (4 digits),
  * mu_bar / conical-frustum-volume data consistency,
  * the p-k solve is finite & monotone-ish over the documented parameter band,
  * the M=0.338 comparison runs and yields a finite V* band.
Skips cleanly if scipy / numpy are unavailable (the Theodorsen C(k) needs them).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "validation"))

try:
    import numpy as np                                   # noqa: F401
    from scipy.special import hankel2                    # noqa: F401  (Theodorsen C(k))
    import validate_agard445 as V
except Exception as e:                                    # missing dependency -> skip file
    print(f"SKIP test_agard445 (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)


def test_vstar_definition_reproduces_docs_imperial():
    """V* = V/(b_s*omega_alpha*sqrt(mu_bar)) reproduces the docs' printed V* to 4
    digits from the raw imperial V, b_s, omega_alpha and mu_bar -- data consistency
    of the EXACT benchmark table, independent of the SI conversion."""
    for key, pt in V.POINTS.items():
        omega_alpha = 2 * math.pi * pt["f_alpha"]
        vs = V.vstar(pt["V_fts"], omega_alpha, pt["mu_bar"], b_s=pt["b_s_ft"])
        assert abs(vs - pt["Vstar_meas"]) < 5e-4, \
            f"{key}: V*={vs:.4f} != docs {pt['Vstar_meas']:.4f}"


def test_vstar_definition_reproduces_docs_SI():
    """Same identity in SI: the measured V_f (m/s) and the ROOT semichord b_s
    (0.2794 m) reproduce the printed V* -- confirms the SI-derived flutter speeds
    are self-consistent with the V* normalisation."""
    for key, pt in V.POINTS.items():
        omega_alpha = 2 * math.pi * pt["f_alpha"]
        vs = V.vstar(pt["V_f_meas"], omega_alpha, pt["mu_bar"])   # b_s default = root
        assert abs(vs - pt["Vstar_meas"]) < 2e-3, \
            f"{key}: SI V*={vs:.4f} != docs {pt['Vstar_meas']:.4f}"


def test_bs_is_root_semichord_not_section():
    """b_s must be the ROOT streamwise semichord (0.2794 m), which is strictly
    larger than the 75%-span typical-section semichord that feeds the aero."""
    b_sec = V.section_properties(eta=0.75)["b"]
    assert abs(V.BS_ROOT_SEMICHORD_M - 0.5587 / 2) < 1e-6
    assert V.BS_ROOT_SEMICHORD_M > b_sec > 0.0          # root > section semichord


def test_frustum_volume_matches_docs():
    """mu_bar reference volume (conical frustum, root/tip chord diameters, span
    height) reproduces the docs' 4.604 ft^3."""
    v = V.frustum_volume_ft3()
    assert abs(v - 4.604) / 4.604 < 5e-3, f"frustum volume {v:.3f} != 4.604 ft^3"


def test_mu_bar_consistent_with_mass_rho_volume():
    """mu_bar = m_bar/(rho*v) reproduces the printed mu_bar for both points from
    the panel mass, air density and frustum volume (all EXACT table values)."""
    v = V.frustum_volume_ft3()
    for key, pt in V.POINTS.items():
        mu = pt["m_bar_slug"] / (pt["rho_slug"] * v)
        assert abs(mu - pt["mu_bar"]) / pt["mu_bar"] < 0.01, \
            f"{key}: mu_bar={mu:.3f} != docs {pt['mu_bar']:.3f}"


def test_section_properties_scale_correctly():
    """Inertia and static unbalance scale as documented: I_alpha = m'*b^2*r^2 and
    S_alpha = m'*b*x_alpha, and a larger r_alpha^2 gives proportionally larger
    I_alpha (the band parameters enter linearly)."""
    lo = V.section_properties(r_alpha2=0.20, x_alpha=0.05)
    hi = V.section_properties(r_alpha2=0.30, x_alpha=0.05)
    assert abs(hi["I_alpha"] / lo["I_alpha"] - 0.30 / 0.20) < 1e-9
    z = V.section_properties(x_alpha=0.0)
    assert abs(z["S_alpha"]) < 1e-12                     # x_alpha=0 -> no unbalance


def test_pk_solve_finite_over_band():
    """The p-k flutter solve returns a finite, positive flutter speed for EVERY
    combination in the documented band, for BOTH Mach points (the harness runs)."""
    for key, pt in V.POINTS.items():
        band = V.flutter_vstar_band(pt)
        assert len(band) == len(V.R_ALPHA2_BAND) * len(V.X_ALPHA_BAND), \
            f"{key}: band incomplete ({len(band)} pts)"
        for d in band:
            assert math.isfinite(d["V_f"]) and d["V_f"] > 0.0, f"{key}: V_f {d['V_f']}"
            assert math.isfinite(d["Vstar"]) and d["Vstar"] > 0.0, f"{key}: V* {d['Vstar']}"
            assert 5.0 < d["f_f"] < 60.0, f"{key}: f_flutter {d['f_f']} Hz out of range"


def test_pk_flutter_speed_monotone_in_density():
    """Physical monotonicity: higher air density -> lower flutter speed (more
    aerodynamic forcing at a given V).  Same section, sweep rho."""
    sp = V.section_properties()
    wh, wa = 2 * math.pi * 9.70, 2 * math.pi * 37.88
    speeds = []
    for rho in (0.4, 0.8, 1.2):
        Vf, _, _ = V.pk_flutter_speed(sp["m"], sp["S_alpha"], sp["I_alpha"],
                                      wh, wa, sp["b"], sp["a"], rho)
        assert math.isfinite(Vf) and Vf > 0.0
        speeds.append(Vf)
    assert speeds[0] > speeds[1] > speeds[2], f"V_f not decreasing with rho: {speeds}"


def test_vstar_band_monotone_in_r_alpha2():
    """At fixed x_alpha, the predicted V* rises monotonically with r_alpha^2
    (heavier pitch inertia raises the flutter boundary) -- the band is ordered,
    so min/max bracket the interior."""
    pt = V.POINTS["M0.338"]
    omega_alpha = 2 * math.pi * pt["f_alpha"]
    wh = 2 * math.pi * pt["f_h1"]
    vs = []
    for r2 in V.R_ALPHA2_BAND:
        sp = V.section_properties(r_alpha2=r2, x_alpha=0.05)
        Vf, _, _ = V.pk_flutter_speed(sp["m"], sp["S_alpha"], sp["I_alpha"],
                                      wh, omega_alpha, sp["b"], sp["a"], pt["rho"])
        vs.append(V.vstar(Vf, omega_alpha, pt["mu_bar"]))
    assert vs[0] < vs[1] < vs[2], f"V* not monotone in r_alpha^2: {vs}"


def test_M0338_comparison_runs_and_produces_finite_band():
    """The PRIMARY (incompressible-honest) M=0.338 comparison runs end-to-end and
    yields a finite predicted V* band with a valid verdict string.  We do NOT
    hard-assert the benchmark passes -- only that the harness produces a result."""
    pt = V.POINTS["M0.338"]
    band = V.flutter_vstar_band(pt)
    vs = [d["Vstar"] for d in band]
    lo, hi = min(vs), max(vs)
    assert math.isfinite(lo) and math.isfinite(hi) and 0.0 < lo <= hi
    verdict = V._verdict(pt["Vstar_meas"], lo, hi)
    assert isinstance(verdict, str) and len(verdict) > 0
    # the honest FINDING (reported, informational): where does measured land?
    inside = lo <= pt["Vstar_meas"] <= hi
    print(f"    [info] M=0.338 band {lo:.4f}..{hi:.4f}, measured {pt['Vstar_meas']:.4f} "
          f"-> {'INSIDE' if inside else 'outside'}")


def test_flutter_frequency_near_measured():
    """Cross-check on an INDEPENDENT output: the predicted flutter frequency band
    brackets (or sits within ~15% of) the measured flutter frequency -- evidence
    the coalescence physics, not just a speed coincidence, is being captured."""
    for key, pt in V.POINTS.items():
        band = V.flutter_vstar_band(pt)
        ff = [d["f_f"] for d in band]
        fmeas = pt["f_flutter_meas"]
        assert min(ff) * 0.85 <= fmeas <= max(ff) * 1.15, \
            f"{key}: f_flutter band {min(ff):.2f}..{max(ff):.2f} misses measured {fmeas:.2f}"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
