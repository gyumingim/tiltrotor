"""Whirl flutter WITH rotor flap / gimbal dynamics — run:
    .venv/Scripts/python.exe tests/test_whirl_flap.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Exercises tiltrotor.whirl_flutter_flap: the gimballed-proprotor (pylon + cyclic
flap) whirl-flutter screen and its comparison to the rigid-proprotor baseline.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.whirl_flutter_flap import whirl_flutter_flap

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _run(nu=1.05):
    inp = DesignInputs()
    return whirl_flutter_flap(DV, inp, evaluate(DV, inp), gimbal_freq_ratio=nu)


def test_flap_flutter_found_and_physical():
    """A finite whirl-flutter speed (or an explicit no-flutter flag), an oscillatory
    whirl frequency, and a boolean clearance verdict."""
    d = _run()
    V = d["V_whirl_flutter_flap_ms"]
    # finite & positive OR the documented no-flutter-in-range flag
    assert d["no_flutter_in_range"] or (math.isfinite(V) and V > 0), \
        f"expected a positive flutter speed or no-flutter flag, got {V}"
    assert d["whirl_frequency_Hz"] > 0.0                 # oscillatory whirl mode
    assert isinstance(d["clear"], bool)                  # boolean clearance verdict
    assert d["V_required_ms"] > 0


def test_stable_at_low_speed():
    """The coupled pylon+flap system must be damped (stable) at low airspeed."""
    d = _run()
    assert d["damping_low_speed"] < 0.0, \
        f"least-stable mode not damped at low speed: {d['damping_low_speed']}"


def test_gimbal_flap_is_destabilising_versus_the_rigid_baseline():
    """The claim this module actually makes: gimbal flap LOWERS the whirl-flutter speed.

    This test used to require the two speeds within a factor of ~3. That band was an
    expectation calibrated on the old 0.28 m reference rotor, not a physical law, and
    it broke when the reference moved into the flyable window (0.18 m): the flap speed
    is nearly independent of rotor radius here (~17.8 m/s) while the RIGID speed rises
    as the rotor shrinks (66 m/s at 0.20 m, 94 m/s at 0.16 m), so the ratio leaves the
    band with nothing physical having gone wrong. The model's claim is the SIGN, so
    that is what is asserted.

    APPLICABILITY, which the old test never stated: this module models a GIMBALLED /
    flapping proprotor (XV-15, V-22). This aircraft has fixed-pitch props rigidly
    mounted on the nacelles and no gimbal, so ~17.8 m/s is the flutter speed of an
    architecture we do not have — an architecture comparison, NOT a clearance for the
    built design. The rigid model is the one that describes this airframe, and it
    clears the envelope with room (66-94 m/s against a 20 m/s cruise). Worth keeping
    visible precisely because it says a gimballed version would flutter BELOW cruise.
    """
    d = _run()
    rigid = d["V_whirl_flutter_rigid_ms"]
    flap = d["V_whirl_flutter_flap_ms"]
    assert math.isfinite(rigid) and rigid > 0            # baseline present & sane
    assert "rigid_baseline" in d and d["rigid_baseline"]["V_whirl_flutter_ms"] == rigid
    assert math.isfinite(flap) and flap > 0
    assert flap < rigid, (
        "gimbal flap must LOWER the whirl-flutter speed; if it now raises it, the "
        "coupling sign in whirl_flutter_flap has changed")
    assert 0.05 <= d["flap_over_rigid_ratio"] < 1.0


def test_flap_frequency_reported():
    """The gimbal flap frequency actually used is reported, with sane regressing /
    advancing fixed-frame mode frequencies."""
    d = _run(nu=1.05)
    assert abs(d["gimbal_freq_ratio_nu"] - 1.05) < 1e-9
    assert d["flap_frequency_Hz"] > 0.0
    Om_Hz = d["Omega_rad_s"] / (2 * math.pi)
    # regressing ~ (nu-1)*Omega, advancing ~ (nu+1)*Omega
    assert math.isclose(d["flap_regressing_Hz"], 0.05 * Om_Hz, rel_tol=1e-6)
    assert math.isclose(d["flap_advancing_Hz"], 2.05 * Om_Hz, rel_tol=1e-6)
    assert d["flap_advancing_Hz"] > d["flap_regressing_Hz"]


def test_gimbal_stiffness_raises_flutter_speed():
    """A stiffer gimbal (higher flap frequency, more separation from the pylon whirl
    mode) should push the flap whirl-flutter speed up."""
    soft = _run(nu=1.05)["V_whirl_flutter_flap_ms"]
    stiff = _run(nu=1.20)["V_whirl_flutter_flap_ms"]
    assert math.isfinite(soft) and math.isfinite(stiff)
    assert stiff > soft, f"stiffer gimbal did not raise flutter speed: {stiff} !> {soft}"


def test_clearance_consistent_with_margin():
    """The clearance boolean must agree with the reported speed vs the required speed."""
    d = _run()
    V = d["V_whirl_flutter_flap_ms"]
    expected = d["no_flutter_in_range"] or (V >= d["V_required_ms"])
    assert d["clear"] == bool(expected)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
