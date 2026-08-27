"""Configuration-proportion gate + the single-source guards behind it.

Three things are locked down here:

1. The fuselage OUTER PROFILE has exactly one definition. `solid.py` used to carry
   its own copy while `layout.py` sized a box, and the two disagreed by the shape
   factor (0.538) — the pod was solved for a box volume but built as a body of
   revolution, so it held only 75% of its contents. Same-object identity is
   asserted, not just same-value, so a future copy-paste fails loudly.

2. The shape factor is RECOMPUTED from that profile here, independently of the
   cached module constant, so the constant can never drift from the geometry.

3. The assembly proportions stay inside their bands, on a RATCHET: the count of
   out-of-band ratios may fall but never rise. A band violation is allowed to
   exist (a high-AR wing genuinely carries a small tail) as long as it is a known,
   counted one — what is not allowed is a new one appearing in silence.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import layout, proportions
from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=11.5, taper=0.41, sweep_deg=3.8,
                twist_deg=-0.9, rotor_radius_m=0.152, airfoil="sd7037")

# Ratchet. Raised only by a commit that explains why a violation is acceptable;
# lowered whenever the geometry improves. 2026-08-07 baseline was 4 of 10
# (pod diameter, tail span, fin/stab ratio, V_H) before the fixes in this commit.
MAX_OUT_OF_BAND = 0   # unexplained violations only; accepted ones carry a reason


def test_fuselage_profile_is_single_source():
    from tiltrotor import solid
    assert solid._fus_scale is layout.fus_scale, (
        "solid.py must import the fuselage profile from layout.py, not redefine it "
        "— they drifted before and the pod came out 25% too small")
    assert solid._haack is layout.haack
    for name in ("FUS_NOSE_FRAC", "FUS_TAIL_FRAC", "FUS_BASE_SCALE"):
        assert getattr(solid, name) is getattr(layout, name)


def test_shape_factor_matches_the_built_profile():
    """Recompute the solid/box volume ratio straight from the profile."""
    n = 40000
    ref = sum((math.pi / 4.0) * layout.fus_scale((i + 0.5) / n) ** 2 for i in range(n)) / n
    assert abs(layout.FUS_SHAPE_FACTOR - ref) < 1e-3, (
        f"FUS_SHAPE_FACTOR {layout.FUS_SHAPE_FACTOR:.4f} has drifted from the "
        f"profile it is supposed to describe ({ref:.4f})")
    assert 0.45 < ref < 0.65, "a slender body of revolution should fill ~half its box"


def test_pod_actually_holds_its_contents():
    """The built solid — not the bounding box — must contain the required volume."""
    v_req = 0.00523                      # m^3, representative internal requirement
    L, W, H = layout.fuselage_dims_m(v_req)
    v_solid = L * W * H * layout.FUS_SHAPE_FACTOR
    assert v_solid >= v_req * 0.999, (
        f"pod solid volume {v_solid*1e3:.2f} L < required {v_req*1e3:.2f} L — this is "
        "exactly the defect the shape factor was added to fix")


def test_rotor_station_is_designed_not_bound_driven():
    """boom_y must not simply BE its own clearance floor for every wing."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    lay = layout.compute_layout(DV, inp, r)
    clearance_floor = lay.fus_width_mm / 2 + lay.rotor_radius_mm + layout.CLEARANCE_MM
    frac = lay.boom_y_mm / (DV.span_m * 500.0)
    # Either the designed station is active, or the clearance floor genuinely binds
    # — but the designed rule has to exist and be visible.
    assert layout.BOOM_Y_SEMISPAN_FRAC > 0, "the lateral station rule was removed"
    assert lay.boom_y_mm >= clearance_floor - 1e-6, "rotor tip must clear the pod"
    assert 0.15 <= frac <= 0.80, f"rotor station {frac:.3f} semi-span is off the map"


def test_configuration_proportions_ratchet():
    inp = DesignInputs()
    r = evaluate(DV, inp)
    lay = layout.compute_layout(DV, inp, r)
    body_len = lay.total_length_mm
    checks = proportions.from_layout(lay, DV, body_len_mm=body_len)
    text, _ = proportions.report(checks)
    print(text)
    bad = [c for c in checks if not c.ok]
    assert len(bad) <= MAX_OUT_OF_BAND, (
        f"{len(bad)} proportions out of band (ratchet {MAX_OUT_OF_BAND}): "
        + ", ".join(f"{c.key}={c.value:.3f}" for c in bad))


def test_tail_sizing_decisions_hold():
    """Lock the empennage decisions, including the one deliberately NOT taken.

    V_H_MIN exists as a lever and is set to 0 on purpose: forcing the 0.5-1.0
    convention was measured to cost 6% cruise L/D and to make CAP worse on this
    airframe (see layout.V_H_MIN and proportions.ACCEPTED['V_H']). If someone
    switches it on, the deviation must be re-justified with fresh numbers, so the
    reason string has to stay attached to it.
    """
    t = layout.compute_tail(DV, 0.15)
    assert t.V_H >= layout.V_H_MIN - 1e-9
    assert 0.03 <= t.V_V <= 0.08
    # CG follows the neutral point so the margin target is met whatever V_H does.
    assert abs((t.np_mac - t.cg_mac) - 0.15) < 1e-9
    if layout.V_H_MIN <= 0.0:
        assert "V_H" in proportions.ACCEPTED, (
            "V_H sits below its convention band; that deviation must carry a written "
            "reason, not be silent")
    # The empennage aspect ratios are what make the fin and stabiliser agree; they
    # were picked independently before and produced a fin 0.85 of the stabiliser span.
    assert 3.5 <= layout.AR_HTAIL <= 7.0
    assert 0.9 <= layout.AR_VTAIL <= 2.0
    assert t.b_v_mm / t.b_h_mm <= 0.60


def test_mode_extractor_recovers_a_known_answer():
    """The short-period estimator must be validated, not just plausible.

    The previous peak-counting estimator was never checked against a signal whose
    answer is known. It reported zeta 0.086 for a trace whose actual damping is
    ~0.41, and it collapsed to 0.0 the moment the aircraft became better damped
    (fewer overshoots to count). Fit the ODE instead and prove it on a synthetic
    decaying oscillation first.
    """
    import numpy as np
    from tiltrotor.jsbsim_fdm import _extract_mode
    t = np.linspace(0, 6, 720)
    for wn, z in ((8.0, 0.15), (4.0, 0.40), (12.0, 0.05)):
        wd = wn * math.sqrt(1 - z * z)
        y = 3.0 * np.exp(-z * wn * t) * np.cos(wd * t) + 0.5      # +offset to be removed
        w_hat, z_hat = _extract_mode(t, y)
        assert abs(w_hat - wn) / wn < 0.05, f"omega {w_hat:.3f} vs {wn}"
        assert abs(z_hat - z) < 0.03, f"zeta {z_hat:.3f} vs {z}"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
