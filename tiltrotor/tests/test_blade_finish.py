"""Blade surface finish — the assumption the section model was making silently.

`prop_forward.SECTION` is anchored on the UIUC propellers, which are INJECTION MOULDED.
This aircraft's blades are FDM-printed, and at the blade's own Reynolds number that is
not the same surface: Schlichting's admissible roughness at the 75% station (c ~ 26 mm,
Re ~ 1e5) is only ~26 um of equivalent sand-grain roughness, while printed surfaces run
k_s ~ 5 Ra = 37-85 um (Polymers 2025, 17(8), 1015). Printed blades are rough even at
best quality, and the model was implicitly assuming a finish nobody had specified.

Locked here:
1. The roughness model says printed blades are NOT hydraulically smooth, and smoothed
   ones are.
2. A rougher finish costs figure of merit and cruise efficiency, monotonically.
3. The default is a real printed finish, not the smooth anchor.
4. Only the FRICTION share of cd0 scales with roughness — pressure drag does not. (An
   earlier pass here scaled all of cd0 and reported the aircraft as unflyable off the
   bed; that was the weighting, not the physics.)
"""
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, prop_forward as pf
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

DV = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                twist_deg=-3.0, rotor_radius_m=0.16, airfoil="naca4412")


def test_printed_blades_are_not_hydraulically_smooth_at_this_reynolds_number():
    smooth = pf.roughness_cd0_factor("smoothed", 0.026, 1.0e5)
    assert smooth["hydraulically_smooth"], "a smoothed blade should be below k_adm"
    assert abs(smooth["cd0_factor"] - 1.0) < 1e-9, "and cost nothing"
    for finish in ("petg_0.1mm", "pla_0.1mm", "pla_0.2mm"):
        d = pf.roughness_cd0_factor(finish, 0.026, 1.0e5)
        assert not d["hydraulically_smooth"], (
            f"{finish} (k_s {d['ks_m'] * 1e6:.0f} um) should exceed the admissible "
            f"{d['admissible_ks_m'] * 1e6:.0f} um at this Reynolds number")
        assert d["cd0_factor"] > 1.0


def test_only_the_friction_share_of_cd0_scales_with_roughness():
    """Pressure/form drag does not care about surface finish. Scaling all of cd0 by the
    skin-friction ratio over-states the penalty — enough, on an earlier pass, to report
    this aircraft as unable to hover off the print bed."""
    d = pf.roughness_cd0_factor("pla_0.2mm", 0.026, 1.0e5, friction_share=0.6)
    full = pf.roughness_cd0_factor("pla_0.2mm", 0.026, 1.0e5, friction_share=1.0)
    assert 1.0 < d["cd0_factor"] < full["cd0_factor"]
    assert abs(full["cd0_factor"] - d["cf_ratio"]) < 1e-9


def test_a_rougher_blade_costs_figure_of_merit_and_cruise_efficiency():
    prev_fm = prev_eta = None
    for finish in ("smoothed", "petg_0.1mm", "pla_0.1mm", "pla_0.2mm"):
        inp = replace(DesignInputs(tilt=TiltConfig.FRONT2), blade_surface_finish=finish)
        res = mission.evaluate(DV, inp)
        assert res.feasible, f"{finish} should still fly, just worse: {res.reason}"
        fm = (res.prop_info or {})["hover_FM"]
        if prev_fm is not None:
            assert fm < prev_fm, f"{finish} must cost hover FM against the finish before it"
            assert res.cruise_prop_eta < prev_eta, f"{finish} must cost cruise efficiency"
        prev_fm, prev_eta = fm, res.cruise_prop_eta


def test_the_default_is_a_printed_finish_not_the_smooth_anchor():
    inp = DesignInputs()
    assert inp.blade_surface_finish != "smoothed", (
        "defaulting to the smooth anchor would silently assume a surface finish this "
        "aircraft does not have")
    assert inp.blade_surface_finish in pf.SURFACE_FINISH_RA_M


def test_the_section_model_can_actually_be_changed_at_runtime():
    """Guard against the default-evaluated-once trap: `section: Section = SECTION` bound
    the model at import, so reassigning prop_forward.SECTION silently did nothing and a
    whole class of sensitivity study returned identical numbers."""
    base = pf.SECTION
    try:
        pf.SECTION = pf.Section(cd0=base.cd0 * 2.0)
        pf._BLADE_CACHE.clear()
        mission._PROP_CACHE.clear()
        rough = mission.evaluate(DV, DesignInputs(tilt=TiltConfig.FRONT2))
        pf.SECTION = base
        pf._BLADE_CACHE.clear()
        mission._PROP_CACHE.clear()
        clean = mission.evaluate(DV, DesignInputs(tilt=TiltConfig.FRONT2))
        assert rough.hover_power_W != clean.hover_power_W, (
            "changing prop_forward.SECTION had no effect — the section model is frozen "
            "at import again")
    finally:
        pf.SECTION = base
        pf._BLADE_CACHE.clear()
        mission._PROP_CACHE.clear()


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
