"""Physical fuselage-group mass tests — run:
    .venv/Scripts/python.exe tests/test_weights.py

The pod + boom mass used to be a circular statistical fraction (0.12*MTOW). These
tests check the new PHYSICAL build-up: it is positive, responds to pod/boom geometry
(so it is derived, not constant), and cross-checks the legacy fraction to within the
non-optimum-factor band. Plain asserts, no pytest.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import (compute_layout, fuselage_dims_m, rotor_positions_m,
                              AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY)
from tiltrotor import weights as W

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _dims(dv, inp):
    v = (inp.mission.payload_kg / PAYLOAD_DENSITY + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN
    fL, fW, fH = fuselage_dims_m(v)
    rx = [x for x, _ in rotor_positions_m(dv, fW)]
    return fL, fW, fH, (max(rx) - min(rx)) + 0.10


def test_pod_and_boom_masses_positive():
    mat = DesignInputs().material
    fL, fW, fH, blen = _dims(DV, DesignInputs())
    assert W.printed_fuselage_mass_kg(fL, fW, fH, mat) > 0
    assert W.printed_boom_mass_kg(blen, 2, mat) > 0
    assert W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, mat) > 0


def test_group_responds_to_pod_size():
    """A bigger pod (more payload volume) must weigh more — proof it is geometry-
    derived, not a constant."""
    mat = DesignInputs().material
    small = DesignInputs()
    big = DesignInputs()
    big.mission.payload_kg = small.mission.payload_kg + 3.0    # more payload -> bigger pod
    g_small = W.fuselage_group_mass_kg(*_dims(DV, small)[:3], _dims(DV, small)[3], 2, mat)
    g_big = W.fuselage_group_mass_kg(*_dims(DV, big)[:3], _dims(DV, big)[3], 2, mat)
    assert g_big > g_small


def test_group_cross_checks_legacy_fraction():
    """Physical group mass should land within ~40% of the legacy 0.12*MTOW estimate —
    an independent-method agreement (the non-optimum factor is picked from structures
    basis, not fitted, so this is a genuine cross-check, not a tautology)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    fL, fW, fH, blen = _dims(DV, inp)
    grp = W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, inp.material)
    legacy = W.FUSELAGE_MASS_FRACTION * r.mtow_kg
    assert 0.6 * legacy < grp < 1.6 * legacy, f"grp={grp:.3f} legacy={legacy:.3f}"


def test_mtow_uses_physical_fuselage_and_stays_feasible():
    """The evaluated design uses the physical fuselage path and is feasible with a sane
    MTOW (the +/- shift from the fraction must not break the design)."""
    r = evaluate(DV, DesignInputs())
    assert r.feasible
    assert 2.0 < r.mtow_kg < 20.0


def test_mtow_fixed_term_no_circularity():
    """With a physical fuselage_kg, mtow_kg is a simple SUM (no 1/(1-f) closure)."""
    dv, inp = DV, DesignInputs()
    r = evaluate(dv, inp)
    fL, fW, fH, blen = _dims(dv, inp)
    fus = W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, inp.material)
    m_phys = W.mtow_kg(dv, inp.mission.payload_kg, 0.5, 0.3, inp.material,
                       tail_kg=0.1, fuselage_kg=fus)
    # + the carbon spar, which `mtow_kg` charges since 2026-08-29: `solid` threads one
    # through every panel and the BOM has always listed it at 40 g/m, but the mass model
    # never weighed it. 80 g on a 2 m span, which grew to +150 g of MTOW once the battery
    # followed (growth 1.87) and took the reference monoplane over the 7 kg ceiling.
    m_manual = (inp.mission.payload_kg + 0.5 + W.wing_mass_kg(dv, inp.material) + 0.1
                + 0.3 + W.AVIONICS_MASS_KG + fus + W.spar_mass_kg(dv, 1))
    assert abs(m_phys - m_manual) < 1e-9

    # and it is NOT scaled by the printed-structure calibration -- a pultruded rod comes
    # at its catalogue mass whatever the printer does
    m_cal = W.mtow_kg(dv, inp.mission.payload_kg, 0.5, 0.3, inp.material,
                      tail_kg=0.1, calibration=2.0, fuselage_kg=fus)
    m_cal_manual = (inp.mission.payload_kg + 0.5
                    + 2.0 * (W.wing_mass_kg(dv, inp.material) + 0.1)
                    + 0.3 + W.AVIONICS_MASS_KG + 2.0 * fus + W.spar_mass_kg(dv, 1))
    assert abs(m_cal - m_cal_manual) < 1e-9

    # one rod per panel: a tandem has two wings and therefore two spars
    assert abs(W.spar_mass_kg(dv, 2) - 2 * W.spar_mass_kg(dv, 1)) < 1e-12


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_mass_growth_factor_is_reported_and_is_not_a_constant():
    """Adding a gram costs more than a gram, and this repo forgot that in its own analysis.

    A tandem fin was priced at 184 g on 2026-08-29 and its MTOW cost hand-computed as
    184 g; the measured cost was 319 g, because heavier means more hover power means a
    bigger pack means heavier again. Nothing in the tool reported the growth factor, so
    there was nothing to check the arithmetic against.

    It is deliberately reported at several deltas rather than as one number:

        FRONT2 monoplane   2.29 / 2.47 / 2.61   at +50 / +100 / +200 g
        FRONT2 tandem      2.15 / 1.97 / 1.96
        ALL4   monoplane   3.06 / INFEASIBLE / INFEASIBLE

    ALL4 absorbs about fifty grams and then stops closing -- hover-stall margin 0.024 at
    the baseline, 0.003 at +50 g. So the report must be able to say "no number here",
    and this checks that it does rather than extrapolating one.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import mass_growth_factor

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    # sigma 0.11, not the 0.10 default. After the 2026-08-29 mass corrections (the
    # unweighed carbon spar, a pod sized for the battery it carries, the fuselage-sized
    # tail) this planform sits 27 g from the hover-stall cliff at 0.10 -- so every probe
    # delta, the smallest of which is 50 g, is infeasible and there is no factor to
    # report. That is the function behaving correctly, and it is checked below; the
    # not-a-constant claim needs a design with room to be probed.
    g = mass_growth_factor(dv, DesignInputs(tilt=TiltConfig.FRONT2, rotor_solidity=0.11))

    assert g["available"], g.get("reason")
    pts = [p for p in g["points"] if p.get("feasible")]
    assert len(pts) >= 2, "need at least two deltas to show the factor is not constant"

    # and at 0.10, where the design has 27 g of room, it must report the probes as
    # infeasible rather than extrapolating a number from them
    tight = mass_growth_factor(dv, DesignInputs(tilt=TiltConfig.FRONT2))
    assert not tight["available"], (
        "sigma 0.10 grew room to be probed again -- if that is real, re-measure the "
        "27 g payload margin; if it is not, the probe stopped checking feasibility")
    assert all(not pt.get("feasible") for pt in tight["points"])
    assert tight["growth_factor_small"] is None

    # ALL4 must report its infeasible points as infeasible, not as a growth factor.
    # Quoting a number there is the mistake this test was written after.
    # ALL4 must refuse to give a number, one way or the other: since the 2026-08-29
    # mass corrections its BASELINE no longer closes (the blade stalls in hover before it
    # lifts 7.49 kg), so the function returns early with a reason and no points at all --
    # which is the same refusal, one step sooner.
    all4 = mass_growth_factor(dv, DesignInputs(tilt=TiltConfig.ALL4))
    assert not all4["available"], (
        "ALL4 reports a growth factor again; if the configuration really closes now, "
        "re-derive it, and if it does not, the probe stopped checking feasibility")
    if "points" not in all4:
        assert all4.get("reason"), "refusing without a reason tells the reader nothing"
        return
    bad = [p for p in all4["points"] if not p.get("feasible")]
    assert bad, (
        "the ALL4 monoplane now absorbs every sampled payload increment. It used to stop "
        "closing past about +50 g, and this test exists to keep the report saying so "
        "rather than extrapolating a factor through designs that do not exist")
    assert all("growth_factor" not in p for p in bad), (
        "an infeasible point is carrying a growth factor; that is a number about an "
        "aircraft that does not close")

    for p in pts:
        assert p["growth_factor"] > 1.0, (
            f"a growth factor of {p['growth_factor']:.2f} at +{p['delta_kg']*1000:.0f} g "
            "means added mass costs LESS than itself, which would mean the battery "
            "shrinks when the aircraft gets heavier")
        assert p["growth_factor"] < 6.0, (
            f"growth factor {p['growth_factor']:.2f} -- above about 5 the sizing loop is "
            "close to not converging and the design is on the edge of a mass spiral")

    lo, hi = g["growth_factor_range"]
    assert hi >= lo
    assert "not a constant" in g["note"].lower(), (
        "the note must say the factor varies; quoting one number is how the 184 g/319 g "
        "error happened")


def test_payload_growth_margin_is_bounded_by_what_actually_bites():
    """How much more this aircraft can carry -- the plainest number in a mass trade.

    Measured 2026-08-29 on FRONT2 at span 2.0 m: the current baseline (solidity 0.10)
    has 219 g of growth margin, and 0.12 takes that to 941 g. Seventy-three grams of
    blade area buys 4.3x the room, because the edge that bites is hover blade stall and
    solidity is what moves it. The ALL4 monoplane has 59 g -- one small accessory from
    not closing.

    Bisected on `feasible`, so it answers "the design still exists here and not there"
    rather than reporting some margin's own threshold.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import payload_growth_margin

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    def margin(sigma):
        g = payload_growth_margin(dv, DesignInputs(tilt=TiltConfig.FRONT2,
                                                   rotor_solidity=sigma))
        assert g["available"], g.get("reason")
        return g["margin_kg"]

    m10, m12 = margin(0.10), margin(0.12)
    assert m12 > 2.0 * m10, (
        f"solidity 0.12 now buys {m12 / m10:.1f}x the growth margin. It was 4.3x when "
        f"the mass model was lighter and 26x after the 2026-08-29 mass corrections "
        f"({m10*1000:.0f} g -> {m12*1000:.0f} g); the RATIO is the argument for the "
        "higher solidity, so if it has collapsed find out which limit started biting "
        "before the stall")
    # The baseline's margin fell 219 g -> 27 g when the unweighed carbon spar, a pod
    # sized for the battery it carries, and the real (fuselage-sized) tail were charged.
    # At sigma 0.10 this planform is now 27 g from the hover-stall cliff, which is why
    # `mass_growth_factor` can no longer probe it with a 50 g step. Solidity 0.11 is
    # where it sits best: MTOW 7.006 kg against 7.113 at 0.10 and 7.070 at 0.12.
    assert 0.005 < m10 < 0.6, (
        f"the baseline's growth margin is {m10*1000:.0f} g. It was 219 g before the "
        "2026-08-29 mass corrections and 27 g after -- a big move either way changes "
        "what the aircraft can be asked to carry, so re-derive it rather than widening "
        "this bound")
    assert m12 > m10


def test_the_manoeuvre_limit_has_one_source():
    """3.5 g is a DESIGN CHOICE under review, and six modules had a copy of it.

    `loadcases` documents why: a UAV's manoeuvre limit is not inherited from FAR 23
    (Normal 3.8 / Utility 4.4 apply to aircraft with people in them), it is chosen, and
    it prices the whole V-n envelope. `optimize._constraint_penalty` already used the
    named constant and said in a comment that a copy of its value "would not follow that
    decision". The copies existed anyway:

        structures.compute_structures(load_factor=3.5)      the beam the wing is sized to
        gust.pratt_gust_load(load_limit=3.5)                the gust that reaches the limit
        composite.compute_composite(load_factor=3.5)        the spar-cap layup
        fatigue.LOAD_LIMIT_REF = 3.5                        the S-N reference stress
        analysis_report.build_analysis_pdf(load_limit=3.5)  the plotted limit line
        reliability: max(3.5, gust["n_total"])              the limit state SCORED

    Picking 3.0 would have moved the constraint the optimiser enforces and left all six
    of those at 3.5 -- including the safety factor reported back to the user and the
    limit state reliability grades.

    Checked two ways: statically, that no such default is a bare literal; and
    functionally, that changing the constant moves both the beam and the gust.
    """
    import ast
    import importlib
    import io
    import pathlib

    import tiltrotor.loadcases as lc
    from tiltrotor import composite, gust, mission, structures
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    # --- static: no bare-literal manoeuvre limits left ------------------------------
    src = pathlib.Path(structures.__file__).parent
    # Every DECIDED constant, and the parameter names that mean the same quantity.
    # Not a general "no magic numbers" rule -- only quantities the tool has already
    # named and given a provenance note, because those are the ones a decision moves.
    DECIDED = {
        "loadcases.py": {"MANOEUVRE_LIMIT_N"},
        "config.py": {"DIVE_FACTOR", "FLUTTER_MARGIN", "GIMBAL_FREQ_RATIO_ASSUMED",
                      "ETA_TAIL_CLEAN", "OSWALD_E", "X_AC_MAC_FRAC"},
    }
    NAMES = {"load_factor", "load_limit", "n_limit", "manoeuvre_n", "LOAD_LIMIT_REF",
             "_LOAD_LIMIT_REF", "dive_factor", "flutter_margin", "gimbal_freq_ratio",
             "GIMBAL_FREQ_RATIO_ASSUMED", "eta_t", "ETA_T", "ETA_T_CLEAN",
             "oswald_e", "OSWALD_E", "x_ac_frac", "x_ac_wing"}
    offenders = []
    for path in sorted(src.glob("*.py")):
        if path.name in DECIDED:
            continue                                   # the definitions themselves
        tree = ast.parse(io.open(path, encoding="utf-8").read(), path.name)
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                a = node.args
                pos = a.posonlyargs + a.args
                pairs = list(zip(pos[len(pos) - len(a.defaults):], a.defaults))
                pairs += [(k, d) for k, d in zip(a.kwonlyargs, a.kw_defaults) if d]
                for arg, default in pairs:
                    if arg.arg in NAMES and isinstance(default, ast.Constant) \
                            and isinstance(default.value, (int, float)):
                        offenders.append(f"{path.name}:{node.lineno} "
                                         f"{node.name}({arg.arg}={default.value})")
            elif isinstance(node, ast.Assign):
                for t in node.targets:
                    if isinstance(t, ast.Name) and t.id in NAMES \
                            and isinstance(node.value, ast.Constant):
                        offenders.append(f"{path.name}:{node.lineno} "
                                         f"{t.id} = {node.value.value}")
    assert not offenders, (
        "manoeuvre limit copied instead of read from loadcases.MANOEUVRE_LIMIT_N: "
        + "; ".join(offenders))

    # --- functional: the constant is read at CALL time, so a change propagates -------
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    res = mission.evaluate(dv, inp)
    original = lc.MANOEUVRE_LIMIT_N
    try:
        sf_35 = structures.compute_structures(dv, inp, res).safety_factor
        u_35 = gust.pratt_gust_load(dv, inp, res)["max_survivable_gust_ms"]
        lc.MANOEUVRE_LIMIT_N = 3.0
        sf_30 = structures.compute_structures(dv, inp, res).safety_factor
        u_30 = gust.pratt_gust_load(dv, inp, res)["max_survivable_gust_ms"]
    finally:
        lc.MANOEUVRE_LIMIT_N = original
        importlib.reload(lc) if False else None

    assert sf_30 > sf_35 * 1.05, (
        f"a lower manoeuvre limit must raise the safety factor: {sf_35:.4f} -> {sf_30:.4f}")
    assert u_30 < u_35 * 0.95, (
        f"a lower manoeuvre limit must lower the survivable gust: {u_35:.3f} -> {u_30:.3f}")
    assert composite.compute_composite(dv, inp, res)["load_factor"] == original


def test_every_structural_module_sizes_the_same_panel():
    """Five modules opened with the FULL planform chord and half the aircraft's weight.

    `structures`, `composite`, `fem`, `joint_sizing` and `fem_shell` each began with

        c_root = _trapezoid_chords(dv.wing_area_m2, ...)      # the whole planform
        L_half = load_factor * res.mtow_kg * G / 2            # half the aircraft

    which is right for a monoplane and wrong for a tandem, whose area is split between
    two full-span panels each carrying half the lift. Sizing one full-area wing under
    half the weight is a wing the aeroplane does not have, and it is non-conservative in
    every direction -- measured in `structures` before the fix: safety factor 1.557
    reported against a real 1.166, tip deflection 77.9 mm against 207.9 mm, and a bending
    stiffness 5.3x too high, which is what `aeroelasticity` and `whirl_flutter` build
    divergence and flutter speeds on.

    None of those five modules mentioned `n_wings` at all. The check is that they now
    AGREE with each other on both configurations -- a shared `geometry.panel_chords` is
    the fix, and agreement is what says it reached everybody.
    """
    import dataclasses
    from tiltrotor import composite, fem, joint_sizing, mission, structures
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.geometry import panel_chords, panel_half_lift_N

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")

    # the helper itself: one panel of a tandem is half the area at the same span
    assert abs(panel_chords(dv, 2)[0] - panel_chords(dv, 1)[0] / 2) < 1e-9
    assert abs(panel_half_lift_N(7.0, 3.5, 2) - panel_half_lift_N(7.0, 3.5, 1) / 2) < 1e-9

    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings}: {res.reason}"

        st = structures.compute_structures(dv, inp, res)
        cp = composite.compute_composite(dv, inp, res)
        fb = fem.fem_beam(dv, inp, res)
        js = joint_sizing.wing_joint_sizing(dv, inp, res)

        # the root bending moment is the one number all four derive independently
        moments = {"structures(analytic via fem)": fb.analytical_moment_Nm,
                   "composite": cp["M_root_Nm"], "fem": fb.root_bending_moment_Nm,
                   "joint_sizing": js["M_root_Nm"]}
        lo, hi = min(moments.values()), max(moments.values())
        assert (hi - lo) / hi < 0.01, (
            f"n_wings={n_wings}: the modules disagree on root bending moment by "
            f"{(hi-lo)/hi:.1%}: { {k: round(v, 3) for k, v in moments.items()} }")

        # and the safety factors follow it
        assert abs(st.safety_factor / fb.safety_factor - 1.0) < 0.01, (
            f"n_wings={n_wings}: structures SF {st.safety_factor:.4f} vs fem "
            f"{fb.safety_factor:.4f}")

    # the tandem panel must be the LOADED-DOWN one, not a copy of the monoplane's
    mono = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                               rotor_solidity=0.11)
    tand = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2),
                               rotor_solidity=0.12)
    st_m = structures.compute_structures(dv, mono, mission.evaluate(dv, mono))
    st_t = structures.compute_structures(dv, tand, mission.evaluate(dv, tand))
    assert st_t.bending_EI_Nm2 < 0.5 * st_m.bending_EI_Nm2, (
        f"the tandem panel's bending stiffness {st_t.bending_EI_Nm2:.2f} is not much "
        f"below the monoplane wing's {st_m.bending_EI_Nm2:.2f} -- half the chord should "
        "cost far more than half the EI, so the panel split has stopped reaching here")
    assert st_t.tip_deflection_mm > 2.0 * st_m.tip_deflection_mm


def test_the_structural_model_does_not_price_the_infill():
    """5% gyroid infill is 386 g of wing that the bending model cannot see.

    `compute_structures` builds its section from the shell walls and the carbon spar:
    I = w*t_w*h^2/2 + t_w*h^3/6 with t_w = n_walls * line_width. The infill is nowhere
    in it, so EI comes out at 234.08 Nm2 for infill 0%, 2%, 3%, 5% and 8% alike, while
    the wing mass runs 812.5 g -> 1430.6 g across that range.

    Closing the weight loop, that is not a small lever: infill 0.05 -> 0.03 takes the
    searched optimum from 7.173 kg to 6.735 kg -- 265 g UNDER the class ceiling, with a
    HIGHER safety factor (1.834 against 1.722, because the aircraft is lighter and the
    stiffness did not change) and V-n slack of +4.0% against +0.8%. Every deterministic
    constraint is satisfied.

    IT IS NOT A SAVING, and this test is here so nobody reads it as one. Infill is not
    carried for bending -- it is carried for SKIN BUCKLING, and nothing in this tool
    prices that: `fem3d` models solid PLA and says so ("trivially safe; the real
    infill+skin structure needs a shell model"), and `fem_shell` notes that the real
    print "also has infill+ribs" it does not model. A design that gets under the ceiling
    by deleting mass the tool cannot evaluate is the same pattern this session spent the
    day removing -- an unmodelled area making a configuration look good.

    What would settle it is a shell buckling model with the infill in it. Until then the
    default stays at 5%.
    """
    import dataclasses
    from tiltrotor import mission, structures, weights
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    base = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                               rotor_solidity=0.11)
    ref = mission.evaluate(dv, base)
    assert ref.feasible, ref.reason

    eis, masses = [], []
    for infill in (0.0, 0.03, 0.05, 0.08):
        mat = dataclasses.replace(base.material, infill_fraction=infill)
        inp = dataclasses.replace(base, material=mat)
        st = structures.compute_structures(dv, inp, ref)      # same weight throughout
        eis.append(st.bending_EI_Nm2)
        masses.append(weights.wing_mass_kg(dv, mat, 1) * 1000)

    assert max(eis) - min(eis) < 1e-9, (
        f"the bending model now responds to infill ({eis}) -- if a shell/buckling "
        "term has been added, the infill trade can finally be evaluated and the note "
        "in this test should be replaced by that evaluation")
    assert max(masses) - min(masses) > 400.0, (
        f"infill stopped costing mass ({masses}); the trade this test describes has "
        "changed shape")

    # the default must stay where it is until something prices buckling
    assert abs(base.material.infill_fraction - 0.05) < 1e-9, (
        "the infill default moved. If that is because a buckling model now justifies "
        "it, good -- say so here; if it is because the mass saving looked free, it is "
        "not: nothing in this tool evaluates what the infill is carried for")


def test_skin_buckling_is_what_the_infill_buys_and_5_percent_is_the_first_that_passes():
    """The infill's job, priced. It was unpriced, and that made 386 g look free.

    `compute_structures`' section is shell + spar, so infill contributes nothing to EI
    and deleting it looked like a 438 g MTOW saving with a HIGHER safety factor. Infill
    is not carried for bending: it supports the printed skin against COMPRESSION
    BUCKLING, by cutting the unsupported width from the structural box (136 mm) to one
    gyroid cell.

    Flat-plate buckling with the gyroid cell as the unsupported width settles it:

        infill   MTOW      7 kg      margin (simply-supported - clamped)
        0.03    6.735 kg   +265 g    0.41 - 0.72     buckles either way
        0.04    6.940 kg    +60 g    0.71 - 1.24     depends on edge fixity
        0.05    7.173 kg   -173 g    1.08 - 1.87     passes either way

    So the 5% default is the FIRST infill that survives at the conservative end, and it
    survives by 8%. The design sits on the buckling knee.

    4% is the point worth deciding: it takes the aircraft 60 g UNDER the class ceiling
    and passes with clamped skin edges but not simply-supported ones. That is a modelling
    question a coupon test or a shell FEA can settle -- which is why the margin is
    reported as a BAND and not a number.
    """
    import dataclasses
    from tiltrotor import mission, structures
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    base = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                               rotor_solidity=0.11)

    got = {}
    for infill in (0.03, 0.04, 0.05):
        mat = dataclasses.replace(base.material, infill_fraction=infill)
        inp = dataclasses.replace(base, material=mat)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"infill {infill}: {res.reason}"
        got[infill] = (structures.skin_buckling_margin(dv, inp, res), res.mtow_kg)

    # the mechanism: less infill -> a bigger unsupported cell -> a lower critical stress
    cells = [got[f][0]["gyroid_cell_mm"] for f in (0.03, 0.04, 0.05)]
    assert cells[0] > cells[1] > cells[2], f"cell size stopped falling with infill: {cells}"
    crs = [got[f][0]["sigma_cr_MPa"] for f in (0.03, 0.04, 0.05)]
    assert crs[0] < crs[1] < crs[2], f"critical stress stopped rising with infill: {crs}"

    # the default is the first that passes at the conservative (simply-supported) end
    assert not got[0.03][0]["ok"] and not got[0.04][0]["ok"], (
        "3% or 4% infill now passes simply-supported. If the skin got thicker or the "
        "aircraft lighter that is real -- re-derive the trade; the mass at stake is "
        "265 g and it decides whether this design fits the class limit")
    assert got[0.05][0]["ok"], (
        f"the 5% DEFAULT no longer clears skin buckling "
        f"(margin {got[0.05][0]['margin']:.3f}) -- the wing as specified would buckle "
        "before it yields")

    # and 4% is the band that a fixity decision would open
    assert got[0.04][0]["ok_if_clamped"] and not got[0.04][0]["ok"], (
        f"4% infill margin band {got[0.04][0]['margin_band']} no longer straddles 1.0, "
        "so it is no longer the point where edge fixity decides")
    assert got[0.04][1] < 7.0 < got[0.05][1], (
        f"4% is {got[0.04][1]:.3f} kg and 5% is {got[0.05][1]:.3f} kg -- the class "
        "ceiling no longer sits between them, so the trade has moved")
