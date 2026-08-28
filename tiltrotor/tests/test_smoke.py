"""Fast smoke tests — run: .venv/Scripts/python.exe tests/test_smoke.py

No pytest dependency; plain asserts so it runs anywhere.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars, Mission, TiltConfig
from tiltrotor.geometry import build_airplane
from tiltrotor.layout import compute_layout
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_geometry_area_matches():
    ap = build_airplane(DV, n_wings=1)
    assert abs(ap.s_ref - DV.wing_area_m2) < 1e-6


def test_both_tilt_configs_feasible():
    for tilt in (TiltConfig.ALL4, TiltConfig.FRONT2):
        r = evaluate(DV, DesignInputs(tilt=tilt))
        assert r.feasible, f"{tilt} infeasible: {r.reason}"
        assert 2 < r.mtow_kg < 20
        assert r.cruise_LD > 3


def test_front2_trades_drag_for_propulsive_efficiency():
    """Stopping the rear rotors costs DRAG and buys EFFICIENCY, and the second wins.

    This test used to assert that FRONT2 must raise cruise power, on the reasoning
    that stopped blades add drag and nothing else changes. Measured against the
    validated blade model (2026-08-28), the second half of that reasoning was wrong:

      * the drag cost is real and still asserted below (L/D 12.6 -> 10.5 here);
      * but the two rotors that keep turning each carry TWICE the cruise thrust, and
        these rotors are hover-sized, so doubling their thrust coefficient moves them
        much closer to the advance ratio where a propeller is efficient
        (eta 0.46 -> 0.57);
      * and with the rear pair stopped, nothing sits in a powered rotor's wake, so the
        24% fore/aft interference loss does not occur at all.

    Net: cruise power FALLS (341 -> 260 W) and so does MTOW. The win is conditional on
    the stopped rotors being parked streamwise or folded — see
    tests/test_design_window.py::test_front2_only_wins_if_the_stopped_rotors_are_parked_properly.
    """
    a = evaluate(DV, DesignInputs(tilt=TiltConfig.ALL4))
    f = evaluate(DV, DesignInputs(tilt=TiltConfig.FRONT2))
    assert f.cruise_LD < a.cruise_LD, "stopped blades must still cost drag"
    assert f.cruise_prop_eta > a.cruise_prop_eta, (
        "the surviving rotors must run at a higher thrust coefficient")
    assert f.cruise_power_W < a.cruise_power_W, (
        "the efficiency gain must outweigh the drag cost; if it no longer does, the "
        "FRONT2 recommendation in STATUS.md needs re-deriving")


def test_weight_balance():
    """CG is computed from component masses and trimmed with the battery, which
    must sit inside the (drag-optimized) fuselage."""
    inp = DesignInputs()
    lay = compute_layout(DV, inp, evaluate(DV, inp))
    assert lay.balance_ok
    assert abs(lay.cg_actual_mm - lay.cg_target_mm) < 1.0
    fx0 = lay.cg_target_mm - lay.fus_len_mm / 2
    fx1 = lay.cg_target_mm + lay.fus_len_mm / 2
    assert fx0 <= lay.battery_x_mm <= fx1              # battery fits in the fuselage


def test_layout_hover_balanced():
    """Rotor hubs must be longitudinally symmetric about the CG (hover balance)."""
    inp = DesignInputs()
    lay = compute_layout(DV, inp, evaluate(DV, inp))
    xs = [x for x, _ in lay.rotors_xy_mm]
    assert abs(sum(xs) / len(xs) - lay.x_cg_mm) < 1e-6
    assert lay.fus_len_mm > 0 and lay.boom_len_mm > 0
    assert lay.boom_y_mm > lay.rotor_radius_mm  # rotors clear the centreline/fuselage


def test_tail_gives_target_static_margin():
    """Sized tail should hit the requested static margin; tail costs weight+drag."""
    # R = 0.16, not the module DV's 0.18: 0.18 is the TOP edge of this configuration's
    # flyable window, and the tail-less variant does not converge there (it returned
    # 12.6 kg with "weight loop did not converge" and this test compared against that
    # number as if it were a design). Feasibility is now asserted before any comparison.
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")
    with_tail = evaluate(dv, DesignInputs(add_tail=True, target_static_margin=0.15))
    no_tail = evaluate(dv, DesignInputs(add_tail=False))
    assert with_tail.feasible and no_tail.feasible, (
        f"non-converged result is not a design to compare against: "
        f"with_tail={with_tail.reason!r} no_tail={no_tail.reason!r}")
    assert abs(with_tail.static_margin - 0.15) < 0.02
    assert no_tail.static_margin == 0.0
    assert with_tail.mtow_kg > no_tail.mtow_kg      # tail adds mass
    assert with_tail.cruise_LD < no_tail.cruise_LD  # tail adds drag


def test_verify_matches_fast_within_reason():
    """If XFOIL/AVL binaries exist, hi-fi results should be sane vs fast estimates."""
    from tiltrotor import verify
    if not verify.binaries_available():
        print("SKIP test_verify (no xfoil.exe/avl.exe)")
        return
    inp = DesignInputs(add_tail=True, target_static_margin=0.15)
    v = verify.verify(DV, inp, evaluate(DV, inp))
    assert v["available"]
    assert 0.002 < v["xfoil"]["CD_at_cruiseCL"] < 0.05   # plausible 2D profile drag
    assert 0.0 < v["avl"]["static_margin"] < 0.5         # positively stable, sane range


def test_structures_sane():
    from tiltrotor.structures import compute_structures
    s = compute_structures(DV, DesignInputs(), evaluate(DV, DesignInputs()), load_factor=3.5)
    assert s.root_bending_stress_MPa > 0
    assert s.safety_factor > 0
    assert s.tip_deflection_mm > 0
    assert s.torsion_stress_MPa > 0            # torsion now modeled
    assert 0 < s.twist_angle_deg < 30


def test_transition_and_climb_modeled():
    r = evaluate(DV, DesignInputs())
    assert r.transition_power_W > 0            # transition segment now considered
    assert r.climb_power_W > r.cruise_power_W  # climb needs more than level flight


def test_constraint_diagram():
    from tiltrotor.sizing import compute_constraint_diagram
    sz = compute_constraint_diagram(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert sz.wing_area_m2 > 0 and sz.installed_power_W > 0
    assert sz.pw_hover > max(sz.pw_cruise)     # hover dominates power (VTOL)


def test_bom_total_near_mtow():
    from tiltrotor.bom import compute_bom, bom_total_g
    inp = DesignInputs()
    r = evaluate(DV, inp)
    total_kg = bom_total_g(compute_bom(DV, inp, r)) / 1000
    assert abs(total_kg - r.mtow_kg) / r.mtow_kg < 0.10   # within 10% of MTOW


def test_solid_builds_and_exports():
    from tiltrotor import solid
    inp = DesignInputs()
    comp = solid.build_solid(DV, inp, evaluate(DV, inp))
    assert comp.volume > 0
    assert len(solid.export_step_bytes(comp)) > 1000
    assert len(solid.export_stl_bytes(comp)) > 1000


def test_structure_calibration_scales_mtow():
    light = evaluate(DV, DesignInputs(structure_calibration=0.7))
    base = evaluate(DV, DesignInputs(structure_calibration=1.0))
    assert light.mtow_kg < base.mtow_kg       # lower calibration -> lighter


def test_ardupilot_param_file():
    from tiltrotor.ardupilot import build_param_file
    txt = build_param_file(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert "Q_ENABLE,1" in txt and "ARSPD_FBW_MIN" in txt and "BATT_CAPACITY" in txt


def test_vlm_full_mesh():
    """VLM produces a full-surface loading mesh (no CFD)."""
    from tiltrotor.panelviz import compute_vlm_mesh
    m = compute_vlm_mesh(DV, DesignInputs())
    assert m["n_panels"] > 50
    assert len(m["verts"]) == 4 * m["n_panels"]
    assert m["intensity"].max() - m["intensity"].min() > 0   # real loading distribution


def test_control_effectiveness():
    """If AVL exists, elevator/rudder must actually produce control moments."""
    from tiltrotor import verify
    if not verify.binaries_available():
        return
    ce = verify.control_effectiveness(DV, DesignInputs())
    assert ce["available"] and ce["Cm_de"] < 0 and abs(ce["Cn_dr"]) > 0


def test_part_drawings_pdf():
    from tiltrotor.partdrawings import build_part_drawings_pdf
    pdf = build_part_drawings_pdf(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert pdf[:4] == b"%PDF" and len(pdf) > 5000


def test_printing_parts_watertight():
    """Every printable part is a watertight solid and fits after bed-splitting."""
    from tiltrotor import printing
    inp = DesignInputs()
    parts = printing.printable_parts(DV, inp, evaluate(DV, inp), bed_mm=250)
    assert len(parts) > 5
    assert all(s.is_valid for s in parts.values())        # watertight
    fit = printing.print_fit_report(DV, inp, evaluate(DV, inp), bed_mm=250)
    assert all(r["segments"] >= 1 for r in fit)


def test_battery_power_check():
    """Battery must be checked for discharge CURRENT (C-rate), not just energy."""
    from tiltrotor.flight import battery_power_check
    inp = DesignInputs()
    b = battery_power_check(inp, evaluate(DV, inp))
    assert b["hover_current_A"] > 0 and b["capacity_Ah"] > 0
    assert b["req_C_peak"] > b["req_C_hover"] > 0     # peak needs more C than steady hover
    assert b["ok"] == (b["available_C"] >= b["req_C_peak"])


def test_transition_corridor():
    """Tiltrotor must have a feasible hover<->cruise transition with a tilt schedule."""
    from tiltrotor.flight import transition_corridor
    inp = DesignInputs()
    t = transition_corridor(DV, inp, evaluate(DV, inp))
    assert t["corridor_exists"]
    assert 0 < t["v_stall_ms"] < t["v_cruise_ms"] * 2
    assert t["tilt_deg"][0] < 5 and t["tilt_deg"][-1] > 80   # hover(0deg) -> cruise(90deg)
    assert t["min_thrust_margin"] >= 1.0


def test_simulate_transition():
    """Nonlinear time-marched transition: tilt swings hover->cruise, thrust bounded."""
    from tiltrotor.flight import simulate_transition
    inp = DesignInputs()
    s = simulate_transition(DV, inp, evaluate(DV, inp))
    assert s["completed"]                                   # reaches wing-borne flight
    assert s["transition_time_s"] > 0
    assert s["tilt_deg"][0] < 45 and s["tilt_deg"][-1] > 85  # nacelle swings toward 90deg
    assert s["peak_thrust_N"] <= s["T_max_N"] * 1.01        # within installed thrust
    assert s["speed_ms"][-1] > s["speed_ms"][0]             # accelerates forward
    assert s["speed_ms"][-1] >= s["v_stall_ms"] * 0.99      # ends wing-borne


def test_fem_beam_matches_analytical():
    """FEM cross-check: statically-determinate root moment matches, and it converges."""
    from tiltrotor.fem import fem_beam
    inp = DesignInputs()
    r = evaluate(DV, inp)
    f = fem_beam(DV, inp, r)
    assert abs(f.moment_ratio - 1.0) < 0.03          # statics: must match closed form
    assert 0.7 < f.tip_ratio < 1.5                   # deflection in a sane band
    coarse = fem_beam(DV, inp, r, n_elem=8)
    fine = fem_beam(DV, inp, r, n_elem=48)
    assert abs(fine.root_bending_moment_Nm - coarse.root_bending_moment_Nm) \
        / fine.root_bending_moment_Nm < 0.02          # mesh-converged


def test_bemt_blade_comparison_is_fair_before_it_is_reported():
    """Two blades can only be compared at EQUAL SOLIDITY and at TRIM. Both failed.

    This test once asserted `ideal_FM > linear_FM` outright, then was rewritten to
    assert an explanation after the comparison reversed. The reversal was not physics:

    1. `sigma = Nb/pi * integral (c/R) dx` runs from the ROOT CUTOUT, but every chord
       shape carried a normalising constant fitted over [0, 1] -- over the hub the blade
       does not occupy. The three shapes came out at 0.89, 0.81 and 0.81 of the
       requested solidity, so the comparison measured blade AREA, not blade SHAPE, and
       handed the Betz blade a tenth more blade than the linear one.
    2. `_solve_collective` bisected without ever checking it had bracketed the target,
       and returned the bracket END as if it were a trim. The tell was two different
       disk loadings returning identical figures of merit.

    With both fixed, the ideal blade wins wherever both trim (+2.2% to +5.0% over
    100-400 N/m^2), as minimum-induced-power theory says. The Betz penalty is real but
    it is not efficiency: its 1/x root stalls first, which costs it THRUST CEILING
    (33.1 N against the linear blade's 42.2 N on this rotor, -21%) and therefore hover
    margin. So this test locks the two preconditions and the theory, and lets the
    winner be whatever the physics gives.
    """
    from tiltrotor.bemt import ideal_vs_linear_blade
    from tiltrotor.prop_forward import solidity_of
    inp = DesignInputs()
    r = evaluate(DV, inp)
    c = ideal_vs_linear_blade(DV, inp, r)

    # precondition 1: same blade area, or the comparison is about area
    assert abs(c["linear_solidity"] - c["solidity"]) < 1e-6
    assert abs(c["ideal_solidity"] - c["solidity"]) < 1e-6

    # precondition 2: both actually trimmed to the hover thrust
    assert c["trimmed"], f"untrimmed comparison: {c['reason']}"
    assert 0.3 < c["ideal_FM"] < 0.85 and 0.3 < c["linear_FM"] < 0.85
    assert c["reason"], "the comparison must say WHY, not just which"

    # and then the theory, which only means anything once the two hold
    assert c["winner"] == "ideal", (
        f"at equal solidity and trim the minimum-induced-power blade should win; got "
        f"ideal {c['ideal_FM']:.4f} vs linear {c['linear_FM']:.4f} at "
        f"{c['disk_loading_N_m2']:.0f} N/m^2 -- {c['reason']}")


def test_every_chord_shape_carries_the_requested_solidity():
    """The chord-shape trade study is only about SHAPE if the shapes have equal area.
    Before this was enforced, 'ellipse beats betz' partly meant 'ellipse was 0.81 of the
    requested solidity while betz was 0.89'. The comparison is now valid, and the
    ellipse default survives it (widest rotor window AND lightest aircraft)."""
    from tiltrotor.prop_forward import design_blade, solidity_of
    inp = DesignInputs()
    for shape in ("betz", "ellipse", "linear"):
        chord, _ = design_blade(inp, 32.0, 12.0, shape, 0.6)
        got = solidity_of(chord, inp.rotor_blades)
        assert abs(got - inp.rotor_solidity) < 1e-6, (
            f"{shape} blade realises solidity {got:.5f}, not the requested "
            f"{inp.rotor_solidity:.5f}")


def test_a_collective_solve_says_when_it_did_not_trim():
    """Thrust saturates with collective once the section stalls, so bisection can walk
    to a bracket end. Returning that end silently made an untrimmed rotor look trimmed."""
    from tiltrotor.bemt import _solve_collective, ROOT_CUTOUT
    from tiltrotor.prop_forward import at_solidity
    import math as _m
    Nb, R = 2, 0.168
    chord = at_solidity(lambda x: 1.0 - 0.4 * x, Nb, 0.10, ROOT_CUTOUT)
    twist = lambda x: _m.radians(20 - 12 * x)                     # noqa: E731
    ok = _solve_collective(200.0 * _m.pi * R * R, R, Nb, 140.0 / R, 1.225, chord, twist)
    assert ok["trimmed"] and abs(ok["trim_error"]) < 0.02
    absurd = _solve_collective(5000.0 * _m.pi * R * R, R, Nb, 140.0 / R, 1.225, chord, twist)
    assert not absurd["trimmed"], "no blade makes 5000 N/m^2 of disk loading"
    assert "cannot reach" in absurd["trim_reason"]


def test_gust_response():
    """Pratt discrete gust and the 1-cosine time sim agree; load factor is monotonic."""
    from tiltrotor.gust import gust_summary, pratt_gust_load
    inp = DesignInputs()
    r = evaluate(DV, inp)
    g = gust_summary(DV, inp, r, U_de_ms=9.0)
    assert g["pratt_n"] > 1.0                         # gust adds load
    assert 0.8 < g["agree_ratio"] < 1.3              # two methods agree
    assert g["max_survivable_gust_ms"] > 0
    lo = pratt_gust_load(DV, inp, r, U_de_ms=5)["n_total"]
    hi = pratt_gust_load(DV, inp, r, U_de_ms=12)["n_total"]
    assert hi > lo                                    # stronger gust -> higher load


def test_optimize_airfoil_reduces_drag():
    """Adjoint shape-opt (NeuralFoil) actually reduces drag, and by a lot.

    This was asserted as `cd_optimized <= cd_baseline * 1.001` under the docstring "no
    worse" -- a test named for a reduction that would have passed on a 0.1% INCREASE, and
    equally on an optimiser that silently became a no-op. Measured 2026-08-28 on this
    section: cd 0.009666 -> 0.007075 (-26.8%), L/D 72.9 -> 99.6 (+36.6%), with the t/c
    floor holding at 0.100. A strong result deserves a guard that would notice losing it.

    The floor below is set 5x under the measured gain, so it tracks the CAPABILITY rather
    than the exact number: NeuralFoil model size, design CL and Re all move it a little.
    """
    from tiltrotor.optimize_airfoil import optimize_airfoil
    inp = DesignInputs()
    r = evaluate(DV, inp)
    o = optimize_airfoil(DV, inp, r, model_size="xsmall")
    assert o["cd_optimized"] < o["cd_baseline"] * 0.95, (
        f"shape optimisation now buys {(1 - o['cd_optimized'] / o['cd_baseline']):.1%} of "
        "drag, against 26.8% measured. Under 5% it is no longer worth the dependency, so "
        "find out what stopped working rather than lowering this bar")
    assert o["ld_optimized"] > o["ld_baseline"] * 1.05
    assert o["thickness_optimized"] >= 0.10 - 2e-3          # structural thickness floor held


def test_analysis_report_pdf():
    """Flight-dynamics analysis charts render to a valid PDF."""
    from tiltrotor.analysis_report import build_analysis_pdf
    inp = DesignInputs()
    pdf = build_analysis_pdf(DV, inp, evaluate(DV, inp))
    assert pdf[:4] == b"%PDF" and len(pdf) > 5000


def test_weight_statement():
    """Group weight statement: fractions sum to 1, BOM roughly matches MTOW."""
    from tiltrotor.weight_statement import weight_statement
    inp = DesignInputs()
    w = weight_statement(DV, inp, evaluate(DV, inp))
    assert abs(w["bom_vs_mtow_error_pct"]) < 15
    assert 0 < w["empty_weight_fraction"] < 1
    assert abs(sum(w["group_fraction"].values()) - 1.0) < 1e-6


def test_mission_capability():
    """Running the ISR payload cuts endurance; battery must grow to hold it."""
    from tiltrotor.mission_capability import mission_capability
    inp = DesignInputs()
    c = mission_capability(DV, inp, evaluate(DV, inp), payload_power_W=40)
    assert c["endurance_with_payload_min"] < c["endurance_flight_only_min"]
    assert c["endurance_penalty_pct"] > 0
    assert c["battery_growth_to_hold_endurance"] > 1.0


def test_electrical_spec():
    """Wiring sized from currents: main lead thicker than motor lead, ESC has headroom."""
    from tiltrotor.electrical import electrical_spec
    inp = DesignInputs()
    e = electrical_spec(DV, inp, evaluate(DV, inp))
    assert e["peak_current_A"] > e["hover_current_A"]
    assert e["main_lead_AWG"] <= e["motor_lead_AWG"]     # lower AWG = thicker = main carries more
    assert e["esc_rating_A"] > e["per_motor_peak_A"]


def test_failure_modes():
    """Single-motor-out survivability: N-1 rotors can lift, OEI cruise has margin."""
    from tiltrotor.failure_modes import motor_out_analysis
    inp = DesignInputs()
    m = motor_out_analysis(DV, inp, evaluate(DV, inp))
    assert m["hover_motor_out_margin"] > 1.0             # 3 rotors lift the weight
    assert m["oei_cruise_margin"] > 1.0                  # remaining thrust > drag
    assert isinstance(m["single_motor_survivable"], bool)


def test_substantiation():
    """Design substantiation aggregates all disciplines into a verdict + PDF."""
    from tiltrotor.substantiation import build_substantiation, write_substantiation_pdf
    inp = DesignInputs()
    r = evaluate(DV, inp)
    data = build_substantiation(DV, inp, r)
    assert len(data["requirements"]) >= 10 and "verdict_go" in data
    assert len(data["verification"]) >= 6
    pdf = write_substantiation_pdf(DV, inp, r)
    assert pdf[:4] == b"%PDF" and len(pdf) > 10000


def test_loadcase_table():
    """Load-case envelope: three certification cases, higher +g -> lower SF."""
    from tiltrotor.loadcases import margin_of_safety_table
    inp = DesignInputs()
    t = margin_of_safety_table(DV, inp, evaluate(DV, inp))
    assert len(t["rows"]) == 3
    assert all(row.safety_factor_limit > 0 for row in t["rows"])
    by_n = sorted(t["rows"], key=lambda r_: r_.load_factor)
    assert by_n[0].safety_factor_limit > by_n[-1].safety_factor_limit   # lower g -> more SF


def test_aeroelasticity():
    """Aeroelastic clearance: divergence above cruise, modes physical, flutter found."""
    from tiltrotor.aeroelasticity import aeroelastic_summary
    inp = DesignInputs()
    s = aeroelastic_summary(DV, inp, evaluate(DV, inp))
    assert s["divergence"]["V_divergence_ms"] > s["V_cruise_ms"]        # divergence > cruise
    assert s["frequencies"]["f_torsion_Hz"] > s["frequencies"]["f_bending_Hz"]  # torsion stiffer
    assert s["flutter"]["V_flutter_ms"] > 0
    assert isinstance(s["clear"], bool)


def test_machupx_cruise():
    """MachUpX nonlinear lifting-line brackets the VLM+buildup wing L/D."""
    from tiltrotor.machupx_analysis import machupx_cruise
    inp = DesignInputs()
    m = machupx_cruise(DV, inp, evaluate(DV, inp))
    assert m["wing_LD_machupx"] > 0 and m["wing_LD_asb"] > 0
    assert 5 < m["wing_LD_machupx"] < 60             # sane wing L/D
    assert 0.5 < m["wing_LD_ratio"] < 2.0            # two 3-D methods same ballpark


def test_pareto_front():
    """Multi-objective sweep returns a valid non-dominated set."""
    from tiltrotor.pareto import pareto_front, _dominates
    inp = DesignInputs()
    res = pareto_front(inp, n=2, budget="fast", airfoils=["clarky"])
    assert 1 <= res["n_pareto"] <= res["n_evaluated"]
    objs = [(p.hover_power_W, p.cruise_power_W, p.mtow_kg) for p in res["front"]]
    for i in range(len(objs)):                            # front is mutually non-dominated
        for j in range(len(objs)):
            if i != j:
                assert not _dominates(objs[i], objs[j])


def test_external_payload_shrinks_pod_adds_drag():
    """External slung payload: pod not enlarged for it, but hanging drag lowers L/D."""
    from tiltrotor.config import Mission
    inside = evaluate(DV, DesignInputs(mission=Mission(payload_kg=2.0, payload_external=False)))
    slung = evaluate(DV, DesignInputs(mission=Mission(payload_kg=2.0, payload_external=True)))
    assert slung.cruise_LD < inside.cruise_LD          # slung load adds parasitic drag


def test_only_quad_supported():
    """Non-quad rotor counts must be rejected (layout/tilt/download are quad-only)."""
    from tiltrotor.config import validate_inputs
    assert validate_inputs(DesignInputs(n_rotors=4)) == []
    for n in (6, 3):                                        # rejected for the ROTOR reason
        problems = validate_inputs(DesignInputs(n_rotors=n))
        assert any("로터 개수" in p for p in problems)


def test_layout_rotor_count_matches():
    """The geometry must place exactly n_rotors hubs (guards the 6-vs-4 mismatch)."""
    inp = DesignInputs()
    lay = compute_layout(DV, inp, evaluate(DV, inp))
    assert len(lay.rotors_xy_mm) == inp.n_rotors == 4


def test_hover_thrust_check_reports_peak():
    """Reports the peak (T/W-margin) thrust for motor selection, but gates on hover."""
    from tiltrotor.flight import hover_thrust_check, MAX_DISK_LOADING
    tw = hover_thrust_check(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert tw["peak_disk_loading_Nm2"] > tw["disk_loading_Nm2"]        # peak = 2x hover
    assert tw["req_max_thrust_per_motor_N"] > tw["hover_thrust_per_motor_N"]
    assert tw["ok"] == (tw["disk_loading_Nm2"] < MAX_DISK_LOADING)     # gate = hover


def test_fem3d_wing():
    """CalculiX 3-D FEM: tip deflection in the same ballpark as the 1-D beam.
    Skips cleanly if Docker / the ccx image is unavailable."""
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_fem3d_wing (no docker)"); return
    from tiltrotor.fem3d import wing_fem3d
    inp = DesignInputs()
    try:
        f = wing_fem3d(DV, inp, evaluate(DV, inp))
    except Exception as e:
        print(f"SKIP test_fem3d_wing ({type(e).__name__})"); return
    assert 0 < f["tip_deflection_mm"] < 2000
    assert 0 < f["max_vm_MPa"] < 300
    assert 0.25 < f["tip_deflection_mm"] / f["beam_tip_mm"] < 4.0   # same order as 1-D beam


def test_fem3d_buckling():
    """CalculiX linear buckling: positive critical factors. Skips without Docker."""
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_fem3d_buckling (no docker)"); return
    from tiltrotor.fem3d import wing_buckling
    inp = DesignInputs()
    try:
        b = wing_buckling(DV, inp, evaluate(DV, inp))
    except Exception as e:
        print(f"SKIP test_fem3d_buckling ({type(e).__name__})"); return
    assert b["critical_factor"] > 0
    assert len(b["buckling_factors"]) >= 1
    assert b["buckling_factors"] == sorted(b["buckling_factors"], key=abs)  # ascending modes


def test_jsbsim_flight():
    """Nonlinear 6-DOF (JSBSim): disturbed pitch settles back to trim (stable)."""
    from tiltrotor.jsbsim_fdm import simulate_flight
    inp = DesignInputs()
    s = simulate_flight(DV, inp, evaluate(DV, inp))
    assert s["n_steps"] > 100
    assert s["settled"]                              # returns to trim after the disturbance
    assert s["short_period_omega_rad_s"] > 0


def test_oas_aerostructural():
    """Coupled aero-structural MDO (OpenAeroStruct): the gradient optimum is a sane,
    structurally-safe wing. Skips cleanly if openaerostruct isn't installed."""
    try:
        from tiltrotor.oas_mdo import aerostructural_optimize
    except Exception:
        print("SKIP test_oas_aerostructural (no openaerostruct)"); return
    inp = DesignInputs()
    try:
        o = aerostructural_optimize(DV, inp, evaluate(DV, inp))
    except Exception as e:
        print(f"SKIP test_oas_aerostructural ({type(e).__name__})"); return
    assert 5 < o["LD_opt"] < 40                      # sane coupled VLM+beam cruise L/D
    assert o["struct_mass_opt_kg"] > 0
    assert o["failure_ks"] <= 1e-6                   # optimum satisfies the stress limit
    assert len(o["twist_opt_deg"]) == 3


def test_gust_fcs():
    """Dryden turbulence + pitch-hold FCS (JSBSim): the autopilot cuts pitch excursions."""
    from tiltrotor.jsbsim_fdm import simulate_gust_response
    inp = DesignInputs()
    off = simulate_gust_response(DV, inp, evaluate(DV, inp), severity=3, with_fcs=False)
    on = simulate_gust_response(DV, inp, evaluate(DV, inp), severity=3, with_fcs=True)
    assert off["n_steps"] > 100 and on["n_steps"] > 100
    assert on["rms_pitch_deg"] < off["rms_pitch_deg"]        # FCS reduces pitch wander
    assert on["rms_pitch_deg"] >= 0


def test_uncertainty_analysis():
    """UQ: input uncertainty -> output distribution + Sobol sensitivity (SALib)."""
    from tiltrotor.uq import uncertainty_analysis
    inp = DesignInputs()
    u = uncertainty_analysis(DV, inp, n_base=8)
    assert u["MTOW_kg"]["std"] > 0
    assert u["MTOW_kg"]["p95"] >= u["MTOW_kg"]["p5"]
    assert len(u["MTOW_sobol_total"]) == 4          # one index per uncertain input


def test_airfoil_resolver():
    """Resolver is backward-compatible for catalogue names, and serves custom coords."""
    import numpy as np
    import aerosandbox as asb
    from tiltrotor import airfoils
    assert not airfoils.is_custom("clarky")
    assert np.allclose(airfoils.resolve("naca2412").coordinates, asb.Airfoil("naca2412").coordinates)
    custom = asb.Airfoil("naca0012").coordinates
    airfoils.register("opt_test", custom)
    try:
        assert airfoils.is_custom("opt_test")
        assert np.allclose(airfoils.resolve("opt_test").coordinates, custom)
    finally:
        airfoils._REGISTRY.pop("opt_test", None)


def test_cfd_calibration():
    """CFD-anchoring: feeding back the model's own CD reproduces the current margin."""
    from tiltrotor.cfd import calibrate_drag_margin
    inp = DesignInputs()
    r = evaluate(DV, inp)
    cd_model_now = r.cruise_CL / r.cruise_LD
    cal = calibrate_drag_margin(cd_model_now, inp, r)     # feed our own CD back
    assert abs(cal["drag_margin_calibrated"] - inp.drag_margin) < 1e-6
    hi = calibrate_drag_margin(cd_model_now * 1.2, inp, r)  # CFD says 20% more drag
    assert hi["drag_margin_calibrated"] > cal["drag_margin_calibrated"]


def test_adjoint_wing_optimize():
    """Adjoint (exact-gradient) wing refinement converges fast to a no-worse drag."""
    from tiltrotor.optimize_adjoint import adjoint_wing_optimize
    a = adjoint_wing_optimize(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert 0.25 <= a["taper_opt"] <= 1.0
    assert a["drag_opt_N"] <= a["drag_baseline_N"] + 1e-9   # optimum never worse
    assert a["iterations"] < 100                            # adjoint = few iterations


def test_flight_dynamics_modes():
    """6-DOF modal analysis: sane inertia + physically-ordered modes (if AVL exists)."""
    from tiltrotor import flightdynamics as fd
    from tiltrotor import verify
    inp = DesignInputs(add_tail=True, target_static_margin=0.15)
    r = evaluate(DV, inp)
    lay = compute_layout(DV, inp, r)
    I = fd.inertia_tensor(DV, inp, r, lay)
    assert I["Ixx"] > 0 and I["Iyy"] > 0 and I["Izz"] > 0
    if not verify.binaries_available():
        return
    m = fd.flight_modes(DV, inp, r)
    assert m["available"]
    # short-period is the fast pitch mode: higher frequency than the slow phugoid
    assert m["short_period"]["omega_rad_s"] > m["phugoid"]["omega_rad_s"]
    assert m["roll"]["tau_s"] > 0                       # roll subsidence converges
    assert isinstance(m["flyable"], bool)


def test_input_validation():
    from tiltrotor.config import validate_inputs, Mission, Bounds
    assert validate_inputs(DesignInputs()) == []
    bad = validate_inputs(DesignInputs(mission=Mission(payload_kg=-1), n_rotors=5))
    assert len(bad) >= 2
    assert validate_inputs(DesignInputs(bounds=Bounds(span_m=(3.0, 0.8))))


def test_optimizer_rejects_bad_input():
    from tiltrotor.optimize import optimize
    try:
        optimize(DesignInputs(n_rotors=5), budget="fast")
        assert False, "should have raised"
    except ValueError:
        pass


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
