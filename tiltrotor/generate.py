"""One-shot output generator — no web app needed.

Runs the optimizer and writes every deliverable to ./outputs/ :
  tiltrotor.step        multi-body STEP (each part a separate body for Fusion)
  tiltrotor.stl         fused STL for slicing / CFD
  design_full.pdf       wing detail + GA + solid-projected 3-view + struct/BOM
  part_drawings.pdf     4 fabrication sheets (wing/boom/fuselage/tail)
  BOM.csv               bill of materials
  ardupilot.param       ArduPilot QuadPlane parameter file
  SUMMARY.txt           key numbers + full flight-worthiness / dynamics report
  analysis_report.pdf   flight-dynamics charts (transition trajectory + gust response)
  substantiation.pdf    requirements-compliance + margins + verification-status (V&V)

Usage:  python generate.py [fast|normal|thorough] [front2] [tandem] [lc] [robust]
                          [span=<m>] [sigma=<blade solidity>] [payload=<kg>]
                          [shear=<motor shear stress Pa>] [tip=<tip speed m/s>]
        default: fast.  pins the span (this project fixes it at 2.0 m);
        MTOW is held under DesignInputs.mtow_limit_kg (7 kg, Korean class-3).
"""
import sys
import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))
import warnings
warnings.filterwarnings("ignore")

from tiltrotor.config import DesignInputs
from tiltrotor.optimize import optimize
from tiltrotor import solid, export, bom, ardupilot, flight, flightdynamics, fem, structures, bemt, gust
from tiltrotor.partdrawings import build_part_drawings_pdf
from tiltrotor.layout import compute_layout

_ARGS = [a.lower() for a in sys.argv[1:]]
BUDGET = next((a for a in _ARGS if a in ("fast", "normal", "thorough")), "fast")
ROBUST = "robust" in _ARGS          # `python generate.py thorough robust` -> RBDO-lite design
# `python generate.py normal front2` stops the rear rotors in cruise. Not a preference:
# with the corrected rotor physics the ALL4 optimum comes out at 7.20 kg, over the 7 kg
# Korean class-3 ceiling, while FRONT2 lands well under it (6.28 kg on the AR-13 sweep
# after the 2026-08-28 blade audit; it read 6.66 kg before). It carries a build requirement
# (folding props, or an ESC that parks the stopped blades streamwise) because a
# fixed-pitch prop cannot feather -- see STATUS.md.
FRONT2 = "front2" in _ARGS
# `python generate.py fast span=2.0` pins the span instead of letting the optimiser pick
# it. This project fixes span at 2.0 m (airframe/transport requirement), and the default
# run had been returning 2.04 m simply because span is a free variable over (0.8, 3.0) --
# the tool could express the constraint, the deliverable just never used it.
SPAN_M = next((float(a.split("=", 1)[1]) for a in _ARGS if a.startswith("span=")), None)
# `python generate.py fast tandem span=2.0` builds the TANDEM (n_wings=2).
#
# THAT ADVANTAGE DID NOT SURVIVE BEING MODELLED. It was measured against a tandem whose
# hover wake was integrated over a single full-area wing at x=0 and whose rotors were
# placed at the single-wing 0.25 MAC -- so a tandem and a monoplane returned exactly the
# same hover download, 1.0301. The tandem's rear rotors sit directly over its rear wing:
# the real overlap is 680.7 cm2 against 171.7 and the download is 1.1193 (fixed
# 2026-08-29 in `propulsion._wing_wake_overlap` / `layout.rotor_positions`).
#
# Re-measured on the reference planform (AR 10.43, R 0.1507, clarky), span 2.0, FRONT2,
# after the same day's mass corrections -- the unweighed carbon spar, a pod sized for the
# battery it carries, and a tail sized against the fuselage and calibrated to the VLM:
#
#     sigma      0.10       0.11       0.12       0.13
#     monoplane  7.149      7.028      7.092      7.158     (L/D 11.49 -> 11.11)
#     tandem     no hover   7.301      7.138      7.190     (L/D 10.83 -> 10.45)
#
# The tandem is 110-270 g heavier than the monoplane at every solidity that hovers, and
# 7-8% worse in L/D. BOTH are now over the 7 kg class-3 ceiling on this planform -- see
# STATUS.md for the searched optimum (AR 10.0 / R 0.150 / naca4412 / sigma 0.11,
# 7.173 kg) and for the payload lever that closes it (2.0 -> 1.90 kg).
# The configuration recommendation is NOT the tandem on today's numbers; a
# tandem-specific re-optimisation is the fair next test if you want to revisit it.
#
# Still true and still worth reading in the dossier: the even lift-split assumption, and
# that the tandem's fin, boom and control surfaces are newer than the rest of the model.
TANDEM = "tandem" in _ARGS
# `lc` selects LIFT_CRUISE -- THE CURRENT CONFIGURATION (user decision 2026-08-31):
# four fixed lift rotors that stop and park in cruise + one nose tractor prop.
LIFT_CRUISE = "lc" in _ARGS or "lift_cruise" in _ARGS
# `sigma=0.12` overrides blade solidity. The default 0.10 is dominated -- more blade area
# means later hover stall, which is 100% of what limits reliability, and it costs grams.
SIGMA = next((float(a.split("=", 1)[1]) for a in _ARGS if a.startswith("sigma=")), None)
# `payload=1.4` overrides the mission payload. THE CURRENT SPECIFICATION IS 1.4 kg
# (user decision 2026-08-31): unlimited -- steady-state-safe -- hover through a 35 C
# summer, with no hardware cooling, was chosen over the last 600 g of payload. At
# 2.0 kg no design in the box can hover indefinitely (best is 35 C over the motor
# limit; the whole legal set sits within 8% of burnout). The config default still
# says 2.0 because ~450 test fixtures pin to it; until that re-baseline happens,
# pass payload=1.4 (and shear=8000) to generate THE aircraft this project now means.
PAYLOAD = next((float(a.split("=", 1)[1]) for a in _ARGS if a.startswith("payload=")), None)
# `shear=8000` overrides motor electromagnetic shear stress [Pa]. Lower = bigger,
# cooler, more efficient motor. ~8 kPa is what makes hover thermally unlimited at the
# 1.4 kg payload. (This input silently did nothing before 2026-08-31 -- the prop cache
# key omitted it -- so any older sweep of it is meaningless.)
SHEAR = next((float(a.split("=", 1)[1]) for a in _ARGS if a.startswith("shear=")), None)
# `tip=110.9` overrides hover blade tip speed [m/s] (the third rotor lever).
TIP = next((float(a.split("=", 1)[1]) for a in _ARGS if a.startswith("tip=")), None)
OUT = Path(__file__).resolve().parent / "outputs"
OUT.mkdir(exist_ok=True)
DATE = datetime.date.today().isoformat()


def main():
    from tiltrotor.config import Bounds, TiltConfig
    kw = ({"tilt": TiltConfig.LIFT_CRUISE} if LIFT_CRUISE
          else {"tilt": TiltConfig.FRONT2} if FRONT2 else {})
    if SPAN_M is not None:
        kw["bounds"] = Bounds(span_m=(SPAN_M, SPAN_M))
    if TANDEM:
        kw["n_wings"] = 2
    if SIGMA is not None:
        kw["rotor_solidity"] = SIGMA
    if SHEAR is not None:
        kw["motor_shear_stress_Pa"] = SHEAR
    if TIP is not None:
        kw["rotor_tip_speed_ms"] = TIP
    inp = DesignInputs(**kw)
    if PAYLOAD is not None:
        from dataclasses import replace as _rep
        inp = _rep(inp, mission=_rep(inp.mission, payload_kg=PAYLOAD))
    print(f"[1/6] optimizing ({BUDGET}{', robust' if ROBUST else ''}"
          f"{', TANDEM' if TANDEM else ''}"
          f"{f', sigma {SIGMA:.3f}' if SIGMA else ''}"
          f"{f', payload {PAYLOAD:.2f}kg' if PAYLOAD else ''}"
          f"{f', shear {SHEAR:.0f}Pa' if SHEAR else ''}"
          f"{f', tip {TIP:.1f}m/s' if TIP else ''}"
          f"{f', span pinned {SPAN_M:.2f}m' if SPAN_M else ''}"
          f"{f', MTOW <= {inp.mtow_limit_kg}kg' if inp.mtow_limit_kg else ''}) ...",
          flush=True)
    try:
        best = optimize(inp, budget=BUDGET, robust=ROBUST) if ROBUST else optimize(inp, budget=BUDGET)
    except TypeError:               # older optimize() without the robust kwarg
        best = optimize(inp, budget=BUDGET)
    dv, r = best.design, best.result
    # Blade solidity and tip speed are INPUTS, not DesignVars, but the optimiser may now
    # have chosen them (see DesignInputs.rotor_*_candidates). If it did, the aircraft it
    # picked is not the one `inp` describes, and everything downstream must be built from
    # what WON. Rebuilding `inp` here is the single-source fix; reporting it below is so
    # a reader can tell which aircraft this is.
    if (best.rotor_solidity != inp.rotor_solidity
            or best.rotor_tip_speed_ms != inp.rotor_tip_speed_ms):
        from dataclasses import replace as _replace
        inp = _replace(inp, rotor_solidity=best.rotor_solidity,
                       rotor_tip_speed_ms=best.rotor_tip_speed_ms)
        print(f"      optimiser chose sigma={best.rotor_solidity:.3f} "
              f"v_tip={best.rotor_tip_speed_ms:.0f}m/s", flush=True)
    lay = compute_layout(dv, inp, r)
    print(f"      span={dv.span_m:.2f}m AR={dv.aspect_ratio:.1f} taper={dv.taper:.2f} "
          f"rotorR={dv.rotor_radius_m:.3f}m airfoil={dv.airfoil} MTOW={r.mtow_kg:.2f}kg", flush=True)

    print("[2/6] building solid + STEP + STL ...", flush=True)
    comp = solid.build_solid(dv, inp, r, lay)
    (OUT / "tiltrotor.step").write_bytes(solid.export_step_bytes(comp))
    stl = solid.export_stl_bytes(comp)
    (OUT / "tiltrotor.stl").write_bytes(stl)

    print("[3/6] drawings (full design PDF + part sheets) ...", flush=True)
    (OUT / "design_full.pdf").write_bytes(
        export.build_full_design_pdf(dv, inp, r, stl, DATE, "generate.py"))
    (OUT / "part_drawings.pdf").write_bytes(
        build_part_drawings_pdf(dv, inp, r, DATE, "generate.py"))

    print("[4/6] BOM ...", flush=True)
    rows = bom.compute_bom(dv, inp, r)
    total_g = bom.bom_total_g(rows)
    with open(OUT / "BOM.csv", "w", encoding="utf-8") as f:
        f.write("category,item,qty,unit_mass_g,row_mass_g,spec\n")
        for b in rows:
            f.write(f"{b.category},{b.item},{b.qty},{b.unit_mass_g:.0f},"
                    f"{b.qty*b.unit_mass_g:.0f},{b.spec}\n")
        f.write(f"TOTAL,,,,{total_g:.0f},\n")

    print("[5/6] ArduPilot params ...", flush=True)
    (OUT / "ardupilot.param").write_text(ardupilot.build_param_file(dv, inp, r), encoding="utf-8")

    print("[6/7] flight-worthiness + dynamics summary ...", flush=True)
    fc = flight.flight_checks(dv, inp, r, lay)
    tc, bp = fc["transition"], fc["battery_power"]
    modes = flightdynamics.flight_modes(dv, inp, r)
    with open(OUT / "SUMMARY.txt", "w", encoding="utf-8") as f:
        w = lambda s: f.write(s + "\n")
        w(f"TILTROTOR — generated {datetime.date.fromisoformat(DATE)} "
          f"(budget={BUDGET}{', RBDO-robust' if ROBUST else ''})")
        w("=" * 60)
        # Robust mode adds margin TARGETS, and at span 2.0 m they are not jointly
        # reachable under the 7 kg class limit -- measured 2026-08-29, the lowest total
        # robust penalty in the design box is 9.41 at MTOW 7.44 kg, over the ceiling and
        # with seven buffers still unmet. Returning that compromise is fine; returning it
        # as though the request had been met is not.
        if ROBUST:
            try:
                from tiltrotor.optimize import robust_shortfall
                _sf = robust_shortfall(dv, inp, r)
                if _sf["all_met"]:
                    w("ROBUST: every buffer met")
                else:
                    w("ROBUST: buffers NOT met -- this design is the least-bad "
                      "compromise, not a satisfied requirement:")
                    for _k, _v in sorted(_sf["unmet"].items()):
                        w(f"    {_k:24s} short by {_v:.4f}")
            except Exception as _e:
                w(f"ROBUST: shortfall check skipped ({type(_e).__name__})")
        w(f"span {dv.span_m*1000:.0f}mm | AR {dv.aspect_ratio:.1f} | taper {dv.taper:.2f} | "
          f"sweep {dv.sweep_deg:.1f} | twist {dv.twist_deg:.1f} | airfoil {dv.airfoil}")
        # MTOW against the ceiling, on the line that reports MTOW. Until 2026-08-29 the
        # summary printed a 7.23 kg aircraft under a 7 kg requirement without comment.
        _lim = inp.mtow_limit_kg
        _v = ""
        if _lim:
            _over = r.mtow_kg / _lim - 1.0
            _v = (f"  [OVER the {_lim:.0f}kg limit by {_over:+.1%}]" if _over > 0
                  else f"  [{-_over:.1%} under the {_lim:.0f}kg limit]")
        w(f"rotor R {dv.rotor_radius_m*1000:.0f}mm x{inp.n_rotors} | MTOW {r.mtow_kg:.2f}kg | "
          f"battery {r.battery_kg:.2f}kg{_v}")
        w(f"cruise L/D {r.cruise_LD:.1f} | hover {r.hover_power_W:.0f}W | cruise {r.cruise_power_W:.0f}W")
        # Blade solidity and tip speed set the hover-stall margin, which measured
        # 2026-08-29 is the WHOLE reliability ceiling (100% of infeasible uncertainty
        # samples are hover stall). They are inputs, so a reader cannot see them in the
        # planform line above -- and both defaults are dominated, so they are worth
        # printing whether or not the optimiser was allowed to choose them.
        # Mass growth factor: what a gram of added kit actually costs in MTOW. Every mass
        # trade needs it first, and leaving it out produced a wrong answer in this repo's
        # own tandem-fin analysis on 2026-08-29 (184 g priced, 319 g measured).
        try:
            from tiltrotor.mission import mass_growth_factor
            _g = mass_growth_factor(dv, inp)
            if _g["available"]:
                _pts = ", ".join(f"+{p['delta_kg']*1000:.0f}g:{p['growth_factor']:.2f}x"
                                 for p in _g["points"] if p.get("feasible"))
                w(f"mass growth factor (dMTOW per kg added): {_pts}  "
                  "[not a constant -- use the point nearest your trade]")
            from tiltrotor.mission import payload_growth_margin
            _pg = payload_growth_margin(dv, inp)
            if _pg.get("available"):
                _cap = " (search cap)" if _pg["at_search_cap"] else ""
                w(f"payload growth margin: {_pg['margin_kg']*1000:.0f} g{_cap} more "
                  "before the design stops closing")
        except Exception as _e:
            w(f"mass growth factor: skipped ({type(_e).__name__})")
        w(f"blade sigma {inp.rotor_solidity:.3f} | tip speed {inp.rotor_tip_speed_ms:.0f}m/s"
          + ("" if inp.rotor_solidity_candidates or inp.rotor_tip_speed_candidates
             else "  [fixed inputs; not searched]"))
        w(f"fuselage {lay.fus_len_mm:.0f}x{lay.fus_width_mm:.0f}x{lay.fus_height_mm:.0f}mm | "
          f"static margin {r.static_margin*100:.0f}%")
        w("-" * 60)
        # Configuration proportions: each component is sized by its own physics, so
        # nothing else checks whether the ASSEMBLY reads as one aircraft. Out-of-band
        # ratios must be fixed or written into proportions.ACCEPTED with a reason.
        try:
            from tiltrotor import proportions as _prop
            _checks = _prop.from_layout(lay, dv, body_len_mm=lay.total_length_mm)
            _bad = [c for c in _checks if not c.ok]
            _acc = [c for c in _checks if c.accepted]
            w(f"CONFIGURATION PROPORTIONS: {len(_checks)-len(_bad)-len(_acc)}/{len(_checks)} in band, "
              f"{len(_acc)} accepted w/ reason, {len(_bad)} unexplained")
            for _c in _checks:
                if not _c.in_band:
                    w(f"  {_c.verdict} {_c.key} {_c.value:.3f} (band {_c.lo:.2f}-{_c.hi:.2f})"
                      + (f" — {_prop.ACCEPTED[_c.key].split('.')[0]}." if _c.accepted else ""))
        except Exception as _e:                     # never let the gate break delivery
            w(f"CONFIGURATION PROPORTIONS: unavailable ({_e})")
        w("-" * 60)
        w("FLIGHT-WORTHINESS (all folded into the optimizer):")
        w(f"  feasible={r.feasible}  hover_ok={fc['hover_ok']}  controllable={fc['controllable']}")
        w(f"  battery: {bp['pack_voltage_V']:.0f}V {bp['capacity_Ah']:.1f}Ah, need >={bp['req_C_peak']:.0f}C  ok={bp['ok']}")
        # Say WHERE the available thrust came from. Until 2026-08-28 this margin was
        # T_max/T_req with T_max defined as TW_CONTROL_TARGET*W, and the corridor's worst
        # point is hover, so it printed exactly 2.0 for every aircraft ever designed. It
        # is now the thrust the actual blade makes at its rotor-speed limit — which still
        # lands near 2 (a fixed-pitch blade's thrust goes as Omega^2, so 140% rotor speed
        # gives ~1.96x hover) but for a reason, and it can now fail. Printing the same
        # bare "2.0" would leave a reader unable to tell the two apart.
        _src = (f"blade at {tc['blade_rotor_speed_fraction']*100:.0f}% rotor speed, "
                f"M_tip {tc['blade_helical_tip_mach']:.2f}"
                if tc.get("thrust_from_blade") else "ASSUMED T/W (blade model unavailable)")
        w(f"  transition: v_stall {tc['v_stall_ms']:.1f}m/s, thrust margin "
          f"{tc['min_thrust_margin']:.2f} [{_src}], corridor={tc['corridor_exists']}")
        sim = flight.simulate_transition(dv, inp, r)
        w(f"  transition sim (nonlinear): {sim['transition_time_s']:.1f}s to wing-borne, "
          f"tilt {sim['tilt_deg'][0]:.0f}->{sim['tilt_deg'][-1]:.0f}deg, peak {sim['peak_power_W']:.0f}W, "
          f"{sim['energy_Wh']:.2f}Wh, thrust-limited={sim['thrust_limited']}, completed={sim['completed']}")
        try:                                   # hot-day / density-altitude hover (PIRT §6)
            from tiltrotor.density_altitude import hot_day_performance
            hd = hot_day_performance(dv, inp, r)
            dsn, isa = hd["design_condition"], hd["isa_sl"]
            lc = hd["limiting_condition"]
            lim = ("none in 15-45C/0-1500m" if lc is None
                   else f"{lc['temp_C']:.0f}C/{lc['altitude_m']:.0f}m")
            w(f"  hot-day (35C/500m, DA {dsn['density_altitude_m']:.0f}m): hover margin "
              f"{dsn['hover_margin']:.2f} vs ISA-SL {isa['hover_margin']:.2f} "
              f"(+{(dsn['hover_power_ratio']-1)*100:.0f}% power, {dsn['req_C_peak']:.0f}C draw), "
              f"limiting {lim}, hot_day_ok={hd['hot_day_ok']}")
        except Exception as e:
            w(f"  hot-day / density-altitude: skipped ({type(e).__name__})")
        st = structures.compute_structures(dv, inp, r)
        fm = fem.fem_beam(dv, inp, r)
        w(f"  structure: SF {st.safety_factor:.2f} (FEM {fm.safety_factor:.2f}), "
          f"tip defl {st.tip_deflection_mm:.0f}mm (FEM {fm.tip_deflection_mm:.0f}mm), "
          f"FEM/analytical root-moment {fm.moment_ratio:.2f}")
        try:                                   # load-DERIVED plug-in wing joint sizing
            from tiltrotor.joint_sizing import wing_joint_sizing
            js = wing_joint_sizing(dv, inp, r)
            w(f"  wing joint (load-derived): M_root {js['M_root_Nm']:.0f}Nm/T_root {js['T_root_Nm']:.1f}Nm "
              f"-> spar socket {js['spar_engage_chosen_mm']:.0f}mm ({js['spar_governed_by']}, SF {js['spar_bearing_SF']:.1f}), "
              f"pin {js['pin_diameter_chosen_mm']:.0f}mm x {js['pin_engage_chosen_mm']:.0f}mm "
              f"({js['pin_engage_governed_by']}, shear SF {js['pin_shear_SF']:.0f}), bolt M3 SF {js['bolt_tension_SF']:.0f}")
        except Exception as e:
            w(f"  wing joint sizing: skipped ({type(e).__name__})")
        from tiltrotor import aeroelasticity as aero
        ae = aero.aeroelastic_summary(dv, inp, r)
        w(f"  aeroelastic: divergence {ae['divergence']['V_divergence_ms']:.0f}m/s, "
          f"flutter {ae['flutter']['V_flutter_ms']:.0f}m/s (need >{ae['V_required_ms']:.0f}), "
          f"bending {ae['frequencies']['f_bending_Hz']:.0f}Hz/torsion {ae['frequencies']['f_torsion_Hz']:.0f}Hz, "
          f"clear={ae['clear']}")
        from tiltrotor import failure_modes
        fmo = failure_modes.motor_out_analysis(dv, inp, r)
        w(f"  failure: 1-motor-out hover margin {fmo['hover_motor_out_margin']:.2f} "
          f"(recovery: {fmo['hover_recovery']}), OEI cruise {fmo['oei_cruise_margin']:.0f}x, "
          f"survivable={fmo['single_motor_survivable']}")
        try:                                   # one-rotor-out CONTROL ALLOCATION (honest hover verdict)
            from tiltrotor.control_allocation import motor_out_allocation
            ca = motor_out_allocation(dv, inp, r, lay)
            w(f"  1-motor-out allocation: all-motors rank(B)={ca['rank_all_motors']}/4 "
              f"-> 1-out hover controllable={ca['hover_controllable_one_out']} "
              f"(attitude holdable={ca['attitude_holdable_one_out']}, unavoidable yaw "
              f"{ca['unavoidable_yaw_moment_Nm']:.2f}Nm -> {ca['yaw_accel_rad_s2']:.1f}rad/s2 spin-up) "
              f"[quad loses yaw on 3 rotors; 'survivable' = wing-borne ESCAPE, not hover]")
        except Exception as e:
            w(f"  1-motor-out allocation: skipped ({type(e).__name__})")
        from tiltrotor.electrical import electrical_spec
        es = electrical_spec(dv, inp, r)
        w(f"  electrical: {es['cells_S']}S {es['pack_voltage_V']:.0f}V, peak {es['peak_current_A']:.0f}A "
          f"-> main {es['main_lead_AWG']}AWG/{es['main_connector']}, motor {es['motor_lead_AWG']}AWG, "
          f"ESC>={es['esc_rating_A']}A, fuse {es['fuse_A']}A")
        from tiltrotor.mission_capability import mission_capability
        mc = mission_capability(dv, inp, r)
        w(f"  mission: loiter {mc['endurance_with_payload_min']:.0f}min w/ {mc['payload_power_W']:.0f}W ISR "
          f"payload (-{mc['endurance_penalty_pct']:.0f}% vs flight-only "
          f"{mc['endurance_flight_only_min']:.0f}min), still-air range {mc['still_air_range_km']:.0f}km")
        from tiltrotor.weight_statement import weight_statement
        ws = weight_statement(dv, inp, r)
        w(f"  weight: empty {ws['empty_weight_fraction']*100:.0f}% / battery {ws['battery_fraction']*100:.0f}% / "
          f"payload {ws['payload_fraction']*100:.0f}% (BOM vs MTOW {ws['bom_vs_mtow_error_pct']:+.0f}%)")
        try:                                   # CG / loading envelope (all loading states)
            from tiltrotor.cg_envelope import cg_envelope
            ce = cg_envelope(dv, inp, r)
            lo_sm, hi_sm = ce["sm_range"]
            w(f"  CG envelope: travel {ce['cg_travel_mm']:.0f}mm over loading states, "
              f"SM {lo_sm:.2f}..{hi_sm:.2f} (band {ce['sm_band'][0]:.2f}-{ce['sm_band'][1]:.2f}), "
              f"ok={ce['envelope_ok']} [binding: {ce['binding_case']}]")
        except Exception as e:
            w(f"  CG envelope: skipped ({type(e).__name__})")
        # --- how far this design sits from the edges of the flyable rotor window ----
        pi_ = getattr(r, "prop_info", None) or {}
        if pi_.get("hover_thrust_margin") is not None:
            w(f"  proprotor window: hover-stall margin {pi_['hover_thrust_margin']*100:.0f}% "
              f"(static thrust above hover need), cruise rpm headroom "
              f"{pi_.get('cruise_rpm_headroom', 0)*100:.0f}%, blade tip "
              f"{pi_.get('tip_pitch_deg', 0):.1f}deg / FM {pi_.get('hover_FM', 0):.2f}, "
              f"cruise eta {r.cruise_prop_eta:.2f} at {pi_.get('rpm_fraction', 0)*100:.0f}% rpm "
              f"[fixed-pitch: too small stalls in hover, too large windmills in cruise]")
        # --- WHERE THIS MODEL IS STANDING ------------------------------------------
        # Every line below is a place the tool can be outside its own evidence, or two
        # of its models can be describing different parts. None of it reached the
        # report before 2026-08-28: it lived in STATUS.md, where the person reading
        # SUMMARY.txt would never see it.
        try:
            from tiltrotor.flight_envelope import corner_speed_closure
            from tiltrotor import blade_structure as _bs, flightdynamics as _fd
            from tiltrotor import prop_forward as _pf
            w("  --- model standing (where this is inside its evidence, and where not) ---")

            cl = corner_speed_closure(dv, inp, r)
            w(f"  V-n envelope: manoeuvre corner V_A {cl['V_A']:.1f} vs dive V_D "
              f"{cl['V_D']:.1f} m/s -> {'CLOSES' if cl['closes'] else 'DOES NOT CLOSE'}"
              f" ({cl['V_D']/cl['V_A']-1:+.1%} margin); closure needs cruise >= "
              f"{cl['cruise_speed_required_ms']:.1f} m/s at this wing loading "
              f"[at fixed span, raising aspect ratio shrinks the wing and pushes V_A up]")
            if cl["V_D"] / cl["V_A"] - 1.0 < 0.05:
                w(f"    the cheap way out is the MANOEUVRE LIMIT, not the speed: "
                  f"n <= {cl['manoeuvre_limit_for_5pct_slack']:.2f} gives 5% slack "
                  f"(now {cl['manoeuvre_limit_used']:.2f}). The wing is sized by the "
                  "design gust, so lowering it costs almost no structure. Measured "
                  "2026-08-28 at unchanged safety factor: on THIS airframe, 3.5 -> 3.0 "
                  "moves system reliability 0.021 -> 0.073; RE-OPTIMISED at 3.0 it is "
                  "0.010 -> 0.365 and MTOW FALLS 6.80 -> 6.62 kg, because the optimiser "
                  "spends the freed margin on aspect ratio (10.4 -> 11.0) and the "
                  "governing constraint moves off the envelope. Buying the same "
                  "reliability with aspect ratio alone cost 1.1 kg")

            ar = _pf.blade_ar_standing(inp)
            lo, hi = ar["validated_band"]
            w(f"  blade aspect ratio {ar['blade_aspect_ratio']:.2f} vs the {lo:.2f}-{hi:.2f} "
              f"band this model was validated on -> {ar['standing'].upper()}"
              + (f". {ar['note']}" if ar["note"] else ""))

            mc = _bs.blade_material_consistent(inp)
            w(f"  blade material: {mc['blade_material']} (allowable {mc['allowable_MPa']:.0f} "
              f"MPa), surface {mc['surface_finish']} -> "
              f"{'consistent' if mc['ok'] else 'INCONSISTENT'}"
              + (f". {mc['reason']}" if not mc["ok"] else ""))

            fb = _pf.fixed_pitch_fallback(dv, inp, r)
            if fb["applicable"]:
                w(f"  variable pitch fallback: a jammed collective leaves a fixed-pitch "
                  f"rotor -> {'still flies' if fb['ok'] else 'DOES NOT FLY'}"
                  + (f". {fb['reason']}" if not fb["ok"] else
                     f" at {fb['fixed_pitch_mtow_kg']:.2f} kg"))

            I = _fd.inertia_tensor(dv, inp, r, lay)
            bound = [k for k, v in I["floor_binding"].items() if v]
            if bound:
                w("  inertia: " + ", ".join(
                    f"{k} {I[k]:.4f} is its FLOOR (model gives {I[k+'_computed']:.4f})"
                    for k in bound)
                  + " -- roll/dutch-roll/spiral read these, so those modes are "
                    "floor-driven, not mass-driven")
        except Exception as e:
            w(f"  model standing: skipped ({type(e).__name__}: {e})")

        try:                                   # tonal-noise reduction by blade phasing
            from tiltrotor.rotor_phasing import phasing_report
            ph = phasing_report(dv, inp, r)
            w(f"  rotor phasing (software, 0 mass): command {ph['phases_deg']} deg -> "
              f"first BPF {ph['first_harmonic_below_dB']:.0f}dB UNDER the aircraft "
              f"(limited by {ph['assumed_amplitude_mismatch']:.0%} amplitude / "
              f"{ph['assumed_phase_error_deg']:.0f}deg phase matching, not by arithmetic); "
              f"harmonics {ph['unnullable_harmonics']} cannot null; loudest direction "
              f"barely helped - energy is steered, not destroyed")
        except Exception as e:
            w(f"  rotor phasing: skipped ({type(e).__name__})")
        try:                                   # weather limit from continuous turbulence
            from tiltrotor.turbulence import continuous_turbulence_loads
            ct = continuous_turbulence_loads(dv, inp, r, severity="moderate")
            lim = (3.5 - 1.0) / 3.0            # allowable sigma_n at 3 sigma
            qs = lim / (ct["sigma_n"] / ct["sigma_w_ms"])
            dy = lim / (ct["sigma_n_dynamic"] / ct["sigma_w_ms"])
            w(f"  continuous turbulence (Dryden, 3-sigma vs 3.5g): flyable up to "
              f"sigma_w {qs:.1f}m/s quasi-steady / {dy:.1f}m/s plunge-alleviated "
              f"[MIL-HDBK-1797: light 1.5, moderate 3.0, severe 6.0 - so light yes, "
              f"moderate only if the alleviation is real, severe no]")
            # The band between the two branches is a CONTROL-LAW choice, so report it
            # as a requirement the autopilot must meet rather than as uncertainty.
            from tiltrotor.turbulence import altitude_hold_limit
            ah = altitude_hold_limit(dv, inp, r)
            for L in ah["limits"]:
                w(f"    - {L['severity']} ({L['sigma_w_ms']:.1f}m/s): {L['verdict']}")
        except Exception as e:
            w(f"  continuous turbulence: skipped ({type(e).__name__})")
        try:                                   # what a better blade TIP could still buy
            from tiltrotor.prop_forward import design_blade_for_hover, tip_loss_headroom
            from tiltrotor.propulsion import hover_download_factor as _dl
            _R = dv.rotor_radius_m
            _T = _dl(dv, inp) * r.mtow_kg * 9.81 / inp.n_rotors
            _c, _p, _i = design_blade_for_hover(inp, _R, _T, inp.blade_washout_deg,
                                                inp.blade_chord_shape)
            th = tip_loss_headroom(inp, _R, _T, _c, _p)
            w(f"  blade tip headroom: FM {th['FM_as_modelled']:.3f} -> "
              f"{th['FM_perfect_tip']:.3f} with a lossless tip ({th['available_FM_gain']*100:+.1f}%, "
              f"{th['power_saving_all_rotors_W']:.0f}W of hover power). Published swept/anhedral "
              f"tips capture ~{th['fraction_of_ceiling_a_swept_tip_captures']*100:.0f}% of that; "
              f"no tip shape is modelled here, this is the ceiling")
        except Exception as e:
            w(f"  blade tip headroom: skipped ({type(e).__name__})")
        bem = bemt.ideal_vs_linear_blade(dv, inp, r)
        w(f"  rotor BEMT: FM ideal-Betz {bem['ideal_FM']:.2f} vs linear {bem['linear_FM']:.2f} "
          f"(+{bem['FM_gain_pct']:.0f}% FM, -{bem['power_saved_W']:.0f}W with the optimal blade)")
        try:                                   # Pitt-Peters dynamic inflow (thrust-response lag)
            from tiltrotor.dynamic_inflow import dynamic_inflow_hover
            di = dynamic_inflow_hover(dv, inp, r)
            w(f"  dynamic inflow (Pitt-Peters): tau_lambda {di['tau_lambda']*1000:.0f}ms vs "
              f"spool {di['tau_spool']*1000:.0f}ms -> effective {di['tau_effective']*1000:.0f}ms "
              f"(inflow matters={di['inflow_matters']})")
        except Exception as e:
            w(f"  dynamic inflow: skipped ({type(e).__name__})")
        try:                                   # hover download w/ fountain (literature-grounded)
            from tiltrotor.download_model import hover_download
            hd = hover_download(dv, inp, r)
            w(f"  hover download (Felker/Potsdam): {hd['download_fraction']*100:.1f}%T "
              f"(direct {hd['download_direct']*100:.1f}% + fountain {hd['download_fountain']*100:.1f}%), "
              f"extra thrust {hd.get('extra_thrust_N', 0):.1f}N")
        except Exception as e:
            w(f"  hover download: skipped ({type(e).__name__})")
        gs = gust.gust_summary(dv, inp, r)
        w(f"  gust: 9m/s vertical gust -> n={gs['pratt_n']:.1f}g (1-cosine sim {gs['sim_n']:.1f}g), "
          f"structure survives up to {gs['max_survivable_gust_ms']:.0f}m/s")
        try:                                   # continuous turbulence (Dryden PSD) + fatigue life
            from tiltrotor.turbulence import continuous_turbulence_loads
            tb = continuous_turbulence_loads(dv, inp, r, severity="moderate")
            w(f"  turbulence (Dryden, moderate): sigma_n {tb['sigma_n']:.2f}g "
              f"(alleviated {tb['sigma_n_dynamic']:.2f}g), 3-sigma n {tb['n_design']:.1f} "
              f"within limit={tb['within_limit']}")
        except Exception as e:
            w(f"  turbulence: skipped ({type(e).__name__})")
        try:
            from tiltrotor.fatigue import fatigue_life
            fl = fatigue_life(dv, inp, r)
            w(f"  fatigue (rainflow+Miner, PLA S-N): life {fl['life_hours']:.0f}h at moderate "
              f"turbulence (damage/h {fl['damage_per_hour']:.1e}) — gust-fatigue-critical screen")
        except Exception as e:
            w(f"  fatigue: skipped ({type(e).__name__})")
        if BUDGET != "fast":                       # adjoint section opt (~30s); skip in fast
            try:
                from tiltrotor import optimize_airfoil as oaf
                ao = oaf.optimize_airfoil(dv, inp, r, model_size="medium")
                w(f"  airfoil shape-opt (adjoint): section CD {ao['cd_baseline']:.4f}->"
                  f"{ao['cd_optimized']:.4f} (-{ao['drag_reduction_pct']:.0f}%), "
                  f"L/D {ao['ld_baseline']:.0f}->{ao['ld_optimized']:.0f} "
                  f"[cross-check; 3D uses catalogue {dv.airfoil}]")
            except Exception as e:
                w(f"  airfoil shape-opt: skipped ({type(e).__name__})")
            try:                                   # 2nd independent 3D method (V&V)
                from tiltrotor import machupx_analysis as mxa
                mm = mxa.machupx_cruise(dv, inp, r)
                w(f"  wing aero cross-check: nonlinear-LL (MachUpX) L/D {mm['wing_LD_machupx']:.0f} "
                  f"vs VLM+buildup {mm['wing_LD_asb']:.0f} [wing-only; aircraft L/D {r.cruise_LD:.0f} "
                  f"after fuselage/tail/margin]")
            except Exception as e:
                w(f"  wing aero cross-check: skipped ({type(e).__name__})")
        if modes.get("available"):
            sp, dr = modes["short_period"], modes["dutch_roll"]
            w("6-DOF DYNAMIC MODES (AVL derivatives):")
            w(f"  short-period w={sp['omega_rad_s']:.1f} z={sp['zeta']:.2f} | "
              f"dutch-roll w={dr['omega_rad_s']:.1f} z={dr['zeta']:.2f} | flyable={modes['flyable']}")
        else:
            w("6-DOF modes: skipped (no XFOIL/AVL binaries)")

        # NASA-STD-7009B credibility statement — attached to EVERY output per the
        # standard's reporting requirements (docs/VV_CREDIBILITY.md scorecard).
        w("-" * 60)
        w("CREDIBILITY (NASA-STD-7009B, docs/VV_CREDIBILITY.md): CAS ~2.9/4.")
        w("  Verified (MMS order 2.00 + analytic suite + GCI); validated Level 2 vs")
        w("  representative systems (38-pt hover-FM campaign, table-exact JVX -0.9%);")
        w("  parametric+model-form uncertainty quantified (MFMC 76x, flutter band 59%).")
        w("  NOT validated on THIS never-flown vehicle: predictions carry quantified but")
        w("  irreducible extrapolation uncertainty until physical test (7009B Table 9).")

        if BUDGET == "thorough":                   # high-fidelity verification layer
            w("-" * 60)
            w("HIGH-FIDELITY VERIFICATION (roadmap -> software ceiling):")
            try:                                   # V&V/UQ: SALib Sobol + distributions
                from tiltrotor.uq import uncertainty_analysis
                # n_base=64 (~10s): second-order S2 is noisy at small N, so use enough
                # samples to trust the interaction verdict (NASA-STD-7009B Robustness
                # Table 18 Level 4: sensitivities "including combinations").
                uq = uncertainty_analysis(dv, inp, n_base=64, second_order=True)
                m = uq["MTOW_kg"]
                dom = max(uq["MTOW_sobol_total"].items(), key=lambda kv: kv[1])
                ia = uq["MTOW_interactions"]
                ranked = ia["ranked_pairs"]
                if ranked:
                    top = ranked[0]
                    inter = (f"top interaction: {top['pair'][0]} x {top['pair'][1]} "
                             f"S2={top['S2']:.2f}+/-{top['S2_conf']:.2f}")
                else:
                    gap = ia["additivity"]["total_interaction"]
                    inter = f"no resolved interactions (additive model, ST-S1={gap:+.2f})"
                w(f"  UQ (SALib): MTOW {m['mean']:.2f}+/-{m['std']:.2f}kg "
                  f"(P5-P95 {m['p5']:.2f}-{m['p95']:.2f}), dominated by {dom[0]} "
                  f"(Sobol {dom[1]:.0%}); {inter}")
            except Exception as e:
                w(f"  UQ: skipped ({type(e).__name__})")
            try:                                   # multi-fidelity UQ (MFMC): NeuralFoil<->XFOIL
                from tiltrotor.mfmc_uq import airfoil_cd_mfmc
                mf = airfoil_cd_mfmc(budget_hifi_equiv=20.0)
                if mf is not None:
                    w(f"  MFMC UQ (cruise cd): {mf['mean']:.5f}+/-{mf['ci95_halfwidth']:.5f} "
                      f"(rho {mf['correlations'][1]:.3f}, {mf['m'][0]} XFOIL + {mf['m'][1]} NeuralFoil), "
                      f"variance-reduced {mf['var_reduction_factor_realized']:.0f}x vs equal-cost "
                      f"hi-fi MC (Peherstorfer-Willcox 2016)")
                else:
                    w("  MFMC UQ: skipped (no xfoil.exe for the hi-fi level)")
            except Exception as e:
                w(f"  MFMC UQ: skipped ({type(e).__name__})")
            try:                                   # model-form (epistemic) uncertainty bands
                from tiltrotor.model_form import model_form_uncertainty
                mfu = model_form_uncertainty(dv, inp, r)
                bands = ", ".join(f"{d} ±{b*100:.0f}%" for d, b in sorted(mfu["bands"].items()))
                w(f"  model-form UQ (method-vs-method + XV-15 anchors): {bands} "
                  f"[{mfu['n_evidence']} evidence rows; agreement=lower bound, not truth]")
            except Exception as e:
                w(f"  model-form UQ: skipped ({type(e).__name__})")
            try:                                   # p-box: honest epistemic failure interval
                from tiltrotor.pbox import wing_sf_pbox
                pb = wing_sf_pbox(dv, inp, r)
                lo, hi = pb["p_fail_interval"]
                w(f"  p-box (epistemic): P[wing SF<1] in [{lo:.1e}, {hi:.1e}] "
                  f"(point-value {pb['p_fail_point']:.1e} — interval width IS the ignorance)")
            except Exception as e:
                w(f"  p-box: skipped ({type(e).__name__})")
            try:                                   # reliability-based margins (Monte Carlo)
                from tiltrotor.reliability import reliability_analysis
                rl = reliability_analysis(dv, inp, n=256)
                # With the standard error, because this is a Monte-Carlo proportion and
                # at these sample counts it is not precise: measured 2026-08-29, the same
                # design on four seeds gave 2.1 / 5.2 / 4.2 / 2.1% at n=96. Quoting it
                # bare is how "reliability is 2%" became a fact in this repo.
                _se = rl.get("system_reliability_stderr")
                _pm = f" +/- {_se*100:.1f}" if _se is not None else ""
                w(f"  reliability (Monte Carlo, n={rl['n_samples']}): system "
                  f"{rl['system_reliability']*100:.1f}{_pm}% (beta {rl['system_beta']:.2f}), "
                  f"governing {rl['governing_constraint']} (P {rl['governing_P']:.0%}) "
                  "[probabilistic margins vs input uncertainty; compare DESIGNS at the "
                  "same seed, where the draws are identical and the comparison is paired]")
            except Exception as e:
                w(f"  reliability: skipped ({type(e).__name__})")
            try:                                   # mission energy profile (independent of payload-range)
                from tiltrotor.performance import mission_profile
                mp = mission_profile(dv, inp, r)
                w(f"  mission profile: {mp['total_energy_Wh']:.0f}Wh / {mp['usable_energy_Wh']:.0f}Wh usable "
                  f"(SOC end {mp['soc_end']*100:.0f}%, fits={mp['fits_battery']})")
            except Exception as e:
                w(f"  mission profile: skipped ({type(e).__name__})")
            try:                                   # payload-range (independent of the profile above)
                from tiltrotor.performance import payload_range
                pr = payload_range(dv, inp, r)
                max_range = max(pr["range_km"]) if pr.get("range_km") else 0.0
                w(f"  payload-range: corner {pr['corner_payload_kg']:.1f}kg, ferry range {max_range:.0f}km "
                  f"(usable {pr['usable_energy_full_batt_Wh']:.0f}Wh full batt)")
            except Exception as e:
                w(f"  payload-range: skipped ({type(e).__name__})")
            try:                                   # mission-coupled battery electro-thermal
                from tiltrotor.battery_mission import battery_mission
                bm = battery_mission(dv, inp, r, isr_payload_W=40.0)
                w(f"  battery over mission: peak {bm['peak_T_batt_C']:.0f}C, min {bm['min_v_cell_V']:.2f}V/cell, "
                  f"max {bm['max_c_rate']:.0f}C-rate, ok={bm['battery_mission_ok']} "
                  f"[binding: {bm['binding_segment']} — low-SOC sag raises late-hover current]")
            except Exception as e:
                w(f"  battery over mission: skipped ({type(e).__name__})")
            try:                                   # power-loss survivability (HV diagram + glide)
                from tiltrotor.survivability import power_loss_survivability
                sv = power_loss_survivability(dv, inp, r)
                w(f"  survivability (total power loss): glide {sv['glide_ratio']:.0f}:1 -> "
                  f"{sv['glide_range_from_300m_m']/1000:.1f}km from 300m, airplane belly-land "
                  f"viable={sv['airplane_glide_landing_viable']}; HV avoid {sv['hv_knee_height_m']:.0f}-"
                  f"{sv['recovery_height_m']:.0f}m (fixed-pitch, no autorotation, AI {sv['autorotation_index']:.2f})")
            except Exception as e:
                w(f"  survivability: skipped ({type(e).__name__})")
            try:                                   # nonlinear 6-DOF (JSBSim)
                from tiltrotor.jsbsim_fdm import simulate_flight, simulate_gust_response
                s = simulate_flight(dv, inp, r)
                w(f"  6-DOF nonlinear (JSBSim): short-period w={s['short_period_omega_rad_s']:.1f}rad/s "
                  f"z={s['short_period_zeta']:.2f}, disturbance settles={s['settled']} "
                  f"[cross-checks the linear modes above]")
                g_off = simulate_gust_response(dv, inp, r, severity=3, with_fcs=False)
                g_on = simulate_gust_response(dv, inp, r, severity=3, with_fcs=True)
                red = 100 * (1 - g_on["rms_pitch_deg"] / g_off["rms_pitch_deg"]) if g_off["rms_pitch_deg"] else 0
                w(f"  Dryden gust + pitch-hold FCS: pitch RMS {g_off['rms_pitch_deg']:.1f}deg "
                  f"-> {g_on['rms_pitch_deg']:.1f}deg with autopilot (-{red:.0f}%), "
                  f"load-factor RMS {g_off['rms_load_factor_g']:.2f}g -> {g_on['rms_load_factor_g']:.2f}g")
            except Exception as e:
                w(f"  6-DOF nonlinear: skipped ({type(e).__name__})")
            try:                                   # coupled aero-structural MDO (OpenAeroStruct)
                from tiltrotor.oas_mdo import aerostructural_optimize
                o = aerostructural_optimize(dv, inp, r)
                w(f"  coupled MDO (OpenAeroStruct): VLM<->beam optimum L/D {o['LD_opt']:.1f}, "
                  f"wing {o['struct_mass_opt_kg']:.2f}kg, stress-safe (KS {o['failure_ks']:.2f}) "
                  f"[wing-only; aircraft L/D {r.cruise_LD:.0f}]")
            except Exception as e:
                w(f"  coupled MDO: skipped ({type(e).__name__})")
            try:                                   # 3-D solid FEM (CalculiX, needs Docker)
                from tiltrotor.fem3d import wing_fem3d, wing_buckling
                f3 = wing_fem3d(dv, inp, r)
                w(f"  3-D FEM (CalculiX, {f3['n_nodes']} nodes): maneuver {f3['load_factor']:.1f}g "
                  f"tip {f3['tip_deflection_mm']:.0f}mm / vM {f3['max_vm_MPa']:.1f}MPa "
                  f"[1-D beam {f3['beam_tip_mm']:.0f}mm; solid-PLA model]")
                bk = wing_buckling(dv, inp, r)
                w(f"  3-D buckling (CalculiX eig): critical factor {bk['critical_factor']:.0f}x "
                  f"the {bk['load_factor']:.1f}g load, safe={bk['buckling_safe']} "
                  f"[solid section -> thin-wall buckling non-driving]")
            except Exception as e:
                w(f"  3-D FEM: skipped ({type(e).__name__})")
            try:                                   # thin-walled composite SHELL FEM (realistic)
                from tiltrotor.fem_shell import wing_fem_shell
                sh = wing_fem_shell(dv, inp, r)
                if sh.get("available"):
                    w(f"  3-D shell FEM (composite, {sh['n_nodes']} nodes): thin-wall tip "
                      f"{sh['tip_deflection_mm']:.0f}mm / vM {sh['max_vm_MPa']:.1f}MPa "
                      f"[{sh['shell_over_solid_tip_ratio']:.1f}x the solid model -> the realistic flexible wing]")
                else:
                    w(f"  3-D shell FEM: skipped ({sh.get('reason','')[:40]})")
            except Exception as e:
                w(f"  3-D shell FEM: skipped ({type(e).__name__})")
            try:                                   # composite ply-level (CLT + Tsai-Wu)
                from tiltrotor.composite import compute_composite
                cp = compute_composite(dv, inp, r)
                w(f"  composite spar (CLT + Tsai-Wu): critical {cp['critical_ply_angle_deg']:.0f}deg ply "
                  f"Tsai-Wu {cp['critical_tsai_wu']:.2f} (fail>=1), MoS {cp['margin_of_safety']:.2f}, "
                  f"ply_safe={cp['ply_safe']} [Ex {cp['Ex_eff_GPa']:.0f}GPa]")
            except Exception as e:
                w(f"  composite ply-level: skipped ({type(e).__name__})")
            try:                                   # handling qualities (MIL-STD-1797A)
                from tiltrotor.handling_qualities import handling_qualities
                hq = handling_qualities(dv, inp, r)
                if hq.get("available"):
                    w(f"  handling qualities CRUISE (MIL-STD-1797A, fixed-wing): CAP {hq['CAP']:.1f}, "
                      f"short-period Level {hq['short_period']['level']}, overall Level {hq['level']}, "
                      f"flyable={hq['flyable']}")
                else:
                    w("  handling qualities: skipped (no AVL/XFOIL for modes)")
            except Exception as e:
                w(f"  handling qualities: skipped ({type(e).__name__})")
            try:                                   # HOVER handling qualities (ADS-33E, rotorcraft)
                from tiltrotor.ads33_hover import ads33_hover_handling
                ah = ads33_hover_handling(dv, inp, r, category="general")
                ax = ah["axes"]
                w(f"  handling qualities HOVER (ADS-33E, rotorcraft): worst Level {ah['worst_level']} "
                  f"(pitch/roll/yaw omega_BW {ax['pitch']['omega_BW_rad_s']:.1f} rad/s, "
                  f"tau_p {ax['pitch']['tau_p_s']:.02f}s; yaw authority {ax['yaw']['alpha_max_rad_s2']:.0f} rad/s2) "
                  f"[hover uses ADS-33, NOT the fixed-wing standard]")
            except Exception as e:
                w(f"  ADS-33 hover HQ: skipped ({type(e).__name__})")
            try:                                   # thermal (motor/ESC/battery)
                from tiltrotor.thermal import thermal_analysis
                th = thermal_analysis(dv, inp, r)
                w(f"  thermal (0-D): limiting = {th['limiting_component']} at "
                  f"{th['limiting_T_steady_C']:.0f}C, hover thermal limit "
                  f"{th['hover_thermal_limit_min']:.1f}min, thermal_ok={th['thermal_ok']}")
            except Exception as e:
                w(f"  thermal: skipped ({type(e).__name__})")
            try:                                   # acoustic signature (detectability)
                from tiltrotor.acoustics import acoustic_signature
                ac = acoustic_signature(dv, inp, r)
                w(f"  acoustics: tip Mach {ac['tip_Mach']:.2f}, {ac['spl_dBA_10m']:.0f}dBA @ 10m, "
                  f"detection range {ac['detection_range_m']:.0f}m")
            except Exception as e:
                w(f"  acoustics: skipped ({type(e).__name__})")
            try:                                   # modal p-k flutter (Theodorsen unsteady)
                from tiltrotor.flutter_modal import flutter_pk
                fl = flutter_pk(dv, inp, r, modal={"available": False})   # fast analytical-freq path
                w(f"  p-k flutter (Theodorsen): V_f {fl['V_flutter_ms']:.0f}m/s ({fl['flutter_mode']}), "
                  f"margin {fl['flutter_margin']:.1f} vs required {fl['V_required_ms']:.0f}m/s, "
                  f"clear={fl['clear']} [unsteady C(k); vs typical-section {fl['typical_section']['V_flutter_ms']:.0f}m/s]")
            except Exception as e:
                w(f"  p-k flutter: skipped ({type(e).__name__})")
            try:                                   # aeroelastic tailoring (composite bend-twist)
                from tiltrotor.aeroelastic_tailoring import tailoring_sweep
                ta = tailoring_sweep(dv, inp, r)
                w(f"  aeroelastic tailoring: best {ta['best_rotation_deg']:+.0f}deg ply -> "
                  f"divergence +{ta['divergence_gain_pct']:.0f}% "
                  f"({ta['baseline_V_divergence_ms']:.0f}->{ta['best']['V_divergence_ms']:.0f}m/s) "
                  f"[washout bend-twist coupling]")
            except Exception as e:
                w(f"  aeroelastic tailoring: skipped ({type(e).__name__})")
            try:                                   # proprotor whirl flutter — definitive assessment
                from tiltrotor.whirl_assessment import whirl_assessment
                wa = whirl_assessment(dv, inp, r)   # composes rigid + flap(real blade nu) + delta-3
                w(f"  whirl flutter (definitive, blade-nu grounded): rigid {wa['V_whirl_rigid_ms']:.0f} "
                  f"(false pass, ignores flap) -> flap+real-nu({wa['blade_flap_nu_computed']:.2f}) "
                  f"{wa['V_whirl_flap_real_nu_ms']:.0f}m/s (bare clears={wa['clears_bare_design']}) -> "
                  f"+delta3 {wa['delta3_realistic_deg']:.0f}deg {wa['V_whirl_flap_real_nu_delta3_realistic_ms']:.0f}m/s "
                  f"(clears={wa['clears_with_realistic_delta3']}) [req {wa['V_required_ms']:.0f}m/s]")
                w(f"    -> {wa['verdict'][:150]}")
            except Exception as e:
                w(f"  whirl flutter: skipped ({type(e).__name__})")
            try:                                   # rotor blade structural dynamics
                from tiltrotor.blade_structure import blade_dynamics
                bd = blade_dynamics(dv, inp, r)
                w(f"  blade dynamics: flap {bd['flap_freq_per_rev']:.2f}/rev (lag {bd['lag_freq_per_rev']:.1f}, "
                  f"torsion {bd['torsion_freq_per_rev']:.1f}), CF tension {bd['root_tension_N']:.0f}N, "
                  f"stress MoS {bd['margin_of_safety']:.1f}, safe={bd['blade_safe']} "
                  f"[computed flap nu {bd['gimbal_freq_ratio_computed']:.2f} vs whirl-model assumed "
                  f"{bd['gimbal_freq_ratio_assumed']:.2f} -> real blade stiffer, eases whirl flutter]")
            except Exception as e:
                w(f"  blade dynamics: skipped ({type(e).__name__})")
            try:                                   # ground / air resonance (Coleman-Feingold)
                from tiltrotor.ground_resonance import ground_resonance
                gr = ground_resonance(dv, inp, r)
                w(f"  ground/air resonance: {gr['inplane_class']}-inplane (lag {gr['lag_freq_per_rev']:.1f}/rev), "
                  f"regressing-lag {gr['regressing_lag_freq_Hz']:.0f}Hz vs support {gr['support_freq_Hz']:.0f}Hz "
                  f"({gr['separation_ratio_operating']:.0f}x apart), safe={gr['ground_resonance_safe']} "
                  f"[stiff-inplane -> inherently immune]")
            except Exception as e:
                w(f"  ground resonance: skipped ({type(e).__name__})")
            try:                                   # tiltrotor conversion corridor
                from tiltrotor.conversion_corridor import conversion_corridor
                cc = conversion_corridor(dv, inp, r)
                nz = cc["narrowest"]
                w(f"  conversion corridor: exists={cc['corridor_exists']}, narrowest at tilt "
                  f"{nz['tilt_deg']:.0f}deg width {nz['width_ms']:.0f}m/s "
                  f"({nz['V_low_ms']:.0f}-{nz['V_high_ms']:.0f}, binding {nz['binding_limit']}) "
                  f"[whirl onset {cc['V_whirl_flutter_ms']:.0f} close 2nd -> whirl-marginal; "
                  f"CLmax wake-knockdown {cc['clmax_knockdown_90deg']:.3f} from {cc['wing_immersed_fraction']:.2f} wing immersed]")
            except Exception as e:
                w(f"  conversion corridor: skipped ({type(e).__name__})")
            try:                                   # flight envelope (V-n synthesis)
                from tiltrotor.flight_envelope import flight_envelope
                fe = flight_envelope(dv, inp, r)
                sp, co = fe["speeds"], fe["corners"]
                w(f"  flight envelope (V-n): V_stall {sp['V_stall']:.0f} / V_A {sp['V_A']:.0f} / "
                  f"V_D {sp['V_D']:.0f} m/s, n {co['neg_corner'][1]:.1f}..{co['pos_corner'][1]:.1f}, "
                  f"binding {fe['binding_limit']['name']}, ok={fe['envelope_ok']}")
            except Exception as e:
                w(f"  flight envelope: skipped ({type(e).__name__})")
            try:                                   # pitch SAS control design
                from tiltrotor.control_design import design_pitch_sas
                sas = design_pitch_sas(dv, inp, r)
                if sas.get("available", True):
                    b, au = sas["bare"], sas["augmented"]
                    w(f"  pitch SAS design: short-period Level {b['level']}->{au['level']} "
                      f"(zeta {b['zeta']:.2f}->{au['zeta']:.2f}, CAP {b['CAP']:.1f}->{au['CAP']:.1f}), "
                      f"improved={sas['improved']}")
                else:
                    w("  pitch SAS design: skipped (no AVL/XFOIL for modes)")
                from tiltrotor.control_schedule import gain_schedule
                gs = gain_schedule(dv, inp, r)
                if gs.get("available"):
                    fcmp = gs["fixed_gain_comparison"]
                    w(f"  gain-scheduled SAS (envelope): {len(gs['speeds_ms'])} pts stall->dive, "
                      f"all Level 1={gs['all_level1']} (bare L{gs['worst_bare_level']}), smooth={gs['schedule_smooth']} "
                      f"[fixed cruise gains stay L{fcmp.get('worst_fixed_level','?')}; scheduling holds target "
                      f"zeta tighter: max |zeta-0.70| {fcmp.get('max_fixed_zeta_err',0):.2f}->{fcmp.get('max_scheduled_zeta_err',0):.2f}]")
            except Exception as e:
                w(f"  pitch SAS design: skipped ({type(e).__name__})")

    print("[+] flight-dynamics analysis charts (analysis_report.pdf) ...", flush=True)
    from tiltrotor import analysis_report
    (OUT / "analysis_report.pdf").write_bytes(analysis_report.build_analysis_pdf(dv, inp, r))

    print("[+] design substantiation report (substantiation.pdf) ...", flush=True)
    from tiltrotor import substantiation
    (OUT / "substantiation.pdf").write_bytes(substantiation.write_substantiation_pdf(dv, inp, r))

    print("[+] comprehensive design dossier (dossier.pdf) ...", flush=True)
    try:
        from tiltrotor import dossier
        (OUT / "dossier.pdf").write_bytes(dossier.build_dossier_pdf(dv, inp, r))
    except Exception as e:
        print(f"      dossier skipped ({type(e).__name__}: {e})", flush=True)

    if BUDGET == "thorough":                       # Pareto sweep is expensive
        print("[+] multi-objective Pareto front (pareto.csv) ...", flush=True)
        try:
            from tiltrotor import pareto
            pf = pareto.pareto_front(inp, n=3, budget="fast", airfoils=[dv.airfoil])
            pareto.write_pareto_csv(pf, OUT / "pareto.csv")
            print(f"      {pf['n_pareto']} non-dominated designs of {pf['n_evaluated']}", flush=True)
        except Exception as e:
            print(f"      Pareto skipped ({type(e).__name__}: {e})", flush=True)

    print("[7/7] standalone 3D viewer (viewer.html) ...", flush=True)
    import build_viewer
    build_viewer.main()

    print(f"\nDONE -> {OUT}", flush=True)
    for p in sorted(OUT.iterdir()):
        print(f"  {p.name:20s} {p.stat().st_size/1024:8.1f} KB", flush=True)


if __name__ == "__main__":
    main()
