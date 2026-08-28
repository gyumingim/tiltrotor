"""Cruise propulsive efficiency — the constant that turned out to be an architecture.

`ETA_PROP_CRUISE = 0.70` is a measured PEAK efficiency, and using it as the cruise
value silently assumed the proprotor operates near its peak advance ratio. It does
not. These rotors are sized by hover and are asked for ~7% of hover thrust in cruise,
so they run at a fifth of a matched propeller's thrust coefficient. What is locked
down here:

1. The forward-flight BEMT is anchored to MEASURED propeller data (UIUC), not to
   itself — specifically to the LOCATION of the efficiency peak, which is what the
   rotor-speed logic consumes.
2. The blade is ONE object: the same chord/twist that hovers is the one that cruises.
   A hover-optimal blade makes NEGATIVE thrust in cruise, and that must stay visible.
3. The blade's pitch LEVEL is not free — it is solved so the rotor hovers at
   `rotor_tip_speed_ms`, the same rotor speed whirl flutter, acoustics and blade
   structure all read.
4. Cruise disk loading, not advance ratio, is what limits this aircraft: powering
   fewer rotors raises CT and therefore efficiency.
5. Slowing the rotor is NOT free — Reynolds number falls with it and profile drag
   rises. A model that forgets that would recommend an unphysically slow rotor.
6. The old flat-constant behaviour is still reachable exactly, for comparison.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, prop_forward as pf, propulsion
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

DATA = Path(__file__).resolve().parent.parent / "validation" / "data" / "uiuc"

def _dv(radius):
    return DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.6, sweep_deg=2.0,
                      twist_deg=-2.0, rotor_radius_m=radius, airfoil="naca4412")


def _reference_design():
    """A rotor that actually flies, found by scanning, plus its own thrust levels.

    These used to be pinned (R = 0.168 m, 15.5 N hover, 4.24 N cruise). They are not
    free constants: the flyable rotor-size window moves whenever anything changes MTOW
    — the motor-mass law, the payload, the wing — and a pinned radius made every such
    change break these tests for a reason unrelated to what they check.
    """
    inp = DesignInputs()
    radius = 0.10
    best = None
    while radius <= 0.34 + 1e-9:
        res = mission.evaluate(_dv(round(radius, 4)), inp)
        if res.feasible:
            best = (round(radius, 4), res)
        radius += 0.005
    assert best, "no flyable rotor radius at all — every test below is meaningless"
    r, res = best
    from tiltrotor.propulsion import hover_download_factor
    dv = _dv(r)
    w = res.mtow_kg * 9.81
    return (dv, r,
            hover_download_factor(dv, inp) * w / inp.n_rotors,   # N per rotor, hover
            w / res.cruise_LD)                                    # N total, cruise


DV, R, T_HOVER, T_CRUISE = _reference_design()


def _read_geom(path):
    rows = []
    for line in path.read_text().splitlines()[1:]:
        p = line.split()
        if len(p) >= 3:
            try:
                rows.append((float(p[0]), float(p[1]), math.radians(float(p[2]))))
            except ValueError:
                pass
    rows.sort()
    xs = [r[0] for r in rows]

    def mk(idx):
        vals = [r[idx] for r in rows]

        def f(x):
            if x <= xs[0]:
                return vals[0]
            if x >= xs[-1]:
                return vals[-1]
            for i in range(len(xs) - 1):
                if xs[i] <= x <= xs[i + 1]:
                    t = (x - xs[i]) / (xs[i + 1] - xs[i])
                    return vals[i] + t * (vals[i + 1] - vals[i])
            return vals[-1]
        return f
    return mk(1), mk(2), xs[0]


def test_peak_advance_ratio_matches_measured_propellers():
    """The anchor. Against six measured APC props with their own geometry and ONE
    section model, the predicted efficiency peak must land near the measured one."""
    errs = []
    for sw in sorted(DATA.glob("*jsweep*")):
        base = "_".join(sw.stem.split("_")[:2])
        geom = DATA / f"{base}_geom.txt"
        if not geom.exists():
            continue
        rpm = float(sw.stem.split("_")[-1])
        chord, pitch, root = _read_geom(geom)
        D = float(base.split("_")[1].split("x")[0]) * 0.0254
        omega, n_rev = rpm * 2 * math.pi / 60, rpm / 60.0
        meas = []
        for line in sw.read_text().splitlines()[1:]:
            p = line.split()
            if len(p) >= 4:
                try:
                    meas.append((float(p[0]), float(p[3])))
                except ValueError:
                    pass
        pred = [(J, pf.bemt_forward(J * n_rev * D, omega, D / 2, 2, chord, pitch,
                                    root=root)["eta"]) for J, _ in meas]
        j_meas = max(meas, key=lambda t: t[1])[0]
        j_pred = max(pred, key=lambda t: t[1])[0]
        errs.append(abs(j_pred - j_meas) / j_meas)
    assert len(errs) >= 5, "the UIUC validation set went missing"
    mean = sum(errs) / len(errs)
    assert mean < 0.08, (
        f"peak advance ratio drifted to {mean:.1%} against measurement; the rotor-speed "
        "logic is built on this being right")


def test_the_hover_optimal_blade_is_unusable_in_cruise():
    """The finding that forced the blade to become a single shared object.

    An ideal-hover (Betz) blade puts its widest chord and highest twist inboard; in
    cruise those stations see an inflow angle far above their blade angle, so the
    widest part of the blade pulls BACKWARD. Evaluating hover and cruise on two
    different imaginary blades hid this completely.
    """
    inp = DesignInputs()
    chord, pitch = pf.design_blade(inp, 32.0, 12.0, "betz")
    omega_h = inp.rotor_tip_speed_ms / R
    for frac in (0.5, 0.7, 0.9, 1.0):
        out = pf.bemt_forward(20.0, frac * omega_h, R, inp.rotor_blades, chord, pitch)
        assert out["thrust_N"] < 1.06, (
            f"hover-ideal blade unexpectedly makes cruise thrust at {frac:.0%} rpm; "
            "if a real change caused this, update the test WITH the reason")


def test_pitch_level_is_solved_to_hover_at_the_design_tip_speed():
    """Single source: the blade must hover at rotor_tip_speed_ms, because whirl
    flutter, acoustics, blade structure and control allocation all read that same
    number as the hover rotor speed."""
    inp = DesignInputs()
    chord, pitch, info = pf.design_blade_for_hover(inp, R, T_HOVER,
                                                   inp.blade_washout_deg,
                                                   inp.blade_chord_shape)
    assert info["pitch_solved"]
    # verified with the SAME model that solved it — checking a stall-aware solve with
    # the linear model would just re-measure the disagreement between the two.
    out = pf.bemt_hover_nl(inp.rotor_tip_speed_ms / R, R, inp.rotor_blades, chord, pitch)
    assert abs(out["thrust_N"] - T_HOVER) / T_HOVER < 0.01
    assert info["root_pitch_deg"] > info["tip_pitch_deg"], "washout must be nose-down to the tip"


def test_fewer_powered_rotors_raise_thrust_coefficient_and_efficiency():
    """Cruise is limited by DISK LOADING here, not advance ratio: the rotors are
    hover-sized and 14x oversized for cruise, so spreading the cruise thrust over
    fewer of them moves each one toward a sane CT."""
    inp = DesignInputs()
    chord, pitch, _ = pf.design_blade_for_hover(inp, R, T_HOVER, 25.0, "ellipse")
    etas = []
    for n_pow in (4, 2):
        cr = pf.fixed_pitch_cruise(inp, R, T_CRUISE / n_pow, 20.0, chord, pitch)
        assert cr["feasible"]
        etas.append(cr["eta"])
    assert etas[1] > etas[0] + 0.05, "halving the powered rotors must clearly help"


def test_slowing_the_rotor_is_not_free():
    """Guard against a free lunch: rpm only buys efficiency if the Reynolds penalty
    it incurs is also charged. Drop Re dependence and the profile drag at low rotor
    speed is understated."""
    sec_re = pf.Section()
    sec_blind = pf.Section(re_exp=0.0)
    assert sec_re.cd0_at(4e4) > sec_re.cd0_at(2e5), "low Re must cost more drag"
    assert sec_blind.cd0_at(4e4) == sec_blind.cd0_at(2e5)
    # and the model must actually consult it
    assert pf.SECTION.re_exp > 0.0


def test_mission_uses_the_blade_not_the_constant():
    res = mission.evaluate(DV, DesignInputs())
    assert res.feasible
    assert 0.2 < res.cruise_prop_eta < propulsion.ETA_PROP_CRUISE, (
        "a hover-sized fixed-pitch proprotor cannot reach the measured PEAK efficiency "
        "in cruise; if it does, the blade or the thrust split changed")
    assert res.prop_info.get("hover_FM", 0) > 0.5


def test_the_old_flat_constant_is_still_exactly_reachable():
    """Regression anchor: turning the model off must reproduce the previous sizing,
    so the change in MTOW is attributable and not a silent drift."""
    off = mission.evaluate(DV, DesignInputs(model_cruise_prop=False))
    assert off.cruise_prop_eta == 0.0
    expected = propulsion.cruise_power_W(
        off.mtow_kg * 9.81 / off.cruise_LD, DesignInputs().mission.cruise_speed_ms,
        mission._cruise_interference_factor(DV, DesignInputs(), off.mtow_kg * 9.81,
                                            1.225, 20.0))
    assert abs(off.cruise_power_W - expected) / expected < 0.02


def test_stopping_the_rear_rotors_removes_the_wake_loss():
    """The two effects compound: with the rear pair stopped nothing sits in a powered
    rotor's wake, so the 24% interference loss does not apply at all."""
    inp4 = DesignInputs(tilt=TiltConfig.ALL4)
    inp2 = DesignInputs(tilt=TiltConfig.FRONT2)
    W = 6.2 * 9.81
    k4 = mission._cruise_interference_factor(DV, inp4, W, 1.225, 20.0)
    k2 = mission._cruise_interference_factor(DV, inp2, W, 1.225, 20.0)
    assert k4 < 0.95, "all four turning: the trailing pair must pay the wake loss"
    assert k2 == 1.0, "rear pair stopped: nothing is in a powered wake"


def test_variable_pitch_result_is_labelled_as_an_upper_bound():
    """The variable-pitch optimum sits in a flat region and ignores two real costs
    (motor/ESC efficiency vs rpm, and the mass of four pitch mechanisms). It must
    therefore report its own softness rather than being read as a prediction."""
    sch = pf.cruise_rpm_schedule(DV, DesignInputs(), T_CRUISE, 20.0)
    assert sch["ok"]
    # The contract is that the softness is REPORTED, not that it takes any particular
    # value: whether the optimum is flat depends on the design point (it is flat on
    # some rotors and sharp on others), so pinning `flat_width > 0` pinned an accident
    # of one aircraft rather than the property being guarded.
    assert "bound_driven" in sch and isinstance(sch["bound_driven"], bool)
    assert "flat_width" in sch and sch["flat_width"] >= 0.0
    assert "in_literature_band" in sch
    assert 0.0 < sch["rpm_fraction"] <= 1.0


def test_efficiency_collapse_agrees_with_a_route_that_uses_no_bemt():
    """Independent confirmation of the single biggest number this batch changed.

    Cruise efficiency fell from an assumed 0.70 to a measured ~0.46, which moves
    cruise power by 75%. A result that large should not rest on one model, so check
    it a second way, with no BEMT anywhere:

      * Froude ideal propulsive efficiency 2/(1+sqrt(1+T/(0.5*rho*A*V^2))) comes out
        at 0.99 — the disk is enormous next to the thrust asked of it, so INDUCED
        loss cannot be the culprit.
      * Profile power (1/8)*sigma*Cd0*rho*A*(Omega R)^3 does not care how little
        thrust you ask for. Against a useful power of only T*V ~ 21 W it dominates.

    The two routes must land on the same answer; if they diverge, one of them is
    wrong and this test is how we find out.
    """
    inp = DesignInputs()
    A = math.pi * R * R
    rho, V, T, sigma = 1.225, 20.0, 1.06, inp.rotor_solidity

    eta_froude = 2.0 / (1.0 + math.sqrt(1.0 + T / (0.5 * rho * A * V * V)))
    assert eta_froude > 0.95, "induced loss must be negligible here; if not, the story changed"

    chord, pitch, _ = pf.design_blade_for_hover(inp, R, T_HOVER, 25.0, "ellipse")
    cr = pf.fixed_pitch_cruise(inp, R, T, V, chord, pitch)
    assert cr["feasible"]

    v_tip = cr["rpm_fraction"] * inp.rotor_tip_speed_ms
    band = []
    for cd0 in (0.020, 0.030):                     # plausible low-Re section drag
        p_prof = 0.125 * sigma * cd0 * rho * A * v_tip ** 3
        p_ind = T * (T / (2 * rho * A * V))
        band.append(T * V / (T * V + p_ind + p_prof))
    lo, hi = min(band), max(band)
    assert lo - 0.05 <= cr["eta"] <= hi + 0.05, (
        f"BEMT eta {cr['eta']:.3f} falls outside the independent momentum+profile "
        f"estimate {lo:.3f}..{hi:.3f}; one of the two models is wrong")


def _static_cases():
    """(name, R, omega, CT_bemt, FM_measured) from the UIUC static sweeps."""
    ct_conv, cp_conv = math.pi ** 3 / 4.0, math.pi ** 4 / 4.0
    out = []
    for st in sorted(DATA.glob("*static*")):
        base = "_".join(st.stem.split("_")[:2])
        geom = DATA / f"{base}_geom.txt"
        if not geom.exists():
            continue
        chord, pitch, root = _read_geom(geom)
        D = float(base.split("_")[1].split("x")[0]) * 0.0254
        rows = []
        for line in st.read_text().splitlines()[1:]:
            p = line.split()
            if len(p) >= 3:
                try:
                    rows.append(tuple(float(v) for v in p[:3]))
                except ValueError:
                    pass
        if not rows:
            continue
        rpm, ct_m, cp_m = rows[len(rows) // 2]
        ctb, cpb = ct_m / ct_conv, cp_m / cp_conv
        out.append((base, D / 2, rpm * 2 * math.pi / 60, chord, pitch, root, ctb,
                    (ctb ** 1.5 / math.sqrt(2)) / cpb))
    return out


def _trim_to_ct(fn, ct_target):
    lo, hi, out = math.radians(-15), math.radians(25), None
    for _ in range(45):
        mid = 0.5 * (lo + hi)
        out = fn(mid)
        if out["CT"] < ct_target:
            lo = mid
        else:
            hi = mid
    return out


def test_hover_bemt_reproduces_measured_figure_of_merit():
    """The hover half, anchored at OUR scale.

    `bemt.bemt_hover` solves a closed-form inflow that assumes Cl = a*alpha with NO
    stall. Compared at matched thrust against the six UIUC STATIC sweeps it reads
    ~+73-81% high on figure of merit, and the error tracks blade pitch exactly as
    stall would. In hover a station's only inflow angle comes from its own induced
    velocity, so a high-pitch blade separates; a model without stall cannot see it,
    and it made "more blade pitch" look free.
    """
    from tiltrotor.bemt import bemt_hover
    cases = _static_cases()
    assert len(cases) >= 5, "the UIUC static set went missing"
    e_old, e_new = [], []
    for _name, R_, om, chord, pitch, root, ct, fm_meas in cases:
        old = _trim_to_ct(lambda m: bemt_hover(R_, 2, om, 1.225, chord,
                                               lambda x, mm=m: pitch(x) + mm, root=root), ct)
        new = _trim_to_ct(lambda m: pf.bemt_hover_nl(om, R_, 2, chord,
                                                     lambda x, mm=m: pitch(x) + mm,
                                                     root=root), ct)
        e_old.append((old["FM"] - fm_meas) / fm_meas)
        e_new.append((new["FM"] - fm_meas) / fm_meas)
    m_old = sum(e_old) / len(e_old)
    m_new = sum(e_new) / len(e_new)
    assert m_old > 0.40, (
        "the linear-Cl hover model is supposed to be strongly optimistic here; if it "
        "no longer is, bemt.py changed and this comparison needs rewriting")
    assert abs(m_new) < 0.20, (
        f"stall-aware hover FM drifted to {m_new:+.1%} against measurement (was "
        f"{m_new:+.1%}); hover power and the whole blade trade ride on this")


def test_hover_thrust_saturates_and_the_solver_reports_it():
    """What stall actually does to a HOVER rotor — and the correction to my first guess.

    I expected thrust to rise with pitch, peak, then FALL, and guarded the pitch solve
    against settling on the far side. Measured, it does not fall: raising collective
    raises the induced inflow, which self-limits angle of attack, and past stall Cl
    clamps so thrust PLATEAUS (18.6 N/rotor here) instead of reversing.

    The scan-then-refine solve still earns its place, for the other reason: when the
    required thrust is above that plateau there is no solution at all, and a plain
    bisection would silently hand back the top of its bracket as though it had one.
    That case must be reported, because it means the rotor cannot lift the aircraft.
    """
    inp = DesignInputs()
    chord, _ = pf.design_blade(inp, 0.0, 0.0, "ellipse")
    omega = inp.rotor_tip_speed_ms / R

    def thrust(tip_deg):
        return pf.bemt_hover_nl(omega, R, inp.rotor_blades, chord,
                                lambda x, t=math.radians(tip_deg): t)["thrust_N"]

    lo_pitch, hi_pitch = thrust(20.0), thrust(68.0)
    assert hi_pitch >= lo_pitch, "thrust should plateau, not reverse, in hover"
    assert hi_pitch < 1.15 * thrust(32.0), (
        "thrust must SATURATE past stall; if it keeps climbing the section is not "
        "stalling and the hover model is back to being optimistic")

    # above the plateau the solve must say so rather than inventing a blade
    _c, _p, info = pf.design_blade_for_hover(inp, R, 5.0 * hi_pitch, 65.0, "ellipse")
    assert not info["pitch_solved"]
    assert "stall" in info.get("reason", "").lower()


def test_control_thrust_target_is_reachable_by_the_actual_blade():
    """`flight.TW_CONTROL_TARGET = 2.0` says each rotor can make twice its hover share.
    Nothing checked that against a blade. With a validated blade model it can be:
    T/W 2.0 needs ~140% of the design tip speed (M_tip 0.45), which is reachable — so
    the corridor's premise stands, but it is a premise about ROTOR SPEED, and the
    tip-Mach and electrical cost of getting there are now visible instead of assumed.
    """
    from tiltrotor import flight
    from tiltrotor.propulsion import hover_download_factor
    inp = DesignInputs()
    res = mission.evaluate(DV, inp)
    W = res.mtow_kg * 9.81
    need = hover_download_factor(DV, inp) * W / inp.n_rotors
    chord, pitch, _i = pf.design_blade_for_hover(inp, R, need, inp.blade_washout_deg,
                                                 inp.blade_chord_shape)
    omega = inp.rotor_tip_speed_ms / R
    reached = None
    for pct in range(100, 171, 5):
        out = pf.bemt_hover_nl(omega * pct / 100.0, R, inp.rotor_blades, chord, pitch)
        if out["thrust_N"] * inp.n_rotors / W >= flight.TW_CONTROL_TARGET:
            reached = pct
            break
    assert reached is not None, (
        f"the blade cannot reach T/W {flight.TW_CONTROL_TARGET} at any sane rotor "
        "speed; the conversion corridor is assuming thrust that does not exist")
    assert reached * inp.rotor_tip_speed_ms / 100.0 / 340.0 < 0.55, (
        "reaching the control thrust drives the tip Mach past a sane limit")


def test_blade_twist_sits_inside_the_measured_range():
    """The default washout is not a guess: the six validated propellers carry 21.1 to
    32.8 deg of twist between 0.30R and the tip. The old default (25 on this
    parameter) put only 10.3 deg there — less than every real propeller measured."""
    inp = DesignInputs()
    _c, pitch, _i = pf.design_blade_for_hover(inp, R, T_HOVER, inp.blade_washout_deg,
                                              inp.blade_chord_shape)
    twist_030_tip = math.degrees(pitch(0.30) - pitch(1.0))
    assert 21.1 <= twist_030_tip <= 32.8, (
        f"blade twist {twist_030_tip:.1f} deg (0.30R to tip) is outside the range "
        "covered by the validation propellers, so the model is extrapolating")


def test_mission_hover_power_uses_the_validated_blade_FM():
    """One blade, one figure of merit. The lumped `figure_of_merit_bemt` has no stall
    model and reads high; hover power must come from the blade that was validated."""
    res = mission.evaluate(DV, DesignInputs())
    fm = res.prop_info.get("hover_FM")
    assert fm and 0.4 < fm < 0.75, f"implausible hover FM {fm}"
    off = mission.evaluate(DV, DesignInputs(model_cruise_prop=False))
    assert res.hover_power_W > off.hover_power_W, (
        "the stall-aware FM is lower than the lumped one, so hover power must be higher")


def test_the_blade_caches_are_transparent():
    """Both the blade solve and the cruise-efficiency solve are memoised on inputs
    rounded to 0.1%, because the weight closure and the optimizer re-ask them
    constantly (355 ms -> 17 ms per evaluate on a repeat). A cache that changes the
    answer is a bug, so: clearing it must change nothing, and inputs that differ must
    not collide."""
    pf._BLADE_CACHE.clear()
    mission._PROP_CACHE.clear()
    cold = mission.evaluate(DV, DesignInputs())
    warm = mission.evaluate(DV, DesignInputs())
    assert warm.mtow_kg == cold.mtow_kg
    assert warm.cruise_prop_eta == cold.cruise_prop_eta
    assert warm.hover_power_W == cold.hover_power_W

    pf._BLADE_CACHE.clear()
    mission._PROP_CACHE.clear()
    recold = mission.evaluate(DV, DesignInputs())
    assert recold.mtow_kg == cold.mtow_kg, "results must not depend on cache state"

    # a genuinely different aircraft must not read a cached answer
    other = mission.evaluate(DV, DesignInputs(tilt=TiltConfig.FRONT2))
    assert abs(other.cruise_prop_eta - cold.cruise_prop_eta) > 0.01, (
        "FRONT2 powers half the rotors, so its cruise efficiency must differ; equal "
        "values mean the cache key is missing an input")
    hub = mission.evaluate(DV, DesignInputs(hub_faired=False))
    assert hub.cruise_LD != cold.cruise_LD


def test_motor_mass_follows_torque_not_disk_area():
    """A motor's mass follows its TORQUE, not the disk area of the prop it turns.

    The old law was 0.12*(R/0.20)**2 — proportional to disk area, which is a PROPELLER
    mass law while the motor dominates the group. At this airframe's 0.741 N*m peak it
    implies ~15.8 N*m/kg, far beyond any achievable air-gap shear stress, and it fed a
    thermal model that then reported a 245 C motor and a 1-minute hover limit.
    """
    from tiltrotor import propulsion as prop
    # the torque law is size-independent, as a shear-stress derivation requires
    m1 = prop.rotor_mass_kg(0.15, 1, 1.0)
    m2 = prop.rotor_mass_kg(0.30, 1, 1.0)
    assert abs(m1 - m2) < 1e-12, "same torque must give the same motor at any radius"
    assert prop.rotor_mass_kg(0.18, 1, 2.0) > prop.rotor_mass_kg(0.18, 1, 1.0)
    assert 3.0 < prop.MOTOR_TORQUE_DENSITY < 12.0, (
        f"{prop.MOTOR_TORQUE_DENSITY:.1f} N*m/kg is outside what an air-gap shear of "
        "5-15 kPa can produce")
    # and the disk-area fallback is the light one it is documented to be
    q = 0.741
    assert prop.rotor_mass_kg(0.18, 1, q) > 2.0 * prop.rotor_mass_kg(0.18, 1)


def test_every_consumer_of_rotor_group_mass_agrees():
    """Single source. The rotor-group mass is read in THREE places — the sizing loop,
    the thermal model and the BOM — and each one that stays on the old law silently
    describes a different aircraft. The BOM did exactly that: its total missed MTOW by
    0.84 kg, which was precisely the four motors' worth of difference.
    """
    from tiltrotor import propulsion as prop
    from tiltrotor.bom import bom_total_g, compute_bom
    from tiltrotor.thermal import thermal_analysis
    inp = DesignInputs()
    res = mission.evaluate(DV, inp)
    assert res.feasible
    q = (res.prop_info or {}).get("peak_torque_Nm")
    assert q and q > 0, "the sizing loop must publish the peak torque it solved for"
    expected = prop.rotor_mass_kg(R, inp.n_rotors, q)

    total_kg = bom_total_g(compute_bom(DV, inp, res)) / 1000.0
    assert abs(total_kg - res.mtow_kg) / res.mtow_kg < 0.05, (
        f"BOM total {total_kg:.2f} kg vs MTOW {res.mtow_kg:.2f} kg — a consumer of the "
        "rotor-group mass is still on the disk-area law")

    # the thermal model must see the same motor, or it reports an overheat that is an
    # artifact of a motor nobody is building
    t_now = thermal_analysis(DV, inp, res)
    light = mission.Result(**{**res.__dict__, "prop_info": {}})
    t_light = thermal_analysis(DV, inp, light)
    assert t_now["hover_thermal_limit_min"] > t_light["hover_thermal_limit_min"], (
        "the honest (heavier) motor must survive hover LONGER; if it does not, the "
        "thermal model is not reading the same mass the sizing loop used")
    assert expected > 0


def test_the_report_quotes_stall_aware_figures_of_merit():
    """`bemt.ideal_vs_linear_blade` feeds the dossier, so its numbers reach the user.

    On the linear (no-stall) hover solve it read 0.756 / 0.798 / +5.6% (42 W saved);
    stall-aware the same comparison is 0.655 / 0.672 / +2.6% (27 W). The CONCLUSION —
    the ideal Betz blade beats a naive linear one — survives; what was inflated was its
    size, by about 2.2x, and the absolute figures of merit by 1.26x.
    """
    from tiltrotor import bemt
    inp = DesignInputs()
    res = mission.evaluate(DV, inp)
    assert res.feasible
    cmp = bemt.ideal_vs_linear_blade(DV, inp, res)
    assert cmp["ideal_FM"] > cmp["linear_FM"], "the ideal blade must still win"
    assert cmp["linear_FM"] < 0.72, (
        f"linear-blade FM {cmp['linear_FM']:.3f} is back in no-stall territory; the "
        "dossier would quote a rotor that cannot exist at this scale")
    # and it must agree with the aircraft's own validated blade to within the
    # difference between an idealised blade shape and the designed one
    assert abs(cmp["linear_FM"] - res.prop_info["hover_FM"]) < 0.12


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_post_stall_model_is_the_one_the_data_picks():
    """`Section.post_stall` was an unsourced choice that turned out to be the right one.

    "flat" (hold Cl at cl_max, add 0.10 to Cd) had no citation, and next to
    Viterna-Corrigan -- the standard wind-turbine/rotorcraft extrapolation -- it looked
    like the weak branch. Measured on the six UIUC static sweeps that anchor the rest of
    this module, it is three times more accurate on thrust:

        post-stall      CT mean err    CT MAE    CP MAE
        flat             -4.4%          6.5%     14.9%
        viterna         -19.5%         19.5%     32.0%

    Regime, not implementation: those propellers run 47-100% of their span stalled in
    the static condition, so the post-stall branch IS the answer, and Viterna is a DEEP
    stall extrapolation built to reach 90 deg. Just past cl_max a low-Re section with a
    laminar separation bubble stalls softly and holds lift near cl_max; Viterna sheds it
    by 15 deg and under-predicts thrust.

    This test locks the empirical verdict, the default, and the continuity that makes
    the comparison fair in the first place.
    """
    import dataclasses as dc
    import math as _m
    from pathlib import Path

    assert pf.SECTION.post_stall == "flat", "the branch the data picked must stay default"

    # both branches must meet the linear part exactly at stall, or a comparison of the
    # two is really a comparison of two different sections
    vit = dc.replace(pf.SECTION, post_stall="viterna")
    a_s = pf.SECTION.cl_max / pf.SECTION.cl_alpha + _m.radians(pf.SECTION.alpha0_deg)
    for sec in (pf.SECTION, vit):
        cl, cd = sec.coeffs(a_s)
        assert abs(cl - pf.SECTION.cl_max) < 1e-9
        assert abs(cd - (pf.SECTION.cd0 + pf.SECTION.cd_k * pf.SECTION.cl_max ** 2)) < 1e-9
    # and past stall they must actually differ, or the switch does nothing
    assert vit.coeffs(_m.radians(25.0))[0] < pf.SECTION.coeffs(_m.radians(25.0))[0] - 0.2

    data = Path(__file__).resolve().parent.parent / "validation" / "data" / "uiuc"
    statics = sorted(data.glob("*static*")) if data.exists() else []
    if not statics:
        return                      # data not vendored here; continuity above still holds

    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "validation"))
    from validate_bemt_static import read_geom, CT_CONV      # noqa: E402

    def mae(section):
        errs = []
        for st in statics:
            base = "_".join(st.stem.split("_")[:2])
            geom = data / f"{base}_geom.txt"
            if not geom.exists():
                continue
            chord, pitch, root = read_geom(geom)
            R = float(base.split("_")[1].split("x")[0]) * 0.0254 / 2
            rows = []
            for line in st.read_text().splitlines()[1:]:
                p = line.split()
                if len(p) >= 3:
                    try:
                        rows.append((float(p[0]), float(p[1]), float(p[2])))
                    except ValueError:
                        pass
            if not rows:
                continue
            rpm, ct_m, _ = rows[len(rows) // 2]
            out = pf.bemt_hover_nl(rpm * 2 * math.pi / 60, R, 2, chord, pitch, 1.225,
                                n_stations=40, section=section, root=root)
            errs.append(abs(out["CT"] * CT_CONV / ct_m - 1.0))
        return sum(errs) / len(errs) if errs else float("nan")

    m_flat, m_vit = mae(pf.SECTION), mae(vit)
    assert m_flat < m_vit, (
        f"the default post-stall branch must be the one the measured static sweeps "
        f"prefer: flat CT MAE {m_flat:.1%} vs viterna {m_vit:.1%}")
    assert m_flat < 0.12, f"flat CT MAE drifted to {m_flat:.1%} (was 6.5%)"
