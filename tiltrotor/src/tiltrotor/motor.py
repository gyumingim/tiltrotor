"""Motor sizing from measured regressions — mass, electrical constants, efficiency.

Replaces two constants that were doing real damage:

  `propulsion.rotor_mass_kg`  scaled the rotor group as 0.12*(R/0.20)^2, i.e. with DISK
                              AREA. That is a propeller-mass law; the motor dominates
                              the group and a motor's mass follows its TORQUE.
  `propulsion.ETA_MOTOR`      a flat 0.85, so the sizing loop could pick an ever-lighter
                              motor and never pay the efficiency it costs.

Both are the failure mode named in the source paper: *"specific torque approaches are
unreliable because a motor's specific torque is a variable function of available
cooling"*, and *"lowering mass increases losses and temperature, which the literature
models ignore"*. Measured there: a literature specific-torque regression predicted 31 g
where the validated algorithm predicted 60 g — a 93% under-prediction, because it did
not see the thermal limit.

Source
------
Aerospace 2024, 11(8), 649 — "Brushless DC Motor Sizing Algorithm for Small UAS
Conceptual Designers" (open access). Teardown of seven motors (24-600 g, stator aspect
ratio 1.4-9.0); regressions validated against an independent catalogue of 30 motors to
within 10% on mass and 20% on resistance, and against experiment to within 20% mass,
5% efficiency, 10% temperature.

Chain used here (paper equation numbers in brackets)::

    M      = 2 * tau * U_SFP                                   [4]
    U_SFP  = (pi/4) * Ds^2 * Ls,     ARs = Ds / Ls             [5][6]
    m_tot  = 10.30 g/cm^3 * U_SFP                              [14]
    km     = 333 * Ds^0.80 * U_SFP^0.52                        [19]
    km     = kt / sqrt(Rm)  =>  P_joule = (M/kt)^2 Rm = M^2/km^2   [3]
    eta    = Pout / (Pout + P_losses)                          [24][25]

The joule-loss identity is what makes this cheap: because km is defined as kt/sqrt(Rm),
the copper loss collapses to M^2/km^2 and needs neither kt nor Rm separately.

Cross-check against the paper's own measured motor 2 (120 g, 0.199 N.m at 4700 rpm,
tau = 10.3 kPa, ARs = 3.5): this chain returns Ds = 35 mm, mass 99 g (measured 120 g,
inside the stated 20%), km = 0.056 N.m/sqrt(W), copper loss 12.6 W against 98 W of
output — an efficiency near 0.85, which is where the flat constant came from and is now
derived rather than assumed.

Honest scope: radial-flux outrunners up to ~800 g; no-load current is an input, not
predicted; iron and harmonic losses are the paper's approximations, not a loss model of
their own.
"""
from __future__ import annotations

import math

# Electromagnetic shear stress is an OPERATING quantity, not a property of the motor.
# Misreading that cost a design iteration here: the paper's Table 3 reports 4.0 and
# 10.3 kPa for its two instrumented motors, and taking those as "the range motors are
# designed for" sized every motor about twice as heavy as this class actually uses
# (a real ~150 g motor at this aircraft's hover torque implies tau ~ 16 kPa).
#
# What the paper actually does: start at tau < 1 kPa and increment (~500 Pa steps) until
# the predicted motor temperature reaches 100 C — so the DESIGN shear stress is whatever
# the cooling allows. Including the battery mass needed to feed a less efficient motor,
# it finds the NET mass minimises near 15 kPa; past that the extra battery outweighs the
# motor mass saved. That inflection is the right default for a mass-driven design.
SHEAR_STRESS_TEST_POINTS_PA = (4.0e3, 10.3e3)     # the paper's two instrumented motors
SHEAR_STRESS_NET_MASS_INFLECTION_PA = 15.0e3      # net-mass optimum incl. battery
DEFAULT_SHEAR_STRESS_PA = 15.0e3                  # sit at that optimum

MASS_PER_STATOR_FOOTPRINT_KG_M3 = 10.30e3     # [14] 10.30 g/cm^3
KM_COEFF, KM_DS_EXP, KM_USFP_EXP = 333.0, 0.80, 0.52   # [19]
DEFAULT_STATOR_ASPECT_RATIO = 3.5     # mid of the teardown range (1.4-9.0)
IRON_LOSS_UPLIFT = 0.10               # [25] 10% of output approximates higher-order iron loss
DEFAULT_NO_LOAD_CURRENT_A = 0.5       # paper Table 3 mean; an input, not predicted

# Fraction of the motor+ESC+prop group that is the motor itself. Mirrors
# thermal.MOTOR_MASS_FRAC so the three consumers of group mass cannot drift apart.
MOTOR_MASS_FRACTION = 0.55


def size_motor(torque_Nm: float, omega_rad_s: float,
               shear_stress_Pa: float = DEFAULT_SHEAR_STRESS_PA,
               aspect_ratio: float = DEFAULT_STATOR_ASPECT_RATIO,
               no_load_current_A: float = DEFAULT_NO_LOAD_CURRENT_A,
               kt_Nm_per_A: float | None = None) -> dict:
    """Size one motor for a CONTINUOUS operating point and report what it costs.

    `torque_Nm` must be the CONTINUOUS (hover) shaft torque, not a control-authority
    peak: the shear stress here is a steady-state, thermally-limited quantity, and
    feeding it a burst torque over-sizes the motor. Burst capability is checked
    separately by `burst_margin`.
    """
    if torque_Nm <= 0 or shear_stress_Pa <= 0:
        return {"ok": False, "reason": "non-positive torque or shear stress"}
    u_sfp = torque_Nm / (2.0 * shear_stress_Pa)                       # [4]
    # U_SFP = (pi/4) Ds^2 Ls and ARs = Ds/Ls  =>  U_SFP = (pi/4) Ds^3 / ARs
    ds = (4.0 * aspect_ratio * u_sfp / math.pi) ** (1.0 / 3.0)        # [5][6]
    ls = ds / aspect_ratio
    m_motor = MASS_PER_STATOR_FOOTPRINT_KG_M3 * u_sfp                 # [14]
    km = KM_COEFF * ds ** KM_DS_EXP * u_sfp ** KM_USFP_EXP            # [19]

    p_out = torque_Nm * omega_rad_s
    p_joule = (torque_Nm / km) ** 2 if km > 0 else float("inf")       # [3] -> M^2/km^2
    # Iron loss kt*omega*I0 needs kt; when the caller has not supplied one, fold it into
    # the paper's 10%-of-output uplift rather than inventing a torque constant.
    p_iron = (kt_Nm_per_A * omega_rad_s * no_load_current_A
              if kt_Nm_per_A else 0.0)
    p_loss = p_joule + p_iron + IRON_LOSS_UPLIFT * p_out
    eta = p_out / (p_out + p_loss) if p_out > 0 else 0.0
    return {
        "ok": True,
        "motor_mass_kg": m_motor,
        "group_mass_kg": m_motor / MOTOR_MASS_FRACTION,
        "stator_footprint_m3": u_sfp,
        "stator_diameter_m": ds, "stator_length_m": ls,
        "figure_of_merit_km": km,
        "shaft_power_W": p_out,
        "loss_joule_W": p_joule, "loss_iron_W": p_iron + IRON_LOSS_UPLIFT * p_out,
        "efficiency": eta,
        "shear_stress_Pa": shear_stress_Pa,
        "specific_torque_Nm_per_kg": torque_Nm / m_motor if m_motor > 0 else 0.0,
        "past_net_mass_inflection": shear_stress_Pa > SHEAR_STRESS_NET_MASS_INFLECTION_PA,
    }


def burst_margin(sized: dict, peak_torque_Nm: float) -> dict:
    """How far past its continuous rating the control-authority peak pushes the motor.

    Expressed as the shear stress the peak implies, against the paper's measured range
    and the net-mass inflection. A burst that lands far above 15 kPa is not a motor you
    can buy in this class; it is a sign the control-thrust target needs a bigger motor
    or a lower rotor-speed limit.
    """
    if not sized.get("ok"):
        return {"ok": False}
    tau_peak = peak_torque_Nm / (2.0 * sized["stator_footprint_m3"])
    hi = SHEAR_STRESS_NET_MASS_INFLECTION_PA
    return {
        "ok": True,
        "peak_torque_Nm": peak_torque_Nm,
        "implied_shear_stress_Pa": tau_peak,
        "over_continuous": tau_peak / sized["shear_stress_Pa"],
        "over_net_mass_inflection": tau_peak / hi,
        "past_net_mass_inflection": tau_peak > SHEAR_STRESS_NET_MASS_INFLECTION_PA,
        "note": ("burst shear stress vs the 15 kPa net-mass/thermal design point; brief "
                 "bursts legitimately exceed it, sustained operation does not"),
    }


def efficiency_vs_shear_stress(torque_Nm: float, omega_rad_s: float,
                               taus_Pa=(4.0e3, 6.0e3, 8.0e3, 10.3e3, 15.0e3),
                               aspect_ratio: float = DEFAULT_STATOR_ASPECT_RATIO) -> list:
    """The trade a flat ETA_MOTOR cannot see: a lighter motor is a less efficient one.

    Shrinking the motor (higher shear stress) reduces the copper volume, which lowers
    the figure of merit km, which raises the copper loss for the same torque. The paper
    reports a nearly linear efficiency fall with shear stress and a net-mass inflection
    near 15 kPa once the extra battery is counted.
    """
    rows = []
    for tau in taus_Pa:
        s = size_motor(torque_Nm, omega_rad_s, tau, aspect_ratio)
        if s.get("ok"):
            rows.append({"shear_stress_Pa": tau, "motor_mass_kg": s["motor_mass_kg"],
                         "efficiency": s["efficiency"],
                         "figure_of_merit_km": s["figure_of_merit_km"]})
    return rows


def operating_efficiency(sized: dict, torque_Nm: float, omega_rad_s: float,
                         no_load_current_A: float = DEFAULT_NO_LOAD_CURRENT_A,
                         kt_Nm_per_A: float | None = None) -> dict:
    """Efficiency of an ALREADY-SIZED motor at a different operating point.

    A motor is sized once, in hover, and then flown at other torques. Its figure of
    merit km is fixed by the hardware, so the copper loss at any other point is just
    M^2/km^2 again — the same identity, different M. Using the hover efficiency in
    cruise would assume a motor whose losses do not depend on load.

    This matters for the rotor-speed question. Slowing a proprotor in cruise raises
    TORQUE even as it lowers power (M = P/omega, and omega falls faster than P), and
    both the motor and the ESC lose efficiency with torque, not with speed: Cal Poly
    (Green, MS thesis 2015, "Modeling and Test of the Efficiency of Electronic Speed
    Controllers for Brushless DC Motors") measures ESC efficiency falling with torque
    and bus voltage and NOT varying much with speed or switching frequency. An earlier
    note in this repo framed that cost as an rpm effect; the mechanism is torque.
    """
    if not sized.get("ok") or torque_Nm <= 0 or omega_rad_s <= 0:
        return {"ok": False}
    km = sized["figure_of_merit_km"]
    p_out = torque_Nm * omega_rad_s
    p_joule = (torque_Nm / km) ** 2 if km > 0 else float("inf")
    p_iron = (kt_Nm_per_A * omega_rad_s * no_load_current_A if kt_Nm_per_A else 0.0)
    p_loss = p_joule + p_iron + IRON_LOSS_UPLIFT * p_out
    return {"ok": True, "torque_Nm": torque_Nm, "omega_rad_s": omega_rad_s,
            "shaft_power_W": p_out, "loss_joule_W": p_joule,
            "efficiency": p_out / (p_out + p_loss),
            "torque_over_design": torque_Nm / sized_design_torque(sized)}


def sized_design_torque(sized: dict) -> float:
    """The continuous torque the motor was sized for, recovered from its footprint."""
    return 2.0 * sized["shear_stress_Pa"] * sized["stator_footprint_m3"]
