"""Rotor hover power (momentum theory) and cruise propulsive power.

Hover model — ideal momentum theory with a figure-of-merit correction:
    P_ideal (per rotor) = T^1.5 / sqrt(2 * rho * A),   A = pi * R^2
    P_shaft = P_ideal / FM
    P_elec  = P_shaft / eta_motor
This is the standard hover relation (see Leishman, *Principles of Helicopter
Aerodynamics*). FM ~ 0.6-0.7 is typical for small UAV rotors; eta_motor ~ 0.85.

Cruise — the wing carries lift, the rotor(s) only overcome drag:
    P_elec = drag * V / (eta_prop * eta_motor)
"""
from __future__ import annotations

import math

FIGURE_OF_MERIT = 0.65      # fallback small-rotor hover efficiency
ETA_MOTOR = 0.85            # electrical -> shaft
ETA_PROP_CRUISE = 0.75      # propulsive efficiency in forward flight
KAPPA_INDUCED = 1.15        # induced power factor (non-ideal wake)


def figure_of_merit_bemt(thrust_per_rotor_N: float, rotor_radius_m: float, rho: float,
                         tip_speed_ms: float, solidity: float, blade_cd0: float) -> float:
    """Hover figure of merit from blade-element momentum theory.

    C_T = T / (rho * A * Vtip^2);  C_P = kappa*C_T^1.5/sqrt(2) + sigma*cd0/8;
    FM = (C_T^1.5/sqrt(2)) / C_P.  Replaces the fixed FM with a physics-based
    value that responds to disk loading, tip speed and blade solidity.
    """
    A = math.pi * rotor_radius_m ** 2
    C_T = thrust_per_rotor_N / (rho * A * tip_speed_ms ** 2)
    if C_T <= 0:
        return FIGURE_OF_MERIT
    ideal = C_T ** 1.5 / math.sqrt(2)
    C_P = KAPPA_INDUCED * ideal + solidity * blade_cd0 / 8
    return min(max(ideal / C_P, 0.3), 0.85)


def hover_power_W(thrust_total_N: float, rotor_radius_m: float, n_rotors: int,
                  rho: float = 1.225, tip_speed_ms: float | None = None,
                  solidity: float = 0.10, blade_cd0: float = 0.02) -> float:
    """Total electrical power to hover, all rotors sharing the weight equally.

    If tip_speed_ms is given, the figure of merit comes from BEMT; otherwise the
    fixed FIGURE_OF_MERIT is used.
    """
    thrust_per_rotor = thrust_total_N / n_rotors
    disk_area = math.pi * rotor_radius_m ** 2
    fm = (figure_of_merit_bemt(thrust_per_rotor, rotor_radius_m, rho, tip_speed_ms,
                               solidity, blade_cd0)
          if tip_speed_ms else FIGURE_OF_MERIT)
    p_ideal = thrust_per_rotor ** 1.5 / math.sqrt(2 * rho * disk_area)
    p_shaft = p_ideal / fm
    return n_rotors * p_shaft / ETA_MOTOR


def cruise_power_W(drag_N: float, speed_ms: float) -> float:
    """Total electrical power in cruise for a given trimmed drag."""
    return drag_N * speed_ms / (ETA_PROP_CRUISE * ETA_MOTOR)


def rotor_mass_kg(rotor_radius_m: float, n_rotors: int) -> float:
    """Motor + ESC + prop mass per rotor, scaled from a 0.20 m reference rotor.

    A 0.20 m-class quad motor+prop+ESC group is ~0.12 kg; mass grows roughly
    with disk area (R^2) for a fixed disk loading. Conceptual estimate.
    """
    per_rotor = 0.12 * (rotor_radius_m / 0.20) ** 2
    return n_rotors * per_rotor
