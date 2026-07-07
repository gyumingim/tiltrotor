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

FIGURE_OF_MERIT = 0.65      # small-rotor hover efficiency
ETA_MOTOR = 0.85            # electrical -> shaft
ETA_PROP_CRUISE = 0.75      # propulsive efficiency in forward flight


def hover_power_W(thrust_total_N: float, rotor_radius_m: float, n_rotors: int,
                  rho: float = 1.225) -> float:
    """Total electrical power to hover, all rotors sharing the weight equally."""
    thrust_per_rotor = thrust_total_N / n_rotors
    disk_area = math.pi * rotor_radius_m ** 2
    p_ideal = thrust_per_rotor ** 1.5 / math.sqrt(2 * rho * disk_area)
    p_shaft = p_ideal / FIGURE_OF_MERIT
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
