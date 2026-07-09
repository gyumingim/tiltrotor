"""Design inputs, mission, and design-variable definitions.

Everything the user fixes (tilt layout, mission, bounds, objective weights)
lives in `DesignInputs`. Everything the optimizer is free to move lives in
`DesignVars`. Keeping the two apart is what makes the "fixed vs optimized"
split in STATUS.md concrete in code.

Units are SI unless the field name says otherwise (kg, m, m/s, s, W, N).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class TiltConfig(str, Enum):
    """Which rotors tilt from hover (vertical) to cruise (horizontal).

    ALL4      : all 4 rotors tilt forward and provide cruise thrust.
    FRONT2    : only the 2 front rotors tilt for cruise thrust; the rear 2
                stop in cruise. Stopped rotors are still carried as mass and
                add a small parasite drag (see mission.py).
    """
    ALL4 = "all4"       # 4개 전부 틸트
    FRONT2 = "front2"   # 앞 2개만 틸트, 뒤 2개는 순항 시 정지


@dataclass
class Mission:
    """What the aircraft has to do. Drives sizing and the objective."""
    payload_kg: float = 2.0
    cruise_speed_ms: float = 20.0
    altitude_m: float = 0.0          # ISA sea level by default
    target_endurance_min: float = 30.0
    hover_time_min: float = 2.0      # total VTOL/hover budget (takeoff+landing)
    transition_time_min: float = 0.5  # tilt hover<->cruise (both directions)
    climb_rate_ms: float = 2.5       # target rate of climb
    reserve_fraction: float = 0.20   # battery reserve kept unused (never land at 0%)


@dataclass
class ObjectiveWeights:
    """Multi-objective weights. Higher = more important. Normalized internally.

    The optimizer minimizes a weighted sum of normalized penalties, so these
    are relative priorities, not physical units.
    """
    hover: float = 1.0    # minimize hover power
    cruise: float = 1.0   # maximize cruise L/D (minimize cruise power)
    weight: float = 1.0   # minimize MTOW


@dataclass
class MaterialSpec:
    """3D-print material + slicer settings used to estimate the printed wing mass.

    Wing mass = shell (n_walls * line_width thick) + gyroid infill fraction of
    the remaining interior. Defaults are the user's setup: PLA, 2 walls, 5%
    gyroid. Set `use_printed=False` to fall back to the areal-density estimate.
    """
    use_printed: bool = True
    name: str = "PLA"
    density_kg_m3: float = 1240.0   # PLA ~1.24 g/cm^3
    n_walls: int = 2
    line_width_mm: float = 0.4      # typical 0.4 mm nozzle line width
    infill_fraction: float = 0.05   # 5% gyroid
    yield_strength_MPa: float = 40.0  # PLA printed tensile yield (conservative)
    youngs_modulus_GPa: float = 3.5   # PLA stiffness


@dataclass
class Bounds:
    """(min, max) search range for each continuous design variable."""
    span_m: tuple[float, float] = (0.8, 3.0)
    aspect_ratio: tuple[float, float] = (5.0, 14.0)
    taper: tuple[float, float] = (0.4, 1.0)
    sweep_deg: tuple[float, float] = (0.0, 15.0)
    twist_deg: tuple[float, float] = (-5.0, 0.0)   # tip washout (negative)
    rotor_radius_m: tuple[float, float] = (0.12, 0.45)


# Candidate airfoils tried by the optimizer (outer categorical loop).
# Chosen to span low-Re UAV cambered sections; all resolvable by NeuralFoil.
AIRFOIL_CANDIDATES: list[str] = ["naca2412", "naca4412", "sd7037", "clarky"]


@dataclass
class DesignInputs:
    """The full fixed problem statement the user provides in the UI."""
    tilt: TiltConfig = TiltConfig.ALL4
    n_rotors: int = 4
    n_wings: int = 1                 # 1 = monoplane, 2 = tandem
    mission: Mission = field(default_factory=Mission)
    weights: ObjectiveWeights = field(default_factory=ObjectiveWeights)
    bounds: Bounds = field(default_factory=Bounds)
    material: MaterialSpec = field(default_factory=MaterialSpec)
    add_tail: bool = True                 # size a conventional tail (monoplane only)
    target_static_margin: float = 0.15    # desired pitch stability margin (fraction of MAC)
    enforce_balance: bool = True          # penalize designs the battery cannot trim
    # Calibration: scale printed structural mass to match a measured build.
    # 1.0 = raw model. Raise/lower after weighing a real airframe (see VALIDATION.md).
    structure_calibration: float = 1.0
    # Low-fidelity corrections / rotor model (see IMPROVEMENTS.md)
    drag_margin: float = 1.35             # VLM/AeroBuildup under-predicts drag ~1.3-1.5x vs CFD
    rotor_tip_speed_ms: float = 110.0     # hover blade tip speed (BEMT figure-of-merit)
    rotor_solidity: float = 0.10          # blade area / disk area (BEMT)
    blade_cd0: float = 0.02               # blade profile drag coefficient (BEMT)
    airfoils: list[str] = field(default_factory=lambda: list(AIRFOIL_CANDIDATES))


@dataclass
class DesignVars:
    """A single candidate design the optimizer evaluates.

    span_m and aspect_ratio together fix planform area (area = span^2 / AR),
    which is more numerically stable to optimize than span + chord directly.
    """
    span_m: float
    aspect_ratio: float
    taper: float
    sweep_deg: float
    twist_deg: float
    rotor_radius_m: float
    airfoil: str

    @property
    def wing_area_m2(self) -> float:
        return self.span_m ** 2 / self.aspect_ratio

    @property
    def mean_chord_m(self) -> float:
        return self.wing_area_m2 / self.span_m
