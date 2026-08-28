"""What section thickness does each blade material need? — resolves a standing decision.

`STATUS.md` listed blade manufacture as an open user decision with the catalogue
propeller marked "structurally undetermined — one section-thickness measurement decides
it". This backs that number out instead of waiting for it.

The blade model carries ONE section thickness ratio, `blade_structure.BLADE_TC_RATIO`,
defaulted to 0.12. Root stress is 87% flap bending and 13% centrifugal, and bending goes
as 1/(fill*c*t^2), so thickness is by far the strongest lever available without changing
material. Sweeping it and bisecting the pass/fail boundary turns "undetermined" into a
threshold with units.

Run: .venv/Scripts/python.exe validation/blade_thickness_threshold.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import blade_structure as bs, mission
from tiltrotor.config import DesignInputs, DesignVars

DV = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")


def dynamics_at(material: str, tc: float) -> dict:
    """`blade_dynamics` with the section thickness ratio overridden."""
    base = bs.BLADE_TC_RATIO
    bs.BLADE_TC_RATIO = tc
    try:
        inp = DesignInputs(blade_material=material)
        return bs.blade_dynamics(DV, inp, mission.evaluate(DV, inp))
    finally:
        bs.BLADE_TC_RATIO = base


def threshold_tc(material: str, lo: float = 0.05, hi: float = 0.80,
                 n: int = 40) -> float | None:
    """Thinnest section that clears `blade_safe`, bisected. None if `hi` still fails.

    Monotone by construction: both stress terms fall with t (bending as 1/t^2, tension
    as 1/t), so the pass region is a single upper interval and bisection is valid here
    in a way it is not for, say, the delta-3 sweep.
    """
    if not dynamics_at(material, hi)["blade_safe"]:
        return None
    if dynamics_at(material, lo)["blade_safe"]:
        return lo
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        if dynamics_at(material, mid)["blade_safe"]:
            hi = mid
        else:
            lo = mid
    return hi


def main() -> int:
    print(f"blade thickness threshold — R {DV.rotor_radius_m:.4f} m, "
          f"default t/c {bs.BLADE_TC_RATIO}\n")
    for material in ("composite", "catalogue_prop", "printed_pla"):
        d12 = dynamics_at(material, 0.12)
        thr = threshold_tc(material)
        allow = d12["blade_allowable_MPa"]
        print(f"=== {material}  (allowable {allow:.0f} MPa)")
        print(f"    at t/c 0.12: stress {d12['combined_root_stress_MPa']:.2f} MPa"
              f"  MoS {d12['margin_of_safety']:+.3f}  safe {d12['blade_safe']}")
        if thr is None:
            print("    no thickness up to 80% clears it")
            continue
        dt = dynamics_at(material, thr)
        c_mm = dt["blade_chord_m"] * 1000.0
        t_mm = dt["blade_thickness_m"] * 1000.0
        print(f"    THRESHOLD t/c = {thr:.4f}  ({thr * 100:.2f}% of chord)")
        print(f"    at the model's root chord {c_mm:.2f} mm that is t = {t_mm:.3f} mm,")
        print(f"    i.e. c*t^2 >= {c_mm * t_mm ** 2:.0f} mm^3 at 0.15R")
    print("""
Reading it:

  composite       clears at 8% and below -- thickness is not a constraint on it.
  catalogue_prop  needs 12.41%. The model runs 12.00% and misses by 7.0% in c*t^2,
                  which is why it shows as structurally undetermined rather than as a
                  pass or a fail: the verdict sits inside the tolerance of an ASSUMED
                  number. The measurement that settles it is a caliper on one section:
                  chord and thickness at 0.15R, then c*t^2 against 204 mm^3.
  printed_pla     needs a 31% section. That is not an airfoil, so PLA is ruled out by
                  GEOMETRY and not only by allowable stress -- a stronger statement than
                  "it fails at the current thickness", and it does not depend on the
                  0.55 knockdown applied to the printed allowable.

Caveat worth carrying: the model uses one constant chord from solidity (23.67 mm) for
the whole blade, while a real propeller's root chord is narrower and its root section
much thicker. Both effects are first order and they act in opposite directions, so
c*t^2 measured on the real section is the criterion, not t/c read off a catalogue
drawing of a different chord.
""")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
