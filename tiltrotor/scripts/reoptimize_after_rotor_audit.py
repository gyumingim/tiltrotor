"""Re-optimise after the rotor-model audit — the old optimum was found under wrong physics.

Why this has to be re-run rather than patched:

The optimiser searched for a design when cruise propulsive efficiency was a CONSTANT
(0.70) and hover figure of merit came from a model with no stall. Both are now
measured against hardware, and both moved a lot:

  * cruise eta is no longer a constant — it is a strong function of thrust per rotor,
    because these rotors are hover-sized and cruise at a fifth of a matched
    propeller's thrust coefficient. Measured on this airframe: eta 0.716 at
    R = 0.12 m falling to 0.383 at R = 0.20 m.
  * hover FM fell from a lumped ~0.73 to a validated ~0.60.

That creates a trade the old optimiser could not see: a BIGGER rotor lowers hover
disk loading (good) but also lowers cruise thrust coefficient (bad), and the second
half simply did not exist before. An optimum found without it is not a stale number,
it is an answer to a different question.

The wing span is pinned at the user's 2.0 m. Everything else is searched.

Run: .venv/Scripts/python.exe scripts/reoptimize_after_rotor_audit.py [budget]
     budget = quick | normal | thorough   (default: normal)
"""
import json
import sys
import time

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from tiltrotor import optimize  # noqa: E402
from tiltrotor.config import Bounds, DesignInputs, TiltConfig  # noqa: E402

SPAN_M = 2.0          # user-fixed
SPAN_EPS = 0.005      # differential_evolution needs a non-degenerate interval


def pinned_span_bounds() -> Bounds:
    return Bounds(span_m=(SPAN_M - SPAN_EPS, SPAN_M + SPAN_EPS))


def run(label: str, inp: DesignInputs, budget: str) -> dict:
    t0 = time.perf_counter()
    opt = optimize.optimize(inp, budget=budget)
    dv, res, score = opt.design, opt.result, opt.score
    dt = time.perf_counter() - t0
    out = {
        "label": label, "seconds": round(dt, 1), "score": round(float(score), 5),
        "span_m": round(dv.span_m, 4), "aspect_ratio": round(dv.aspect_ratio, 3),
        "taper": round(dv.taper, 3), "sweep_deg": round(dv.sweep_deg, 2),
        "twist_deg": round(dv.twist_deg, 2),
        "rotor_radius_m": round(dv.rotor_radius_m, 4), "airfoil": dv.airfoil,
        "mtow_kg": round(res.mtow_kg, 3), "cruise_LD": round(res.cruise_LD, 2),
        "hover_power_W": round(res.hover_power_W, 1),
        "cruise_power_W": round(res.cruise_power_W, 1),
        "battery_kg": round(res.battery_kg, 3),
        "cruise_prop_eta": round(res.cruise_prop_eta, 4),
        "hover_FM": round(res.prop_info.get("hover_FM", 0.0), 4),
        "static_margin": round(res.static_margin, 4),
    }
    print(f"  {label:34s} R={out['rotor_radius_m']:.3f} AR={out['aspect_ratio']:.2f} "
          f"MTOW={out['mtow_kg']:.2f} L/D={out['cruise_LD']:.2f} "
          f"eta={out['cruise_prop_eta']:.3f} FM={out['hover_FM']:.3f} [{dt:.0f}s]")
    return out


def main() -> int:
    budget = sys.argv[1] if len(sys.argv) > 1 else "normal"
    bounds = pinned_span_bounds()
    print(f"Re-optimising with span pinned at {SPAN_M} m, budget={budget}\n")

    cases = [
        # The control: the physics the previous optimum was found under.
        ("OLD physics (control)",
         DesignInputs(bounds=bounds, model_cruise_prop=False,
                      model_component_drag=False)),
        # The corrected tool, on each cruise architecture.
        ("corrected, ALL4",
         DesignInputs(bounds=bounds, tilt=TiltConfig.ALL4)),
        ("corrected, FRONT2",
         DesignInputs(bounds=bounds, tilt=TiltConfig.FRONT2)),
        # And what the hub fairing is worth once the optimiser can respond to it.
        ("corrected, FRONT2, bare hubs",
         DesignInputs(bounds=bounds, tilt=TiltConfig.FRONT2, hub_faired=False)),
    ]
    results = [run(label, inp, budget) for label, inp in cases]

    out = ROOT / "outputs" / "reoptimise_after_rotor_audit.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nwritten: {out}")

    base = results[0]
    for r in results[1:]:
        print(f"\n{r['label']} vs the old-physics optimum:")
        print(f"  rotor radius {base['rotor_radius_m']:.3f} -> {r['rotor_radius_m']:.3f} m"
              f"  ({(r['rotor_radius_m'] / base['rotor_radius_m'] - 1) * 100:+.1f}%)")
        print(f"  aspect ratio {base['aspect_ratio']:.2f} -> {r['aspect_ratio']:.2f}")
        print(f"  MTOW         {base['mtow_kg']:.2f} -> {r['mtow_kg']:.2f} kg"
              f"  ({(r['mtow_kg'] / base['mtow_kg'] - 1) * 100:+.1f}%)")
    print("\nRead the rotor radius first: if the corrected optimum moved to a SMALLER")
    print("rotor, that is the cruise thrust-coefficient trade appearing for the first")
    print("time, and it is the concrete answer to what the audit changed about the design.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
