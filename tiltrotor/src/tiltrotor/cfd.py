"""CFD bridge: run real CFD on the exported geometry, then anchor the fast model.

We deliberately DON'T run 3-D RANS in the loop (hours/run). Instead the workflow
is: export the STL (generate.py) -> run a handful of CFD cases on it (SimScale in
a browser, or OpenFOAM on your CPU — no GPU needed) -> feed the measured drag
back with `calibrate_drag_margin` so the whole low-fidelity tool is anchored to
real CFD. That is the "~10 runs meaningfully improves it" payoff: you replace the
`drag_margin` fudge (1.35, a guess for how much VLM under-predicts drag) with a
CFD-measured value.

The in-session CFD we CAN run is 2-D: XFOIL (coupled panel + integral boundary
layer = real viscous CFD for the airfoil) via `verify.verify()`. 3-D CFD of the
whole aircraft is the external SimScale/OpenFOAM step (see `write_cfd_recipe`).
"""
from __future__ import annotations

from pathlib import Path

from .config import DesignInputs, DesignVars
from .mission import Result


def calibrate_drag_margin(cfd_total_CD: float, inp: DesignInputs, res: Result) -> dict:
    """Turn a CFD-measured total drag coefficient into the calibrated `drag_margin`.

    Our cruise CD already carries the current margin: CD_now = CL / (L/D). Strip the
    margin to get the raw VLM+buildup CD, then the value that makes the model match
    CFD is  margin_new = CFD_CD / CD_raw. Plug it into DesignInputs(drag_margin=...)
    and every downstream number (power, battery, MTOW) is now CFD-anchored."""
    cd_now = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else float("nan")
    cd_raw = cd_now / inp.drag_margin
    margin_new = cfd_total_CD / cd_raw if cd_raw > 0 else float("nan")
    return {
        "cfd_total_CD": cfd_total_CD,
        "model_CD_raw": cd_raw,
        "model_CD_current": cd_now,
        "drag_margin_current": inp.drag_margin,
        "drag_margin_calibrated": margin_new,
        "under_prediction_x": margin_new,     # how much the raw model under-predicts
        "hint": f"DesignInputs(drag_margin={margin_new:.3f}) 로 재실행하면 CFD 앵커링",
    }


def write_cfd_recipe(dv: DesignVars, inp: DesignInputs, res: Result,
                     outdir: str | Path = "cfd") -> Path:
    """Write a ready-to-run CFD recipe (README) for the exported STL: the exact
    SimScale (browser, free, no install) and OpenFOAM (local CPU) steps + flow
    conditions from this design, and how to feed the result back."""
    import aerosandbox as asb
    m = inp.mission
    atmo = asb.Atmosphere(altitude=m.altitude_m)
    rho, mu = float(atmo.density()), float(atmo.dynamic_viscosity())
    V, MAC = m.cruise_speed_ms, dv.mean_chord_m
    Re = rho * V * MAC / mu
    S = dv.wing_area_m2
    q = 0.5 * rho * V * V
    cd_now = res.cruise_CL / res.cruise_LD

    d = Path(outdir)
    d.mkdir(exist_ok=True)
    txt = f"""# CFD recipe — anchor the model to real CFD (~10 runs)

Input geometry: `outputs/tiltrotor.stl` (run `python generate.py` first).

## Flow conditions (this design)
- freestream V = {V:.1f} m/s, altitude {m.altitude_m:.0f} m
- rho = {rho:.4f} kg/m^3, mu = {mu:.3e} Pa*s
- reference area S_ref = {S:.4f} m^2, MAC = {MAC:.3f} m
- Reynolds (MAC) = {Re:.3e}, Mach = {V/float(atmo.speed_of_sound()):.3f} (incompressible)
- cruise CL target = {res.cruise_CL:.3f}  (model total CD now = {cd_now:.4f})

## Option A — SimScale (browser, free tier, no install, easiest)
1. New project -> upload `outputs/tiltrotor.stl`.
2. Analysis: **Incompressible** (steady) with a **k-omega SST** turbulence model.
3. External flow: enclosure ~ 10 x body length; inlet V = {V:.1f} m/s, outlet 0 Pa.
4. Reference values: area {S:.4f} m^2, length {MAC:.3f} m; run at a few alphas around
   the cruise CL ({res.cruise_CL:.2f}) so you bracket it.
5. Read total drag coefficient CD at cruise CL -> that's `cfd_total_CD`.

## Option B — OpenFOAM (local, CPU only, free)
- Mesh: `surfaceFeatureExtract` + `snappyHexMesh` around the STL (refine near
  surfaces, 3-5 boundary layers).
- Solve: `simpleFoam` (steady incompressible RANS, kOmegaSST), U = ({V:.1f} 0 0).
- Post: `forceCoeffs` function object with magUInf={V:.1f}, rhoInf={rho:.4f},
  Aref={S:.4f}, lRef={MAC:.3f} -> reads Cd directly.
- CFD adjoint SHAPE optimisation (SU2 `shape_optimization.py` / OpenFOAM
  `adjointOptimisationFoam`) uses the SAME geometry to *carve* min-drag shape.

## Feed the result back (the payoff)
```python
from tiltrotor.cfd import calibrate_drag_margin
from tiltrotor.config import DesignInputs
from tiltrotor.mission import evaluate
# ... your dv, inp, res ...
cal = calibrate_drag_margin(cfd_total_CD=0.045, inp=inp, res=res)   # <- your CFD CD
print(cal["drag_margin_calibrated"])          # e.g. 1.42
# re-run everything CFD-anchored:
inp2 = DesignInputs(drag_margin=cal["drag_margin_calibrated"])
```
Now `python generate.py` produces a CFD-anchored optimum.
"""
    p = d / "README.md"
    p.write_text(txt, encoding="utf-8")
    return p
