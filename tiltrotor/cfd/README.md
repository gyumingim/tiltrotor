# CFD recipe — anchor the model to real CFD (~10 runs)

Input geometry: `outputs/tiltrotor.stl` (run `python generate.py` first).

## Flow conditions (this design)
- freestream V = 20.0 m/s, altitude 0 m
- rho = 1.2250 kg/m^3, mu = 1.789e-05 Pa*s
- reference area S_ref = 0.3600 m^2, MAC = 0.200 m
- Reynolds (MAC) = 2.738e+05, Mach = 0.059 (incompressible)
- cruise CL target = 0.641  (model total CD now = 0.0454)

## Option A — SimScale (browser, free tier, no install, easiest)
1. New project -> upload `outputs/tiltrotor.stl`.
2. Analysis: **Incompressible** (steady) with a **k-omega SST** turbulence model.
3. External flow: enclosure ~ 10 x body length; inlet V = 20.0 m/s, outlet 0 Pa.
4. Reference values: area 0.3600 m^2, length 0.200 m; run at a few alphas around
   the cruise CL (0.64) so you bracket it.
5. Read total drag coefficient CD at cruise CL -> that's `cfd_total_CD`.

## Option B — OpenFOAM (local, CPU only, free)
- Mesh: `surfaceFeatureExtract` + `snappyHexMesh` around the STL (refine near
  surfaces, 3-5 boundary layers).
- Solve: `simpleFoam` (steady incompressible RANS, kOmegaSST), U = (20.0 0 0).
- Post: `forceCoeffs` function object with magUInf=20.0, rhoInf=1.2250,
  Aref=0.3600, lRef=0.200 -> reads Cd directly.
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
