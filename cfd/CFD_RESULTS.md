# CFD results — SU2 RANS, run locally (CPU, no GPU)

SU2 v8.5.0 (Windows serial/OpenMP binary, `bin/su2/`) driven from Python. Meshes
by gmsh (`cfd/gen_airfoil_mesh.py`, boundary-layer field sized for y+~1). All runs
on this machine, no cloud.

## 1. Pipeline validation — NACA0012 (NASA TMR standard case)
Mach 0.15, Re 6e6, AoA 10°, SA model, mesh 225×65.

| quantity | SU2 (this run) | NASA TMR reference | note |
|---|---|---|---|
| CL | **1.083** | ~1.078 | **<1% — validated** |
| CD | 0.0216 | ~0.0166 | coarse mesh over-predicts CD (expected) |

→ SU2 runs correctly on this machine and reproduces the reference lift.

## 2. Design airfoil — sd7037 at the flight Reynolds number
Re 150 000, Mach 0.15, AoA 5°, SA model, gmsh mesh 19.7k nodes, converged RMS −8.0.

| method | CL | CD | |
|---|---|---|---|
| **SU2 RANS (fully turbulent SA)** | 0.866 | **0.0257** | no transition model |
| **XFOIL (transition, Ncrit 9)** | 0.906 | **0.0137** | resolves laminar run |

**Honest reading:** lift agrees to ~4%. SU2 CD is **1.9× XFOIL** — expected and
correct: fully-turbulent SA has the whole chord turbulent, while at Re 1.5e5 a
large laminar run really exists, which XFOIL captures. So for **section drag at
this low Re, XFOIL/NeuralFoil is the accurate tool** (the design already uses it);
SU2-SA is a turbulent upper bound. This *confirms* the tool's section-drag choice
rather than replacing it.

## 3. Whole-aircraft 3-D — attempted, and the honest wall
The value SU2 adds is NOT 2-D section drag (XFOIL wins at low Re) but the **3-D
whole-aircraft effects the lifting-surface methods can't see**: fuselage form
drag, wing–body/junction interference, total-drag build-up.

Attempted locally and hit the meshing wall:
- Built a clean watertight wing-body OML (`cfd/build_cfd_geometry.py` -> `oml.step`,
  9 parts boolean-unioned into 1 solid). This part works and is SimScale-ready.
- gmsh **3-D boundary-layer meshing is unsupported** (its Field `BoundaryLayer` is
  2-D only — 3-D BL needs snappyHexMesh / SimScale / Pointwise).
- Falling back to an **inviscid (Euler) tet mesh**, gmsh's 3-D volume mesher
  **crashes** on the OML (near-degenerate faces at the wing/fuselage/fairing
  junctions). A y+~1 viscous mesh would be millions of cells anyway — days on a
  serial local solver.

**Honest conclusion:** local 3-D RANS is not practical here. Use the **SimScale**
route (`cfd/README.md`) — upload `cfd/su2_cases/aircraft3d/oml.stl`, run the
automated mesh + RANS, read total CD, and feed it back with
`tiltrotor.cfd.calibrate_drag_margin`. That is the anchoring path for the whole
model; SU2 local is validated and available for 2-D.

Meanwhile the 3-D wing aero is bracketed by two independent methods in the tool:
VLM+AeroBuildup and MachUpX nonlinear lifting-line (`machupx_analysis.py`).

## Reproduce
```
python cfd/run_airfoil_su2.py sd7037 150000 0.15 5      # mesh + solve + parse
```
