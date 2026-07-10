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

## Where SU2 genuinely adds value
Not 2-D section drag (XFOIL wins at low Re) but **3-D whole-aircraft effects the
lifting-surface methods can't see**: fuselage form drag, wing–body/junction
interference, and total-drag build-up. That is the 3-D RANS target — gated by 3-D
boundary-layer meshing (the hard part). For production 3-D, either invest in the
mesh or use the SimScale recipe in `cfd/README.md` and feed the result back with
`tiltrotor.cfd.calibrate_drag_margin`.

## Reproduce
```
python cfd/run_airfoil_su2.py sd7037 150000 0.15 5      # mesh + solve + parse
```
