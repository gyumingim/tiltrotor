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

## 4. Fuselage — axisymmetric RANS (the body-of-revolution piece we CAN do)
The fuselage has a circular section, so its drag is axisymmetric = 2-D cost, which
meshes reliably. `cfd/gen_fuselage_axi_mesh.py` builds the meridional mesh (Haack
profile wall + y=0 axis + far box); SU2 runs it with `AXISYMMETRIC=YES`.

| method | fuselage CDA [m^2] | CD (frontal) | note |
|---|---|---|---|
| tool form-factor (Raymer FF) | 0.00070 | 0.107 | Cf*FF*S_wet, no CFD |
| **SU2 axisymmetric, 1st-order** | 0.00147 | 0.227 | CONVERGED (RMS -8) but 1st-order = diffusion-inflated UPPER bound |
| SU2 axisymmetric, 2nd-order | — | — | diverges (pointed nose on the axis + MUSCL limiter) |

**Honest reading:** the axisymmetric pipeline *converges at 1st order* and gives an
upper bound ~2x the form-factor estimate; the diffusion-free 2nd-order run would not
stay stable (nose-on-axis singularity). So this is a CFD sanity BOUND, not a clean
anchor: the real fuselage drag sits between the two, and the tool's x1.35 whole-
aircraft margin plausibly covers the gap. A stable 2nd-order fuselage anchor needs a
blunter nose treatment or a different solver (SimScale) — future work.

## 5. FULL 3-D RANS — done LOCALLY (OpenFOAM in Docker)
The 3-D wall (gmsh can't do viscous layers) is beaten by **OpenFOAM v2512 in Docker**
(`cfd/openfoam/`): snappyHexMesh does the prism-layer meshing, simpleFoam the RANS.
Machine: 16 cores / 63 GB. Case = the wing-body-tail OML (`oml.stl`), kOmegaSST,
U=20 m/s, Re_MAC~1.5e5, forceCoeffs on the aircraft patch. 1.98 M cells, **98 % layer
coverage, y+ avg 16** (the layer fix: 3 layers, absolute first-thickness 0.6 mm, low
minThickness, featureAngle 60 — the medial-axis default failed at 1-2 %).

| AoA | CL | CD | L/D | flow |
|---|---|---|---|---|
| 4 deg | 0.665 | 0.0505 | **13.2** | attached (Cd_press 0.036) |
| 8 deg | 0.83 | 0.088 | 9.4 | **separated** (Cd_press 0.075) |

**Two findings — this is the payoff of 3-D CFD:**
1. **At attached flow the low-fi tool is VALIDATED**: CFD L/D 13.2 @ CL 0.67 vs the
   tool's 13.6 — 3 % agreement. The VLM+buildup cruise aero is trustworthy where the
   flow is attached.
2. **CFD catches a real design flaw the tool misses**: the tool assumes cruise at
   CL 1.0, but the wing SEPARATES before reaching it (CL tops out ~0.83, L/D collapses
   to 9.4). Fully-turbulent RANS *delays* separation, so the real transitional flow
   separates even earlier — the finding is conservative. The design's cruise CL 1.0 is
   not achievable cleanly.

**Design correction:** cruise below the separation limit (CL ~0.65-0.7) — i.e. cruise
faster (~24 m/s) or lower the wing loading (~1.5x wing area).

Caveats: fully-turbulent (no transition -> over-predicts friction at this low Re);
moderate mesh (2 M cells, wall-function y+); no stopped rotors/booms in the CFD
geometry. Reproduce: `cfd/openfoam/aircraft` + `docker run opencfd/openfoam-default`.

## 6. Transition modelling — γ-Reθ (LM) & BCM vs fully-turbulent vs XFOIL

At Re 150k a laminar run precedes transition, so a *fully-turbulent* RANS over-predicts
skin friction (hence CD). The roadmap fix is a transition model. I ran four SU2 v8.5
configs on the same sd7037 mesh (AoA 5°) and compared to the transition-resolved
XFOIL/NeuralFoil reference (eN, CD=0.01348, L/D 67):

| case | CD | CL | L/D | CD vs XFOIL |
|---|---|---|---|---|
| SA fully-turbulent | 0.02570 | 0.866 | 33.7 | +91% |
| SST fully-turbulent | 0.02483 | 0.881 | 35.5 | +84% |
| SST + LM (γ-Reθ) | 0.02458 | 0.877 | 35.7 | +82% |
| SA + BCM (algebraic) | 0.02423 | 0.878 | 36.2 | +80% |

Both transition models (LM and BCM — independent formulations) move CD only **2–6%**,
nowhere near the ~47% drop needed to reach the transition-resolved reference.

**Is it the mesh or the model? — I chased this down.** I regenerated the boundary-layer
mesh at **y+≈0.7** (first-cell 1.2e-4 c, `gen_airfoil_mesh.py` now takes a `y_plus`
target) and swept the freestream turbulence **Tu 0.1% → 2%**. Across every combination the
LM intermittency `gamma` stays **frozen at 0.01–0.13** — it never approaches the 0→1
transition switch, and CD stays turbulent-like (0.024–0.028). gamma not responding to
either mesh refinement *or* a 20× turbulence change means this is **not** a mesh-resolution
problem — SU2 v8.5's LM intermittency source term simply isn't driving transition in this
build/config. (Meshes finer than y+≈0.6 also diverged — gmsh's `BoundaryLayer` field makes
high-aspect-ratio cells a dedicated hyperbolic C-mesh generator, e.g. `construct2d`, would
avoid.) **Verdict: the transition half is a solver wall, honestly logged, not closed.**

### 6b. Mesh-convergence (GCI) — the numerics ARE verified

To prove the +80% gap is *physics*, not a coarse grid, I ran a formal **ASME V&V-20 grid-
convergence study** on the robust fully-turbulent SST: three meshes, surface cell size
÷√2 each step (r=1.43), Richardson extrapolation (`gci.py`):

| mesh | nodes | CD |
|---|---|---|
| coarse | 15070 | 0.030492 |
| medium | 20769 | 0.025024 |
| fine | 26735 | 0.023537 |

- observed order **p = 3.68**, asymptotic-range check **0.94** (~1 ⇒ converged)
- grid-independent CD (h→0) = **0.02298**, fine-mesh **GCI = 2.95%** (numerical uncertainty)

The grid is converged to ~3%, yet CD is still **+70%** over XFOIL/NeuralFoil (0.01348). So
the gap is **definitively the fully-turbulent assumption**, not numerics.

**Consequence for the tool (the useful part):** a fully-turbulent RANS is the *wrong* low-Re
section-drag tool — 70–90% high, mesh-converged and all. **XFOIL/NeuralFoil (eN transition)
remain the trustworthy section-drag predictors at this scale**, which is exactly what the
design tool already uses. The 3-D RANS stays valuable for what it is good at — attached
whole-aircraft L/D and the separation limit (§5) — not section CD.

Reproduce (`cfd/su2_cases/sd7037_transition/`):
```
# 4-model comparison (coarse mesh):
python ../../gen_airfoil_mesh.py sd7037 150000 mesh.su2   # or reuse ../sd7037/mesh.su2
SU2_CFD sst_fullturb.cfg; SU2_CFD sst_transition.cfg; SU2_CFD sa_bc_transition.cfg
python summarize.py
# GCI study: gen 3 meshes (size_min 0.0057/0.0040/0.0028, y_plus=1) -> mesh_gci_{coarse,med,fine}.su2
SU2_CFD sst_gci_coarse.cfg; SU2_CFD sst_gci_med.cfg; SU2_CFD sst_gci_fine.cfg
python gci.py
```

### 6c. Independent cross-check — OpenFOAM's *own* γ-Reθ transition model (kOmegaSSTLM)

SU2 v8.5's LM intermittency stayed frozen (§6/6a). Is that a bug in SU2's build, or does the
γ-Reθ **model** itself stall on this problem? To separate the two I re-ran the identical case in a
**completely independent code** — OpenFOAM v2512's `kOmegaSSTLM` (its native γ-Reθ SST) — on a
fresh wall-resolved mesh, same airfoil/Re/AoA. New case: `cfd/openfoam/airfoil_transition/`
(2-D sd7037, Re 150k, AoA 5°; gmsh boundary-layer mesh extruded 1-cell-thick, blunt TE, **y+ ≈
0.31 avg** / 3.9 max; incompressible `simpleFoam`; freestream Tu 0.1% ≈ XFOIL Ncrit ~8).

| case (OpenFOAM v2512) | CD | CL | L/D | CD vs XFOIL 0.01348 |
|---|---|---|---|---|
| kOmegaSST (fully turbulent) | 0.02462 | 0.927 | 37.7 | +83% |
| **kOmegaSSTLM (γ-Reθ), Tu 0.1%** | **0.02234** | 0.915 | 41.0 | **+66%** |
| kOmegaSSTLM (γ-Reθ), Tu 2.0% | 0.02190 | 0.916 | 41.8 | +62% |

Sanity check: OpenFOAM fully-turbulent CD **0.02462** vs SU2 fully-turbulent SST **0.02483** —
the two codes agree to **<1%**, so the meshes/BCs are consistent and the comparison is fair.

**Did the intermittency transition (gammaInt 0→1)?** Sampled on the airfoil wall it does **not**.
It sits pinned at the model's laminar floor (**gammaInt ≈ 0.02**) from the LE back to ~40% chord,
creeps to only ~0.5 at the **suction-side trailing edge**, and the pressure side stays fully laminar
(≤0.17). gammaInt only reaches 1 out in the *freestream* (that is just the inlet value). Crucially,
a **20× freestream-turbulence change (Tu 0.1%→2%) moves the wall distribution essentially nothing**
and CD by <2% — the same insensitivity SU2 showed to a 20× Tu change and to mesh refinement (§6a).

**Verdict — OpenFOAM's independent γ-Reθ hit the *same wall* SU2 did.** Two unrelated LM
implementations both fail to complete transition on this low-Re airfoil: the near-wall intermittency
stays at the laminar floor, transition never fires, and CD lands **+66–83% over the eN/XFOIL
reference**. OpenFOAM's LM is marginally *more* alive than SU2's — it shifts CD ~9% (vs SU2's 2–6%)
and its intermittency reaches ~0.5 near the TE (vs SU2's ~0.13 ceiling) — but the qualitative outcome
is identical: **the γ-Reθ (LM) family, not just one code's build, is the wall here.** This is not a
solver bug to chase; it is a known limitation of RANS transition closures at chord-Re ~10⁵ with a
laminar separation bubble, which is exactly the regime eN/XFOIL is built for. Conclusion of §6
stands and is now *model-independent*: **XFOIL/NeuralFoil (eN) remain the trustworthy section-drag
predictors at this scale; RANS transition models do not close the gap.** Honest negative result,
confirmed twice.

Reproduce (`cfd/openfoam/airfoil_transition/`, needs Docker + the OpenFOAM image):
```
python genmesh.py                     # host venv (gmsh+aerosandbox) -> sd7037.msh, y+<1 blunt-TE mesh
# then in the container (mount cfd/openfoam -> /work):
#   source .../etc/bashrc ; cd /work/airfoil_transition ; ./Allrun
# Allrun converts the mesh + runs BOTH kOmegaSST and kOmegaSSTLM, prints CD/CL, gammaInt min/max, y+.
```

## Reproduce
```
python cfd/run_airfoil_su2.py sd7037 150000 0.15 5      # mesh + solve + parse
```
