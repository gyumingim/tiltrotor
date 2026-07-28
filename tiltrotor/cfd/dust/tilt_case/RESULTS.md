# DUST cross-check of the conversion-corridor model (rotor + tilting wing)

**Date:** 2026-07-19 · **Solver:** DUST 0.8.2-b (Docker image `dust:0.8.2b`) ·
**Model:** mid-fidelity VPM / lifting-line + vortex-lattice, standalone prescribed motion.

Purpose: give the PIRT ●●● *conversion-corridor* gap an independent mid-fidelity
number for (a) the rotor-on-wing **lift interference** across nacelle tilt and
(b) the hover **download**, to compare against `conversion_corridor` and
`download_model` in `src/tiltrotor/`.

---

## Geometry modelled (single-rotor + half-wing simplification)

| Item | Value |
|---|---|
| Wing (half, y = 0…1.0 m) | span 2.0 m full, taper 0.7, root chord 0.26 m, tip 0.182 m, **NACA4412** |
| Wing element | `el_type = v` (vortex-lattice, camber built analytically — no C81 on the wing) |
| Wing incidence | 4° geometric twist (both sections) |
| Wing half-area used for C_L | S = 0.221 m² |
| Rotor | R = 0.28 m, 2 blades, solidity 0.10 → blade chord 0.044 m |
| Rotor element | `el_type = l` (lifting-line), section table **naca0012.c81** (shipped w/ robin) |
| Blade | 0.05 m root cutout, linear twist 12°→2°, fixed collective 8° (Pitch dof) |
| Rotor speed | 392.9 rad/s (tip speed 110 m/s) |
| Rotor hub | 0.36 m **ahead** of wing LE, 0.35 m outboard: origin (−0.36, +0.35, 0) |
| Tilt | rotation about +y, `Ry(β)`, thrust axis = local z = (sinβ, 0, cosβ); β = 90° − nacelle tilt |
| Time | dt = 6.5e-4 s (≈14.6°/step), tend = 0.052 s (≈3.25 rotor revs), 81 results |
| Loads | `integral_loads`, global frame, **averaged over the last revolution** (res 56–80) |

**Simplifications (documented):** ONE rotor + a HALF-wing instead of the quad's 4
rotors + full wing (the task-approved cheap layout); the half-wing has a bare root
(no symmetry plane → a spurious root vortex slightly lowers C_L, same in every case
so it cancels in the tilt-to-tilt *ratios*); coarse mesh (wing 6×16, blade 10 LL
elements); ~3 revs settling; rigid blade (no flap/lag hinge — correct for a
fixed-pitch UAV proprotor). The rotor-blade **naca0012.c81** table stands in for the
real proprotor airfoil — an accepted approximation for this cross-check.

---

## DUST results (converged, last-rev average)

Baseline **wing-alone** (rotor removed, 20 m/s, 4°): Fz = 28.14 N → **C_L = 0.520**
(the interference-free reference used for the retention ratios below).

| Case | Nacelle tilt | u_inf | Wing Fz (N) | Wing C_L | Rotor axial thrust (N) | Notes |
|---|---|---|---|---|---|---|
| 1 airplane | 0° (β=90°) | 20 m/s +x | **+26.65** | **0.492** | **7.89** (Fx, +x) | clean, well converged |
| 2 mid | 45° (β=45°) | 12 m/s +x | **+4.21** | **0.216** | ~0.7 axial, **24.8 in-plane** | rotor edgewise **pathology** (see caveats) |
| 3 hover | 90° (β=0°) | 2 m/s +x | **−1.54** (download) | — | **36.40** (Fz, +z) | clean, well converged |

Case 1/3 rotors run in near-**axial** flow and behave sensibly (thrust rises as
forward speed drops: 7.9 N @20 m/s → 36.4 N @hover). Case 2's rotor, in strongly
**edgewise/tilted** flow, returns almost no net axial thrust and a large in-plane
"drag" force (24.8 N, mostly perpendicular to the shaft) — the rigid, coarse,
short-settled lifting-line rotor is outside its reliable envelope there.

---

## Cross-check 1 — rotor-on-wing LIFT interference vs the corridor CL_max knockdown

The corridor model degrades **CL_max** by `(1 − k·sin b)` with `k = f_immersed·0.5
= 0.0415·0.5 = 0.0208`. DUST measures the **operating** lift retention at fixed AoA,
`C_L(tilt)/C_L(wing-alone)`:

| Nacelle tilt | Model lift-retention `(1−k·sin b)` | Model CL_max_eff | DUST lift retention `C_L/0.520` | DUST wing C_L | Δ |
|---|---|---|---|---|---|
| 0° (airplane) | 1.000 | 1.299 | **0.947** | 0.492 | model −0%, **DUST −5.3%** |
| 45° (mid) | 0.985 | 1.280 | **0.416** ⚠ | 0.216 ⚠ | model −1.5%, **DUST −58%** ⚠ |
| 90° (hover) | 0.979 | 1.272 | n/a (wing in download, C_L≈0) | −0.006 | — |

**Reading:** the two quantities are *not* identical — the model reduces the wing's
**stall ceiling** (CL_max) while DUST reduces the **operating lift** at a set
incidence via rotor-induced downwash — but the cross-check message is clear and
**one-directional: the corridor model UNDER-counts rotor-on-wing interference.**
Even in the trustworthy airplane case the wing loses ~5% of its lift to the
propwash/rotor wake, where the model (sin 0 = 0) assumes exactly zero. At mid-tilt
DUST shows a large lift collapse (wing at ~40% of clean lift), directionally
consistent with the tilted rotor wake washing the wing and cutting its effective
AoA — the physical worry that sets the corridor's LOW edge — **but its magnitude is
low-confidence** (⚠) because of the case-2 rotor pathology above.

Mitigating context: the corridor model only *asks* the wing to carry
`W·(1−sin b)` (29% of weight at 45°, 0% at hover), so a low operating C_L there is
not itself unsafe; the model's small CL_max term is about stall margin, not the
operating lift. The honest conclusion is that a lift-**loss** term (induced-AoA, not
just a CL_max knockdown) belongs in the mid-tilt corridor physics and is currently
absent.

## Cross-check 2 — hover DOWNLOAD

| Source | Download D/T | Basis |
|---|---|---|
| **DUST case 3 (net wing Fz / thrust)** | **4.2 %** | −1.54 N / 36.4 N |
| **DUST (rotor-induced, removing the 0.28 N clean freestream lift)** | **5.0 %** | −1.82 N / 36.4 N |
| tool `download_model.hover_download` (quad layout) | 1.87 % | direct 1.20 % + fountain 0.67 % |
| tool single-rotor projection at (−0.36, +0.35) | ~0 % (unreliable) | disk footprint clears the wing planform; the custom-rotors path returns `s_wing=0` |
| task-cited reference-design figure | ~2.5 % | quad geometry |

**Reading:** DUST puts single-rotor download at **~4–5 % of thrust — same order as,
but ~2× above, the tool's quad estimate (1.9 %).** The key finding is *why the
tool's geometric projection reads ~0 for this rotor:* the hub sits 0.36 m ahead of
the LE, so the disk's **vertical** projection barely overlaps the wing planform and
the projection model (`D/T = CD·S_overlap/S_disk`) sees almost nothing. DUST, which
convects and spreads the actual wake, shows that **~4–5 %T of download still lands
on the wing LE even without vertical disk/wing overlap** — i.e. the projection model
**under-predicts download for a rotor mounted just ahead of the wing** because it
ignores wake contraction/skew. The absolute level (well under the 10–15 % clean-wing
literature band, which is for *wing-under-rotor* tiltrotors like the XV-15) is
consistent with our fore-mounted rotor washing only the wing's leading edge.

---

## Honest caveats

1. **Case-2 rotor pathology (biggest one).** In edgewise/tilted flow the rigid,
   coarse (14.6°/step), ~3-rev lifting-line rotor gives ~0 net axial thrust and a
   ~25 N in-plane force — non-physical. Its wake, and therefore the case-2 **wing**
   number, is qualitative only (direction trustworthy, magnitude not). Cases 1 and 3
   (near-axial rotor) are quantitatively trustworthy.
2. **C81 approximation.** The proprotor blade uses `naca0012.c81` (shipped with the
   robin example), not the true blade section. The wing itself uses the analytic
   NACA4412 camber (`el_type=v`) — no C81 there.
3. **Coarse wake / short settling.** ~3 rotor revolutions, coarse azimuth, no
   vortex stretching/diffusion (fmm/vortstretch/diffusion off for robustness at this
   small particle count). Loads are averaged over the last revolution; the averaging
   window (25 steps ≈ 1.02 rev) is not an exact integer revolution.
4. **Single-rotor + half-wing** replaces the quad + full wing; the bare wing root
   (no symmetry plane) sheds a spurious root vortex that lowers every C_L by a
   similar amount (cancels in tilt-to-tilt ratios, biases absolute C_L low).
5. **Different quantities compared.** Model = CL_max knockdown & lift-share; DUST =
   operating lift at fixed AoA. They agree in *direction* (interference lowers wing
   lift; download is single-digit-%T) but are not a units-identical comparison.
6. **Tool single-rotor download is unreliable** (`_wing_wake_overlap` custom-rotors
   path returned `s_wing = 0`); the quad value 1.87 % is used as the tool reference.

---

## How to reproduce

```
# tool-side model numbers (needs the repo venv / aerosandbox)
.venv/Scripts/python cfd/dust/tilt_case/tool_model_values.py

# each DUST case (Docker; MSYS_NO_PATHCONV=1 for the Git-Bash path):
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "//c/Users/a3162/Documents/GitHub/tiltrotor/cfd/dust/tilt_case":/work \
  -w /work/case1_airplane dust:0.8.2b bash /work/run_case.sh
#   ... likewise case2_mid, case3_hover, case0_wingalone
# For a long solve use the detached form (docker run -d ...) in run_case.sh's header.
```

Each case dir holds its `dust_pre.in / dust.in / dust_post.in / References.in /
wing.in / ll_blade.in / naca0012.c81`, the produced `Output/*.h5`, and
`Postpro/*loads*.dat`. `post_hist.in` in each dir dumps the per-step load history
(leading **time** column, then Fx Fy Fz Mx My Mz).
