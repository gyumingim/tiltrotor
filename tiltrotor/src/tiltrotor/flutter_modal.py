"""Modal flutter analysis grounded in the 3-D FEM.

This upgrades the typical-section flutter *concept* in ``aeroelasticity.py`` to a
modal p-k flutter solution whose uncoupled frequencies come from a REAL CalculiX
3-D modal analysis of the wing, driven by Theodorsen unsteady aerodynamics.

Pipeline
--------
``wing_modal()``  CalculiX ``*FREQUENCY`` (root encastred) on the solid wing ->
    natural frequencies + tip mode shapes -> the 1st bending & 1st torsion mode
    identified from the tip displacement pattern (heave-dominant vs twist-dominant).
``flutter_pk()``  2-DOF (bending + torsion) p-k flutter solution: Theodorsen's
    ``C(k)`` unsteady lift & moment, sweep airspeed V, iterate the reduced
    frequency ``k`` to self-consistency at each speed, and find the speed where a
    modal damping crosses zero.  Uses the CalculiX bending/torsion frequencies as
    the uncoupled modal frequencies; falls back to the analytical cantilever
    frequencies (``aeroelasticity.natural_frequencies``) when CalculiX is
    unavailable, flagged ``source="fallback"``.

References
----------
* Theodorsen, "General Theory of Aerodynamic Instability and the Mechanism of
  Flutter," NACA TR-496 (1935) -- the ``C(k)`` function and the unsteady lift &
  pitching-moment on a 2-D section in harmonic motion.
* Bisplinghoff, Ashley & Halfman, "Aeroelasticity" (Addison-Wesley, 1955),
  ch. 5-6 -- the typical-section flutter determinant and the p-k / V-g methods.
* Hodges & Pierce, "Introduction to Structural Dynamics and Aeroelasticity"
  (Cambridge, 2011), ch. 5 -- Theodorsen force coefficients used below.

Honest scope
------------
A 2-DOF STRIP-THEORY *modal* flutter analysis with rigid chordwise sections --
NOT a full aeroelastic FSI nor a doublet-lattice (DLM) 3-D flutter solve, and no
spanwise mode-shape weighting of the aero (the modal frequencies are 3-D, but the
aerodynamic operator is a single representative section).  The CalculiX model is
solid PLA (see ``fem3d.py``), stiffer than the real infill+carbon-spar wing, so
its frequencies are an upper-fidelity *estimate*, not the flight article.  Two
fidelity gains over ``aeroelasticity.py`` nonetheless: the frequencies come from a
genuine 3-D FEM, and the aerodynamics are unsteady (``C(k)``) instead of
quasi-steady (``C=1``).
"""
from __future__ import annotations

import math

import numpy as np

# ---------------------------------------------------------------------------
# Theodorsen's circulation function C(k) = F(k) + i G(k)
# ---------------------------------------------------------------------------

def theodorsen_C(k: float) -> complex:
    """Theodorsen's function C(k) = H1(2)(k) / (H1(2)(k) + i H0(2)(k)).

    H_n(2) are Hankel functions of the second kind (NACA TR-496).  Limits:
    C(0)=1 (quasi-steady) and C(inf)=1/2.  Below a small k the Hankel functions
    diverge, so we clamp to the quasi-steady value there.
    """
    if k < 1e-4:
        return 1.0 + 0.0j
    from scipy.special import hankel2
    H1 = hankel2(1, k)
    H0 = hankel2(0, k)
    return complex(H1 / (H1 + 1j * H0))


# ---------------------------------------------------------------------------
# 2-DOF typical-section aeroelastic operator (Theodorsen unsteady aero)
# ---------------------------------------------------------------------------

def _pk_state_matrix(V: float, Ck: complex, sp: dict, wh: float, wa: float) -> np.ndarray:
    """4x4 (complex) state matrix of the plunge/pitch section at airspeed V with
    Theodorsen function value ``Ck``.  States [h, alpha, h', alpha'] with h positive
    down and alpha nose-up, per unit span.

    The force coefficients are identical to the quasi-steady operator in
    ``aeroelasticity._flutter_state_matrix`` (verified there) EXCEPT the circulatory
    terms are multiplied by C(k): so setting Ck=1 reproduces that quasi-steady
    operator exactly, and Ck=C(k) makes it the unsteady p-k operator.
    """
    rho, b, a = sp["rho"], sp["b"], sp["a"]
    m, I_a, S_a = sp["m"], sp["I_a"], sp["S_a"]
    Kh = m * wh * wh
    Ka = I_a * wa * wa
    pr = math.pi * rho
    # lift  L (up+)  = a1 h'' + a2 a'' + a3 h' + a4 a' + a5 a   (circulatory -> *Ck)
    a1 = pr * b ** 2                                             # noncirculatory
    a2 = -pr * b ** 3 * a                                        # noncirculatory
    a3 = 2 * pr * V * b * Ck                                     # circulatory
    a4 = pr * V * b ** 2 + 2 * pr * V * b ** 2 * (0.5 - a) * Ck  # noncirc + circ
    a5 = 2 * pr * V ** 2 * b * Ck                               # circulatory
    # moment about EA  M (nose-up+) = c1 h'' + c2 a'' + c3 h' + c4 a' + c5 a
    c1 = pr * b ** 3 * a                                         # noncirculatory
    c2 = -pr * b ** 4 * (0.125 + a * a)                         # noncirculatory
    c3 = 2 * pr * V * b ** 2 * (a + 0.5) * Ck                    # circulatory
    c4 = -pr * V * b ** 3 * (0.5 - a) \
        + 2 * pr * V * b ** 3 * (a + 0.5) * (0.5 - a) * Ck       # noncirc + circ
    c5 = 2 * pr * V ** 2 * b ** 2 * (a + 0.5) * Ck               # circulatory
    M = np.array([[m + a1, S_a + a2], [S_a - c1, I_a - c2]], dtype=complex)
    C = np.array([[a3, a4], [-c3, -c4]], dtype=complex)
    K = np.array([[Kh, a5], [0.0, Ka - c5]], dtype=complex)
    Minv = np.linalg.inv(M)
    A = np.zeros((4, 4), dtype=complex)
    A[:2, 2:] = np.eye(2)
    A[2:, :2] = -Minv @ K
    A[2:, 2:] = -Minv @ C
    return A


def _pk_root(V: float, sp: dict, w0: float, maxit: int = 60, tol: float = 1e-6):
    """p-k iteration for the aeroelastic root that starts near frequency ``w0``.

    The p-k method assumes the aerodynamics are those of simple-harmonic motion at
    the (unknown) reduced frequency k = omega b / V, then lets the structural root
    p be complex (real part = damping rate).  We iterate: evaluate C(k), form the
    operator, take the positive-frequency eigenvalue closest to the current k, and
    update k from its imaginary part until self-consistent.
    Returns the complex root p (rad/s); p.real>0 means that mode is UNSTABLE.
    """
    b = sp["b"]
    k = max(w0 * b / V, 1e-4)
    p = None
    for _ in range(maxit):
        A = _pk_state_matrix(V, theodorsen_C(k), sp, sp["_wh"], sp["_wa"])
        eig = np.linalg.eigvals(A)
        pos = eig[eig.imag > 1e-8]                 # oscillatory roots, omega>0
        if pos.size == 0:
            return p
        target = k * V / b                         # current omega estimate
        p = pos[np.argmin(np.abs(pos.imag - target))]
        k_new = max(float(p.imag) * b / V, 1e-4)
        if abs(k_new - k) < tol * max(k, 1e-3):
            k = k_new
            break
        k = k_new
    return p


# ---------------------------------------------------------------------------
# Section properties (single source: aeroelasticity.py)
# ---------------------------------------------------------------------------

def _section_props(dv, inp, res) -> dict:
    """Semichord, mass/inertia per span, static unbalance and axis offsets, all
    reused from ``aeroelasticity.py`` so flutter shares one set of section data."""
    from . import aeroelasticity as ae
    p = ae._wing_props(dv, inp, res)                    # EI, GJ, c, L, rho, b, m_line, I_theta
    c, b = p["c"], p["b"]
    x_alpha = (ae.X_CG_SECTION - ae.X_EA) * c / b       # CG aft of EA, in semichords
    a = (ae.X_EA - 0.5) * 2                             # EA aft of midchord, in semichords
    S_a = p["m_line"] * x_alpha * b                     # static unbalance per span
    return {"rho": p["rho"], "b": b, "c": c, "m": p["m_line"], "I_a": p["I_theta"],
            "S_a": S_a, "a": a, "x_alpha": x_alpha}


# ---------------------------------------------------------------------------
# CalculiX *FREQUENCY modal analysis of the wing
# ---------------------------------------------------------------------------

def _parse_frequencies(dat_text: str) -> list[float]:
    """Read the cycles/s column of CalculiX's 'E I G E N V A L U E   O U T P U T'
    table (columns: mode, eigenvalue, rad/time, cycles/time, imag)."""
    lines = dat_text.splitlines()
    freqs: list[float] = []
    for i, l in enumerate(lines):
        u = l.upper()
        if "EIGENVALUE" in u and "FREQUENCY" in u:
            for l2 in lines[i + 1:]:
                pp = l2.split()
                if len(pp) >= 5:
                    try:
                        int(pp[0])
                        freqs.append(float(pp[3]))     # cycles/time = Hz
                    except ValueError:
                        if freqs:
                            break
                elif freqs:
                    break
            break
    return freqs


def _parse_tip_modes(dat_text: str) -> list[dict]:
    """Per-mode {node_id: (ux, uy, uz)} from the '*NODE PRINT, NSET=TIP' blocks
    (one 'displacements (vx,vy,vz) for set TIP' block per eigenmode)."""
    blocks: list[dict] = []
    cur = None
    for l in dat_text.splitlines():
        ls = l.strip().lower()
        if ls.startswith("displacements") and "set tip" in ls:
            cur = {}
            blocks.append(cur)
            continue
        if cur is not None:
            pp = l.split()
            if len(pp) == 4:
                try:
                    cur[int(pp[0])] = (float(pp[1]), float(pp[2]), float(pp[3]))
                except ValueError:
                    cur = None
            elif l.strip() == "":
                continue
            else:
                cur = None
    return blocks


def _classify_modes(blocks, tip_ids, id2x, id2y, twist_ratio=1.0):
    """Label each mode bending / torsion / edgewise from its TIP displacement.

    At a tip end-section we fit the vertical displacement across the chord,
    uz(x) = c0 + c1 (x - x_mid):
      * c0  -> rigid vertical 'heave' of the tip (bending signature),
      * c1  -> chordwise twist (nose-up/nose-down => torsion signature).
    The scale-invariant ratio twist/heave separates bending (~0) from torsion
    (>>1); an in-plane (edgewise) mode is caught by chordwise motion dominating
    the vertical.  Because the clamped-centre wing gives near-degenerate mode
    pairs whose amplitude can localise on one half, we evaluate BOTH tip ends and
    keep whichever carries more signal (the ratio classifies either twin the
    same).
    """
    ys = [id2y[i] for i in tip_ids if i in id2y]
    if not ys:
        return ["unknown"] * len(blocks)
    ymax, ymin = max(ys), min(ys)
    ends = [[i for i in tip_ids if i in id2y and abs(id2y[i] - y0) < 3.0]
            for y0 in (ymax, ymin)]
    kinds = []
    for blk in blocks:
        best = None
        for band in ends:
            if len(band) < 4:
                continue
            x = np.array([id2x[i] for i in band])
            uz = np.array([blk.get(i, (0.0, 0.0, 0.0))[2] for i in band])
            ux = np.array([blk.get(i, (0.0, 0.0, 0.0))[0] for i in band])
            A = np.vstack([np.ones_like(x), x - x.mean()]).T
            c0, c1 = np.linalg.lstsq(A, uz, rcond=None)[0]
            chord = float(x.max() - x.min()) or 1.0
            heave = abs(float(c0))
            twist = abs(float(c1)) * chord / 2.0
            vert = float(np.sqrt((uz ** 2).mean()))
            edg = float(np.sqrt((ux ** 2).mean()))
            if best is None or (vert + edg) > best[0]:
                best = (vert + edg, heave, twist, vert, edg)
        if best is None:
            kinds.append("unknown")
            continue
        _, heave, twist, vert, edg = best
        ratio = twist / (heave + 1e-30)
        if edg > vert:
            kinds.append("edgewise")
        elif ratio >= twist_ratio:
            kinds.append("torsion")
        else:
            kinds.append("bending")
    return kinds


def wing_modal(dv, inp, res, n_modes: int = 8, size_max: float = 24.0) -> dict:
    """CalculiX ``*FREQUENCY`` modal analysis of the wing (root/centre encastred).

    Returns the first ``n_modes`` natural frequencies (Hz), each mode's type, and
    the index of the first bending and first torsion mode.  A coarse mesh
    (``size_max`` ~ 24 mm, matching ``fem3d.wing_buckling``) keeps the eigen solve
    tractable.  Returns ``{"available": False, ...}`` and never raises if Docker /
    the ccx image / gmsh are missing or the solve fails.
    """
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        return {"available": False, "reason": "docker not found"}
    try:
        from .fem3d import (PLA_E_MPA, PLA_NU, PLA_RHO_T_MM3, _nset, _parse_nodes,
                            _prep, _run_ccx)
        work, ids, root, tip, _accel, _V = _prep(dv, inp, res, 1.0, size_max=size_max)
        job = work / "job.inp"
        job.write_text(
            "*INCLUDE, INPUT=mesh.inp\n"
            + _nset("ROOT", root) + _nset("TIP", tip)
            + f"*MATERIAL, NAME=PLA\n*ELASTIC\n{PLA_E_MPA},{PLA_NU}\n*DENSITY\n{PLA_RHO_T_MM3}\n"
            + "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n"
            + f"*STEP\n*FREQUENCY\n{int(n_modes)}\n*BOUNDARY\nROOT,1,3\n"
            + "*NODE PRINT, NSET=TIP\nU\n*END STEP\n",
            encoding="utf-8")
        _run_ccx(work)
        dat = (work / "job.dat").read_text()
    except Exception as e:                                  # noqa: BLE001 - report, don't crash
        return {"available": False, "reason": f"{type(e).__name__}: {e}"}

    freqs = _parse_frequencies(dat)
    blocks = _parse_tip_modes(dat)
    if not freqs or not blocks:
        return {"available": False, "reason": "no eigenfrequencies parsed from .dat"}

    allids, xyz = _parse_nodes(work / "mesh.inp")
    id2x = {int(i): float(xyz[k, 0]) for k, i in enumerate(allids)}
    id2y = {int(i): float(xyz[k, 1]) for k, i in enumerate(allids)}
    kinds = _classify_modes(blocks, [int(i) for i in tip], id2x, id2y)

    n = min(len(freqs), len(kinds))
    b_idx = next((i for i in range(n) if kinds[i] == "bending"), None)
    t_idx = next((i for i in range(n) if kinds[i] == "torsion"), None)
    out = {
        "available": True,
        "frequencies_Hz": [round(f, 4) for f in freqs[:n]],
        "mode_types": kinds[:n],
        "n_modes": n,
        "n_nodes": int(len(ids)),
        "size_max_mm": size_max,
        "complete": b_idx is not None and t_idx is not None,
    }
    if b_idx is not None:
        out["bending_mode"] = b_idx + 1
        out["f_bending_Hz"] = float(freqs[b_idx])
    if t_idx is not None:
        out["torsion_mode"] = t_idx + 1
        out["f_torsion_Hz"] = float(freqs[t_idx])
    if not out["complete"]:
        out["reason"] = ("bending and/or torsion mode not found in the first "
                         f"{n} modes (types={kinds[:n]}); raise n_modes")
    return out


# ---------------------------------------------------------------------------
# 2-DOF p-k flutter solution
# ---------------------------------------------------------------------------

def flutter_pk(dv, inp, res, modal: dict | None = None,
               v_max: float = 350.0, v_step: float = 1.0) -> dict:
    """2-DOF (bending + torsion) p-k flutter solution with Theodorsen aerodynamics.

    The uncoupled modal frequencies are the CalculiX 3-D bending & torsion
    frequencies from :func:`wing_modal` (computed here if ``modal`` is not passed
    in); if those are unavailable the analytical cantilever frequencies from
    ``aeroelasticity.natural_frequencies`` are used instead (``source="fallback"``).
    Sweeps airspeed, tracks each aeroelastic root with the p-k iteration, and
    reports the lowest speed at which a modal damping crosses zero (flutter), the
    flutter frequency, the margin vs the required clearance speed (1.15 * V_dive,
    FAR 23.629, as in ``aeroelasticity.aeroelastic_summary``), and the
    typical-section flutter speed for cross-check.
    """
    from . import aeroelasticity as ae
    sp = _section_props(dv, inp, res)

    source = "calculix"
    if modal is None:
        modal = wing_modal(dv, inp, res)
    if modal.get("available") and modal.get("complete"):
        f_h = float(modal["f_bending_Hz"])
        f_a = float(modal["f_torsion_Hz"])
    else:
        nf = ae.natural_frequencies(dv, inp, res)
        f_h, f_a = nf["f_bending_Hz"], nf["f_torsion_Hz"]
        source = "fallback"
    wh, wa = 2 * math.pi * f_h, 2 * math.pi * f_a
    sp["_wh"], sp["_wa"] = wh, wa

    # Required clearance speed (same rule as aeroelasticity.aeroelastic_summary).
    v_cruise = inp.mission.cruise_speed_ms
    v_dive = 1.4 * v_cruise
    v_req = 1.15 * v_dive

    v_flutter, f_flutter, crit_mode = float("inf"), 0.0, None
    prev: dict[str, tuple[float, float]] = {}
    for V in np.arange(5.0, v_max + 1e-9, v_step):
        for label, w0 in (("bending", wh), ("torsion", wa)):
            p = _pk_root(float(V), sp, w0)
            if p is None:
                continue
            g = float(p.real)
            if label in prev:
                Vp, gp = prev[label]
                if gp < 0.0 <= g:                          # damping crossed zero -> flutter
                    frac = -gp / (g - gp) if g != gp else 0.0
                    Vf = Vp + frac * (float(V) - Vp)
                    if Vf < v_flutter:
                        v_flutter, f_flutter, crit_mode = Vf, abs(float(p.imag)) / (2 * math.pi), label
            prev[label] = (float(V), g)
        if v_flutter < float("inf") and V > v_flutter + 3 * v_step:
            break

    ts = ae.flutter_speed(dv, inp, res)                    # typical-section cross-check
    return {
        "source": source,
        "f_bending_Hz": f_h,
        "f_torsion_Hz": f_a,
        "V_flutter_ms": v_flutter,
        "f_flutter_Hz": f_flutter,
        "flutter_mode": crit_mode,
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,
        "flutter_margin": v_flutter / v_req if v_req > 0 else float("inf"),
        "clear": bool(v_flutter >= v_req),
        "typical_section": {"V_flutter_ms": ts["V_flutter_ms"],
                            "f_flutter_Hz": ts["f_flutter_Hz"]},
        "x_alpha_semichords": sp["x_alpha"],
        "method": "2-DOF p-k modal flutter, Theodorsen C(k); rigid-chord strip theory",
    }


def flutter_summary(dv, inp, res, modal: dict | None = None) -> dict:
    """Convenience wrapper: modal analysis + p-k flutter in one dict."""
    if modal is None:
        modal = wing_modal(dv, inp, res)
    return {"modal": modal, "flutter": flutter_pk(dv, inp, res, modal=modal)}
