"""SHELL-based modal flutter — flutter on the REALISTIC thin-walled flexible wing.

``flutter_modal.py`` runs the modal p-k flutter on the SOLID-PLA wing (``fem3d``),
which is far stiffer *and* far heavier than the real printed wing.  ``fem_shell.py``
then showed the structurally-honest thin-walled composite shell (a PLA skin =
torsion box + a modest carbon spar-cap) is ~1.8x more *flexible* in bending than
that solid block.  This module runs a CalculiX ``*FREQUENCY`` modal analysis on the
SAME thin-walled shell mesh to get the realistic-stiffness bending/torsion
frequencies, then feeds them to :func:`flutter_modal.flutter_pk` to get the
flexible-wing flutter speed — and compares it against the solid-modal and
analytical baselines to answer: is wing flutter still comfortably cleared, or does
the realistic (flexible) wing make it marginal?

Two competing effects set the shell frequencies relative to the solid, and the net
sign is *measured here, not assumed*:

* the thin shell is MORE FLEXIBLE (lower EI/GJ) -> pushes frequencies DOWN;
* the thin shell is MUCH LIGHTER (thin skin vs a solid PLA block) -> pushes
  frequencies UP  (f ~ sqrt(stiffness / mass)).

Because a closed airfoil concentrates its skin far from the neutral axis, a
thin-walled wing keeps most of the solid's bending stiffness at a fraction of the
mass, so the mass drop can outweigh the stiffness drop and RAISE the frequencies.
Whichever way it lands, the flutter comparison below is grounded in the two real
CalculiX modal solves rather than a hand rule.

Honest scope
------------
The shell modal is a realistic-*stiffness* estimate but still uses solid-PLA
material props for the skin and only a MODEST carbon cap (exactly ``fem_shell``'s
primary layup), a ribless single-skin torsion box, linear small-deflection, and the
downstream aero is ``flutter_modal``'s 2-DOF rigid-chord strip-theory p-k with
Theodorsen ``C(k)`` — not a DLM/FSI 3-D flutter solve.  A ribless thin skin can also
show local panel (breathing) modes below the global bending mode; those are
filtered out by the same tip-displacement mode classifier ``flutter_modal`` uses.
Returns ``{"available": False, "reason": ...}`` (never raises) if Docker / the ccx
image / gmsh / build123d are unavailable or the eigen solve fails.
"""
from __future__ import annotations

import math
import tempfile
from pathlib import Path

import numpy as np

from . import fem3d, fem_shell, flutter_modal


def _shell_sections(skin_mm: float, has_spar: bool) -> str:
    """Same layup as ``fem_shell``'s PRIMARY case: PLA skin shell + (if the spar band
    exists) a composite PLA/CARBON/PLA spar cap at 30% chord.  Densities come from
    ``fem_shell._materials`` so the *FREQUENCY mass matrix is the real thin-wall mass."""
    sec = f"*SHELL SECTION, ELSET=SKIN, MATERIAL=PLA\n{skin_mm}\n"
    if has_spar:
        ply = skin_mm / 2.0
        sec += (f"*SHELL SECTION, ELSET=SPAR, COMPOSITE\n"
                f"{ply},,PLA\n{fem_shell.CARBON_PLY_MM},,CARBON\n{ply},,PLA\n")
    return sec


def wing_modal_shell(dv, inp, res, n_modes: int = 10, skin_mm: float = 1.2) -> dict:
    """CalculiX ``*FREQUENCY`` modal analysis of the THIN-WALLED composite-shell wing.

    Reuses ``fem_shell``'s decimated-airfoil skin mesh + shell/composite sections
    (root = centre plane encastred in all 6 shell DOF), runs a ``*FREQUENCY`` step
    for the first ``n_modes`` eigenmodes, parses the frequencies (Hz), and classifies
    the first bending & first torsion mode from the tip chordwise displacement pattern
    (``flutter_modal._classify_modes`` — heave-dominant vs twist-dominant).  If the
    classifier can't label both (e.g. local skin-panel modes crowd the spectrum), a
    documented frequency-ordering heuristic fills in (see ``classify_source``).

    Returns the frequencies + first bending/torsion Hz + node count.  Never raises;
    returns ``{"available": False, "reason": ...}`` if Docker / ccx / gmsh /
    build123d are missing or the solve/parse fails.
    """
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        return {"available": False, "reason": "docker not found"}
    try:
        import build123d  # noqa: F401
        import gmsh       # noqa: F401
    except Exception as e:  # pragma: no cover - dependency probe
        return {"available": False, "reason": f"missing dependency: {type(e).__name__}: {e}"}

    try:
        work = Path(tempfile.mkdtemp(prefix="flutter_shell_"))
        wing, c_root, half = fem_shell._build_shell_wing(
            dv, n_wings=int(getattr(inp, "n_wings", 1) or 1))
        mesh_inp = fem_shell._mesh_skin(wing, work)
        nodes, elems = fem_shell._parse_mesh(mesh_inp)
        if len(nodes) < 50 or len(elems) < 50:
            return {"available": False, "reason": "degenerate skin mesh"}

        x_spar = fem_shell.SPAR_CHORD_FRAC * c_root
        skin_el, spar_el = fem_shell._classify(nodes, elems, x_spar,
                                               fem_shell.SPAR_HALF_BAND_MM)
        has_spar = len(spar_el) > 0

        # root = centre plane (encastre all 6 shell DOF), tip = outer 3 mm (mode sensor)
        ids = np.array(list(nodes.keys()))
        yv = np.array([nodes[int(n)][1] for n in ids])
        yc = 0.5 * (yv.min() + yv.max())
        hf = yv.max() - yc
        root = ids[np.abs(yv - yc) < 3.0]
        tip = ids[np.abs(yv - yc) > hf - 3.0]
        if len(root) == 0 or len(tip) == 0:
            return {"available": False, "reason": "no root/tip nodes found"}

        deck = (fem_shell._node_block(nodes)
                + fem_shell._elem_block("SKIN", skin_el)
                + fem_shell._elem_block("SPAR", spar_el)
                + fem3d._nset("ROOT", root) + fem3d._nset("TIP", tip)
                + fem_shell._materials()
                + _shell_sections(skin_mm, has_spar)
                + f"*STEP\n*FREQUENCY\n{int(n_modes)}\n*BOUNDARY\nROOT,1,6\n"
                + "*NODE PRINT, NSET=TIP\nU\n*END STEP\n")
        (work / "job.inp").write_text(deck, encoding="utf-8")
        fem3d._run_ccx(work)
        dat = (work / "job.dat").read_text()
    except Exception as e:  # noqa: BLE001 - report, don't crash
        return {"available": False, "reason": f"{type(e).__name__}: {e}"}

    freqs = flutter_modal._parse_frequencies(dat)
    blocks = flutter_modal._parse_tip_modes(dat)
    if not freqs or not blocks:
        return {"available": False, "reason": "no eigenfrequencies parsed from .dat"}

    id2x = {int(n): float(nodes[int(n)][0]) for n in nodes}
    id2y = {int(n): float(nodes[int(n)][1]) for n in nodes}
    kinds = flutter_modal._classify_modes(blocks, [int(i) for i in tip], id2x, id2y)

    n = min(len(freqs), len(kinds))
    b_idx = next((i for i in range(n) if kinds[i] == "bending"), None)
    t_idx = next((i for i in range(n) if kinds[i] == "torsion"), None)
    classify_source = "tip-displacement classifier"

    # Documented fallback if the classifier misses one (local panel modes can crowd a
    # ribless thin skin): the lowest global mode of a cantilever wing is 1st bending,
    # and torsion sits well above it — take the lowest as bending, and the first mode
    # at >= 1.4x the bending frequency as torsion (a wing's f_t/f_b is typically >2).
    if b_idx is None and freqs:
        b_idx = 0
        classify_source = "frequency-ordering heuristic (lowest = 1st bending)"
    if t_idx is None and b_idx is not None and freqs:
        fb = freqs[b_idx]
        t_idx = next((i for i in range(n) if freqs[i] >= 1.4 * fb and i != b_idx), None)
        if t_idx is not None:
            classify_source = ("frequency-ordering heuristic (lowest = 1st bending, "
                               "first mode >=1.4x = 1st torsion)")

    out = {
        "available": True,
        "model": "thin-walled composite SHELL (S6), root/centre encastre 1-6",
        "frequencies_Hz": [round(f, 4) for f in freqs[:n]],
        "mode_types": kinds[:n],
        "n_modes": n,
        "n_nodes": int(len(nodes)),
        "n_elements": int(len(elems)),
        "n_spar_elements": int(len(spar_el)),
        "skin_mm": skin_mm,
        "classify_source": classify_source,
        "complete": b_idx is not None and t_idx is not None,
    }
    if b_idx is not None:
        out["bending_mode"] = b_idx + 1
        out["f_bending_Hz"] = float(freqs[b_idx])
    if t_idx is not None:
        out["torsion_mode"] = t_idx + 1
        out["f_torsion_Hz"] = float(freqs[t_idx])
    if not out["complete"]:
        out["reason"] = ("bending and/or torsion mode not identified in the first "
                         f"{n} modes (types={kinds[:n]}); raise n_modes")
    return out


def _verdict(flex_margin: float | None, clear: bool | None) -> str:
    if flex_margin is None:
        return "flexible-wing flutter speed unavailable (shell modal incomplete)"
    if not clear:
        return (f"MARGINAL/UNCLEARED: flexible-wing V_flutter is only "
                f"{flex_margin:.2f}x V_required (< 1.0) — flutter NOT cleared on the "
                f"realistic wing")
    if flex_margin < 1.15:
        return (f"MARGINAL: flexible-wing V_flutter clears V_required but by only "
                f"{flex_margin:.2f}x (< 1.15) — a thin clearance margin")
    return (f"CLEARED (comfortable): flexible-wing V_flutter is {flex_margin:.2f}x "
            f"V_required — wing flutter stays well clear even at realistic stiffness")


def flutter_flexible(dv, inp, res, n_modes: int = 10) -> dict:
    """Flexible-wing (SHELL modal) flutter vs the solid-modal / analytical baselines.

    Pipeline: :func:`wing_modal_shell` -> shell bending/torsion Hz ->
    :func:`flutter_modal.flutter_pk` (2-DOF Theodorsen p-k) = the FLEXIBLE-wing
    flutter speed.  For the baseline it runs the SOLID CalculiX modal
    (:func:`flutter_modal.wing_modal`) through the same ``flutter_pk``; if the solid
    modal is unavailable it falls back to ``flutter_pk``'s analytical-cantilever
    frequencies (``source="fallback"``).  Reports both frequency pairs, both flutter
    speeds, the frequency and flutter-speed ratios, margins vs V_required, and an
    honest verdict on whether the realistic flexible wing is still cleared.

    Returns ``{"available": False, ...}`` (never raises) if the shell modal is
    unavailable (no Docker/ccx/gmsh/build123d).
    """
    shell = wing_modal_shell(dv, inp, res, n_modes=n_modes)
    if not shell.get("available"):
        return {"available": False, "reason": shell.get("reason", "shell modal unavailable"),
                "shell_modal": shell}

    # SOLID modal baseline (fem3d solid-PLA wing) through the SAME p-k flutter solver.
    solid = flutter_modal.wing_modal(dv, inp, res)
    if solid.get("available") and solid.get("complete"):
        stiff_flutter = flutter_modal.flutter_pk(dv, inp, res, modal=solid)
        baseline = "solid-modal (CalculiX solid-PLA wing)"
    else:
        # analytical-cantilever fallback inside flutter_pk (source="fallback")
        stiff_flutter = flutter_modal.flutter_pk(dv, inp, res, modal=None)
        baseline = "analytical-cantilever fallback (solid modal unavailable)"

    # FLEXIBLE-wing flutter: feed the SHELL bending/torsion Hz to the p-k solver.
    flex_flutter = None
    if shell.get("complete"):
        modal_shell = {"available": True, "complete": True,
                       "f_bending_Hz": shell["f_bending_Hz"],
                       "f_torsion_Hz": shell["f_torsion_Hz"]}
        flex_flutter = flutter_modal.flutter_pk(dv, inp, res, modal=modal_shell)

    v_req = stiff_flutter["V_required_ms"]
    fb_shell = shell.get("f_bending_Hz")
    ft_shell = shell.get("f_torsion_Hz")
    fb_solid = stiff_flutter["f_bending_Hz"]
    ft_solid = stiff_flutter["f_torsion_Hz"]

    flex_V = flex_flutter["V_flutter_ms"] if flex_flutter else None
    solid_V = stiff_flutter["V_flutter_ms"]
    flex_margin = flex_flutter["flutter_margin"] if flex_flutter else None
    flex_clear = flex_flutter["clear"] if flex_flutter else None

    out = {
        "available": True,
        "baseline": baseline,
        # frequency comparison (the crux: does thinner+lighter go up or down?)
        "shell_f_bending_Hz": fb_shell,
        "shell_f_torsion_Hz": ft_shell,
        "solid_f_bending_Hz": fb_solid,
        "solid_f_torsion_Hz": ft_solid,
        "bending_freq_ratio_shell_over_solid": (fb_shell / fb_solid)
        if (fb_shell and fb_solid) else None,
        "torsion_freq_ratio_shell_over_solid": (ft_shell / ft_solid)
        if (ft_shell and ft_solid) else None,
        # flutter comparison
        "flexible_V_flutter_ms": flex_V,
        "solid_V_flutter_ms": solid_V,
        "flutter_speed_ratio_flex_over_solid": (flex_V / solid_V)
        if (flex_V and solid_V and math.isfinite(flex_V) and math.isfinite(solid_V)) else None,
        "V_required_ms": v_req,
        "V_cruise_ms": stiff_flutter["V_cruise_ms"],
        "V_dive_ms": stiff_flutter["V_dive_ms"],
        "flexible_flutter_margin": flex_margin,
        "solid_flutter_margin": stiff_flutter["flutter_margin"],
        "flexible_clear": flex_clear,
        "solid_clear": stiff_flutter["clear"],
        "flexible_flutter_mode": flex_flutter["flutter_mode"] if flex_flutter else None,
        "verdict": _verdict(flex_margin, flex_clear),
        "shell_modal": shell,
        "solid_modal": {k: solid.get(k) for k in
                        ("available", "complete", "frequencies_Hz", "mode_types",
                         "f_bending_Hz", "f_torsion_Hz")},
        "method": ("shell *FREQUENCY (realistic thin-wall stiffness+mass) -> "
                   "2-DOF Theodorsen p-k; vs solid-modal/analytical baseline"),
        "note": ("Frequencies are compared as-measured: the thin shell is more "
                 "flexible (lowers freq) but much lighter (raises freq); the net is "
                 "the CalculiX result, not a hand rule. Section mass/inertia and the "
                 "strip aero are identical between the two flutter runs (from "
                 "aeroelasticity._wing_props), so the flutter-speed difference is due "
                 "to the modal FREQUENCIES alone. Indicative, not certified."),
    }
    return out
