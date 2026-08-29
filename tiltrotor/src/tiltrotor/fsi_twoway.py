"""Two-way STATIC aeroelastic coupling of the wing (aero <-> structure).

`fsi.wing_fsi` is ONE-WAY: it applies a FIXED elliptic spanwise lift to the
CalculiX solid wing and reports the deflection. A real wing DEFORMS under that
load — it bends and (via section torsion + bending-on-a-swept-wing) changes its
LOCAL incidence — which CHANGES the spanwise lift, which changes the load, ...
This module closes that loop: it iterates aero -> structure -> aero until the
deflected wing shape is self-consistent (a fixed point), and reports how far the
flexible (aeroelastic) equilibrium sits from the rigid one — the wash-out and
load-redistribution the one-way tool ignores.

Method (fixed-point, under-relaxed):
  0. RIGID load = elliptic spanwise lift (∫ = n·W), the SAME load as `wing_fsi`
     -> CalculiX solve -> read tip deflection + per-station elastic twist.
  k. Update each spanwise station's lift with its new local incidence,
        L_i = L_i^elliptic - q·a0·c_i·dy_i·theta_elastic_i ,
     where theta_elastic_i is the LOCAL elastic wash-out (section torsion
     (z_TE - z_LE)/c PLUS bending-slope·tan(sweep)) extracted from the CalculiX
     nodal displacements (leading- vs trailing-edge z of the top skin, and the
     spanwise bending slope). Re-trim so Σ L_i = n·W (the aircraft still holds
     n·W — only the DISTRIBUTION shifts), under-relax, re-solve. Repeat until the
     tip deflection changes < tol (or max_iter).

The wash-out UNLOADS the tip, moves the lift resultant root-ward, shortens the
bending arm and LOWERS the tip deflection versus the rigid elliptic case. That
difference (rigid vs flexible tip deflection, and the load redistribution) is
the headline this returns.

The mesh is built ONCE; only the `*CLOAD` block is rewritten and ccx re-run each
iteration (no re-meshing).

Honest scope:
  * STATIC aeroelasticity only — no inertia, no unsteady aero, no flutter.
  * Strip / VLM-incidence model: L_i ∝ c_i·alpha_eff_i, section a0 = 2π, the
    maneuver dynamic pressure q is tied to the load (q = n·W/(S·CL_maneuver)).
    Because Σ is re-trimmed to n·W every iteration, only the SHAPE of the
    redistribution matters, not the absolute q.
  * SOLID PLA (one material), small-deflection linear FEM — same limits as
    fsi/fem3d (stiffer than the real infill-shell + carbon-spar wing), so the
    aeroelastic shift here is a LOWER bound on the flexible one.
  * The elastic-twist extraction off a solid tet mesh (LE/TE z of the top skin)
    is NOISY; under-relaxation damps it. Numbers are indicative, not certified.

Returns {"available": False, "reason": ...} (never raises) if Docker / ccx /
gmsh / build123d are missing.
"""
from __future__ import annotations

import math

import numpy as np

from . import fem3d
from .fsi import _upper_skin_nodes

A0_SECTION = 2.0 * math.pi     # 2-D section lift-curve slope (per rad), thin airfoil
CL_MANEUVER = 1.0              # representative pull-up lift coefficient (sets q scale)


def _ell_share(a: float, b: float, s: float, F_total: float) -> float:
    """Exact elliptic lift ∫_a^b L0·sqrt(1-(y/s)^2) dy, with ∫_{-s}^{s} = F_total."""
    L0 = 2.0 * F_total / (math.pi * s)

    def prim(t: float) -> float:
        t = max(-1.0, min(1.0, t))
        return 0.5 * (t * math.sqrt(max(0.0, 1.0 - t * t)) + math.asin(t))

    return L0 * s * (prim(b / s) - prim(a / s))


def _station_geometry(ids, xyz, n_span_bins: int, F_total: float):
    """Partition the upper skin into `n_span_bins` spanwise bins. Per bin return
    its upper-skin node positions, leading/trailing-edge node ids (min/max x),
    chord & dy (mm), y-centre (mm from root) and the rigid elliptic lift share (N)."""
    y = xyz[:, 1]
    yc = 0.5 * (y.min() + y.max())          # centre plane = root (wing mirrored about y=0)
    s = float(y.max() - yc)                 # half-span (mm)
    up = _upper_skin_nodes(ids, xyz)        # positions into ids/xyz of the top-surface nodes
    y_up = y[up] - yc                       # -s .. +s

    edges = np.linspace(-s, s, n_span_bins + 1)
    stations = []
    for k in range(n_span_bins):
        a, b = float(edges[k]), float(edges[k + 1])
        m = (y_up >= a) & (y_up <= b) if k == n_span_bins - 1 else (y_up >= a) & (y_up < b)
        sel = up[m]
        if len(sel) < 2:
            continue
        xs = xyz[sel, 0]
        # sel holds POSITIONS into ids/xyz; the CalculiX .dat is keyed by NODE ID, so
        # store the real node IDs (ids[position]) for the LE/TE twist sensors — otherwise
        # the displacement lookup reads spatially-arbitrary nodes and the twist is garbage.
        le = int(ids[sel[int(np.argmin(xs))]])   # leading edge  (min x)
        te = int(ids[sel[int(np.argmax(xs))]])   # trailing edge (max x)
        stations.append({
            "sel": sel, "le": le, "te": te,
            "chord_mm": max(float(xs.max() - xs.min()), 1e-6),
            "dy_mm": float(b - a),
            "y_c": float(0.5 * (a + b)),
            "L_rigid": _ell_share(a, b, s, F_total),
        })
    tot = sum(st["L_rigid"] for st in stations)     # bins with no upper node lose a sliver
    if tot > 0:
        for st in stations:
            st["L_rigid"] *= F_total / tot
    return stations, s


def _cloads_from_stations(stations, ids, L_per_station, F_total: float) -> dict:
    """Spread each station's target lift equally over its upper-skin nodes -> +z
    nodal forces; renormalize so Σ = F_total (exact trim to n·W)."""
    cloads: dict[int, float] = {}
    for st, L in zip(stations, L_per_station):
        sel = st["sel"]
        if len(sel) == 0 or L <= 0.0:
            continue
        f = float(L) / len(sel)
        for i in sel:
            nid = int(ids[i])
            cloads[nid] = cloads.get(nid, 0.0) + f
    tot = sum(cloads.values())
    if tot > 0:
        sc = F_total / tot
        cloads = {n: v * sc for n, v in cloads.items()}
    return cloads


def _parse_dat(dat):
    """Parse a CalculiX .dat: node_id -> (ux,uy,uz) displacements, plus max von Mises."""
    disp: dict[int, tuple] = {}
    vms = []
    mode = None
    for line in dat.read_text().splitlines():
        low = line.lower()
        if "displacements" in low:
            mode = "U"; continue
        if "stresses" in low:
            mode = "S"; continue
        p = line.split()
        if mode == "U" and len(p) >= 4:
            try:
                disp[int(p[0])] = (float(p[1]), float(p[2]), float(p[3]))
            except ValueError:
                mode = None
        elif mode == "S" and len(p) >= 8:
            try:
                sx, sy, sz, sxy, sxz, syz = (float(x) for x in p[2:8])
                vms.append(fem3d.math_vm(sx, sy, sz, sxy, sxz, syz))
            except ValueError:
                mode = None
    return disp, (max(vms) if vms else 0.0)


def _elastic_twist(stations, disp, sweep_rad: float) -> np.ndarray:
    """Local wash-out per station (rad): section torsion (z_TE - z_LE)/chord PLUS
    bending-slope·tan(sweep). Positive = nose-down = wash-out (reduces incidence)."""
    for st in stations:
        uz_le = disp.get(st["le"], (0.0, 0.0, 0.0))[2]
        uz_te = disp.get(st["te"], (0.0, 0.0, 0.0))[2]
        st["_uz"] = 0.5 * (uz_le + uz_te)
        st["_torsion"] = (uz_te - uz_le) / st["chord_mm"]        # small-angle rad
    ys = np.array([st["y_c"] for st in stations])
    uz = np.array([st["_uz"] for st in stations])
    slope = np.gradient(uz, ys) if len(ys) > 1 else np.zeros_like(uz)  # d(uz)/dy
    tan_s = math.tan(sweep_rad)
    return np.array([st["_torsion"] + abs(sl) * tan_s
                     for st, sl in zip(stations, slope)])


def _solve(work, root, sense, cloads):
    """Rewrite job.inp with the given `*CLOAD` and re-run ccx (mesh unchanged)."""
    cblock = "*CLOAD\n" + "".join(
        f"{nid},3,{val:.6g}\n" for nid, val in sorted(cloads.items()))
    (work / "job.inp").write_text(
        "*INCLUDE, INPUT=mesh.inp\n"
        + fem3d._nset("ROOT", root) + fem3d._nset("SENSE", sense)
        + f"*MATERIAL, NAME=PLA\n*ELASTIC\n{fem3d.PLA_E_MPA},{fem3d.PLA_NU}\n"
        + f"*DENSITY\n{fem3d.PLA_RHO_T_MM3}\n"
        + "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n"
        + "*STEP\n*STATIC\n*BOUNDARY\nROOT,1,3\n"
        + cblock
        + "*NODE PRINT, NSET=SENSE\nU\n*EL PRINT, ELSET=EALL\nS\n*END STEP\n",
        encoding="utf-8")
    fem3d._run_ccx(work)


def wing_fsi_twoway(dv, inp, res, load_factor: float | None = None, max_iter: int = 5,
                    tol: float = 0.02, relax: float = 0.5,
                    n_span_bins: int = 16, size_max: float = 14.0) -> dict:
    """Two-way static aeroelastic fixed-point iteration of the wing.

    Iterates aero (elliptic lift corrected for elastic wash-out) <-> structure
    (CalculiX solid FEM) until the tip deflection converges. Reuses the mesh
    ONCE and only rewrites the `*CLOAD` per iteration. Keeps total lift = n·W
    every iteration (trim; only the distribution shifts).

    Returns the converged (flexible) vs rigid (iteration-0 elliptic, == the
    one-way `fsi.wing_fsi` load) tip deflection, the tip elastic twist, the
    iteration history and the spanwise load redistribution. Never raises;
    returns {"available": False, "reason": ...} if Docker/ccx/gmsh are missing.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        return {"available": False, "reason": "docker not found"}
    try:
        import gmsh          # noqa: F401
        import build123d     # noqa: F401
    except Exception as e:
        return {"available": False, "reason": f"missing dependency: {type(e).__name__}: {e}"}

    try:
        # reuse fem3d's mesh + root node set once (accel unused: we drive *CLOAD, not GRAV)
        work, ids, root, tip, _accel, V_mm3 = fem3d._prep(dv, inp, res, load_factor,
                                                          size_max=size_max)
        _ids2, xyz = fem3d._parse_nodes(work / "mesh.inp")
        F_total = float(load_factor * res.mtow_kg * 9.81)      # SAME total as wing_fsi

        stations, s_mm = _station_geometry(ids, xyz, n_span_bins, F_total)
        if len(stations) < 3:
            return {"available": False, "reason": "too few loadable spanwise stations"}

        # maneuver dynamic pressure tied to the load (avoids a stalled local alpha):
        # n·W = q·S·CL_maneuver  ->  q = n·W / (S·CL_maneuver)
        S_m2 = float(dv.wing_area_m2)
        q = F_total / (S_m2 * CL_MANEUVER) if S_m2 > 0 else 0.0
        sweep_rad = math.radians(float(getattr(dv, "sweep_deg", 0.0)))
        chord_m = np.array([st["chord_mm"] for st in stations]) / 1000.0
        dy_m = np.array([st["dy_mm"] for st in stations]) / 1000.0

        # sensor node set = LE/TE of every station + the tip plane (for tip deflection)
        sense = sorted(set([st["le"] for st in stations]
                           + [st["te"] for st in stations]
                           + [int(n) for n in tip]))
        tip_ids = [int(n) for n in tip]

        L_rigid = np.array([st["L_rigid"] for st in stations])
        L_cur = L_rigid.copy()

        tip_hist, vm_hist, theta_hist, applied_hist = [], [], [], []
        n_loaded, prev_tip, converged, n_iters = 0, None, False, 0

        for it in range(max_iter):
            cloads = _cloads_from_stations(stations, ids, L_cur, F_total)
            if not cloads:
                return {"available": False, "reason": "no loadable upper-skin nodes"}
            n_loaded = len(cloads)
            applied_hist.append(L_cur.copy())
            _solve(work, root, sense, cloads)
            disp, max_vm = _parse_dat(work / "job.dat")

            tip_defl = max((abs(disp.get(n, (0.0, 0.0, 0.0))[2]) for n in tip_ids),
                           default=0.0)
            theta = _elastic_twist(stations, disp, sweep_rad)
            tip_hist.append(float(tip_defl))
            vm_hist.append(float(max_vm))
            theta_hist.append(theta.copy())
            n_iters = it + 1

            if prev_tip is not None and prev_tip > 0 \
                    and abs(tip_defl - prev_tip) / prev_tip < tol:
                converged = True
                break
            prev_tip = tip_defl

            # aero update: wash-out unloads each station; re-trim so Σ = n·W
            washout_N = q * A0_SECTION * chord_m * dy_m * theta
            L_target = np.clip(L_rigid - washout_N, 0.0, None)
            ssum = float(L_target.sum())
            if ssum <= 0:
                break
            L_target *= F_total / ssum
            L_cur = relax * L_target + (1.0 - relax) * L_cur
    except Exception as e:
        return {"available": False, "reason": f"{type(e).__name__}: {e}"}

    rigid_tip = tip_hist[0]
    flex_tip = tip_hist[-1]
    theta_final = theta_hist[-1]
    L_final = applied_hist[-1]

    # tip elastic twist = wash-out at the outermost station
    tip_idx = int(np.argmax([abs(st["y_c"]) for st in stations]))
    tip_twist_deg = math.degrees(float(theta_final[tip_idx]))

    # spanwise load redistribution vs the rigid (elliptic) case
    pct_redist = 100.0 * 0.5 * float(np.abs(L_final - L_rigid).sum()) / F_total
    yc_abs = np.array([abs(st["y_c"]) for st in stations])
    cop_rigid = float((yc_abs * L_rigid).sum() / max(L_rigid.sum(), 1e-12))
    cop_flex = float((yc_abs * L_final).sum() / max(L_final.sum(), 1e-12))
    cop_shift_mm = cop_flex - cop_rigid                      # <0 => moved root-ward

    return {
        "available": True,
        "load_factor": load_factor,
        "total_lift_N": F_total,
        "n_nodes": len(ids),
        "n_stations": len(stations),
        "n_loaded_nodes": n_loaded,
        "n_iters": n_iters,
        "converged": bool(converged),
        "tol": tol, "relax": relax, "max_iter": max_iter,
        # headline: rigid (iter 0 = elliptic == one-way fsi.wing_fsi load) vs flexible
        "rigid_tip_deflection_mm": rigid_tip,
        "tip_deflection_mm": flex_tip,                       # converged / flexible
        "flex_over_rigid_tip_ratio": (flex_tip / rigid_tip) if rigid_tip else 0.0,
        "max_vm_MPa": vm_hist[-1],
        "rigid_max_vm_MPa": vm_hist[0],
        "tip_history_mm": [float(t) for t in tip_hist],
        "vm_history_MPa": [float(v) for v in vm_hist],
        # elastic wash-out
        "tip_elastic_twist_deg": tip_twist_deg,
        "elastic_twist_deg_per_station": [math.degrees(float(t)) for t in theta_final],
        "station_y_mm": [float(st["y_c"]) for st in stations],
        # load redistribution
        "pct_lift_redistributed": pct_redist,
        "cop_shift_mm": cop_shift_mm,
        "cop_shift_pct_semispan": (cop_shift_mm / s_mm * 100.0) if s_mm else 0.0,
        "wing_volume_mm3": V_mm3,
        "oneway_comparison": {
            "rigid_tip_deflection_mm": rigid_tip,
            "note": ("rigid = iteration 0 = elliptic spanwise lift (∫=n·W), the SAME "
                     "load as the one-way fsi.wing_fsi elliptic case, on this same mesh."),
        },
        "note": ("two-way STATIC aeroelastic fixed point: elliptic lift corrected each "
                 "iter for local elastic wash-out (section torsion + bending·tan(sweep)) "
                 "from the CalculiX displacements, re-trimmed to n·W, under-relaxed. "
                 "Solid-PLA small-deflection model (stiffer than infill+spar), so the "
                 "flexible shift is a lower bound; twist extraction off the tet skin is "
                 "noisy. No inertia/unsteady aero/flutter."),
    }
