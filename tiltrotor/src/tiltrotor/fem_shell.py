"""Thin-walled COMPOSITE SHELL FEM of the wing via CalculiX (in Docker).

`fem3d.py` / `fsi.py` / `fsi_twoway.py` all model the wing as a SOLID block of PLA.
A solid block is wildly stiffer/stronger than the real printed wing (skin + a bit of
internal structure), so its tip deflection is small, its stress low and two-way FSI
barely moves — none of which is physically representative.

This module builds the structurally-honest idealization: the wing SKIN as a thin
PLA shell (a closed airfoil = torsion box) plus a carbon-fibre spar-cap reinforcement
near 30% chord, meshed with CalculiX SHELL elements (S6). A thin-walled wing is FAR
more flexible than the solid, so deflection / stress / (and, by extension, FSI and
buckling) become physically meaningful.

Geometry: rather than surface-mesh the full-resolution lofted solid (its ~200-point
airfoil creates ~800 tiny chordwise patches -> a needlessly huge mesh), we loft a
DECIMATED airfoil into a lightweight wing solid and 2-D (surface) mesh it — the skin
comes out as a clean shell of S6 triangles. This is the task's "simplified shell
wing" route; the outer mould line is the same airfoil/planform as `solid._wing`.

Layup / section (default skin_mm = 1.2):
  * SKIN  : single-material PLA, `*SHELL SECTION` thickness skin_mm.
  * SPAR  : a ±6 mm band at 30% chord (top & bottom skin) upgraded to a genuine
            `*SHELL SECTION, COMPOSITE` layup PLA(skin_mm/2) / CARBON(0.20) /
            PLA(skin_mm/2) — carbon E = 70 GPa. A carbon spar-CAP, not the real
            8 mm buried rod: caps sit on the skin (far from the neutral axis) so a
            faithful rod would over-stiffen if smeared onto the surface; this is a
            deliberately MODEST cap so the shell stays representatively flexible.

Load / BCs (same convention as `fem3d`): wing symmetric about y=0, ROOT = centre
plane = encastre; maneuver load n*W*g applied as a uniform +z `*CLOAD` summing to
n*W (directly comparable to fem3d's uniform body force of the same total).

Honest scope: thin-shell idealization, simplified spar (composite cap, not a
modeled rod), linear static, small-deflection; the real print also has infill +
ribs. Numbers are a physically-representative estimate, not certified.

Needs Docker + `calculix/ccx` image + `gmsh` + `build123d`; returns
`{"available": False, "reason": ...}` (never raises) if any are missing.
"""
from __future__ import annotations

import math
import tempfile
from pathlib import Path

import numpy as np

from . import fem3d

# --- materials (N-mm-t-s unit system, consistent with fem3d) ---
CARBON_E_MPA = 70000.0        # unidirectional CF spar cap, effective modulus
CARBON_NU = 0.30
CARBON_RHO_T_MM3 = 1.60e-9    # 1600 kg/m^3

# --- shell / spar geometry ---
SPAR_CHORD_FRAC = 0.30        # spar-cap chord station (matches solid._spar_channel_geom)
SPAR_HALF_BAND_MM = 6.0       # cap half-width in x about the 30%-chord line
CARBON_PLY_MM = 0.20          # carbon ply thickness inside the composite spar cap

# --- meshing ---
DECIM_PTS = 60                # airfoil points after decimation (chordwise patch count)
SIZE_MAX = 22.0
SIZE_MIN = 8.0
ELEMENT_ORDER = 2             # quadratic surface tris -> CalculiX S6 shells

_SHELL_TYPE = {3: "S3", 6: "S6", 4: "S4", 8: "S8R"}


def _decimated_coords(airfoil: str, n_pts: int = DECIM_PTS) -> np.ndarray:
    """Unit-chord (x, z) airfoil outline decimated to ~n_pts points (keeps the closed
    loop shape but drops the ~200-point density that would over-mesh the skin)."""
    from .airfoils import resolve
    coords = np.asarray(resolve(airfoil).coordinates, dtype=float)
    idx = np.unique(np.linspace(0, len(coords) - 1, n_pts).astype(int))
    return coords[idx]


def _section_face(coords: np.ndarray, chord_mm: float, y_mm: float, x_le_mm: float):
    """Planar airfoil face at spanwise station y (X-Z plane), from decimated coords."""
    import build123d as bd
    pts = [(float(x * chord_mm + x_le_mm), float(y_mm), float(z * chord_mm))
           for x, z in coords]
    return bd.make_face(bd.Polyline(*pts, close=True))


def _build_shell_wing(dv, n_pts: int = DECIM_PTS, n_wings: int = 1):
    """Lightweight lofted wing solid (decimated airfoil) mirrored about y=0.
    Returns (compound, c_root_mm, half_span_mm). Same OML as solid._wing."""
    import build123d as bd
    from .geometry import _trapezoid_chords
    MM = 1000.0
    # ONE PANEL (see geometry.panel_chords): a tandem's area is split between two
    # full-span wings, so a shell built on the full-area chord is not this aeroplane's.
    from .geometry import panel_chords
    c_root, c_tip = [c * MM for c in panel_chords(dv, n_wings)]
    half = dv.span_m / 2 * MM
    sweep_off = half * math.tan(math.radians(dv.sweep_deg))
    coords = _decimated_coords(dv.airfoil, n_pts)
    root = _section_face(coords, c_root, 0.0, 0.0)
    tip = _section_face(coords, c_tip, half, sweep_off)
    halfw = bd.loft([root, tip])
    other = bd.mirror(halfw, about=bd.Plane.XZ)
    return bd.Compound([halfw, other]), c_root, half


def _mesh_skin(wing, out_dir: Path, size_max=SIZE_MAX, size_min=SIZE_MIN,
               order=ELEMENT_ORDER) -> Path:
    """2-D (surface) mesh of the wing skin -> mesh.inp (CPS3/CPS6 tris)."""
    import build123d as bd
    import gmsh
    step = out_dir / "wing.step"
    bd.export_step(wing, str(step))
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add("wing_shell")
        gmsh.model.occ.importShapes(str(step))
        gmsh.model.occ.synchronize()
        surfs = [s[1] for s in gmsh.model.getEntities(2)]
        gmsh.model.addPhysicalGroup(2, surfs, name="SKIN")
        gmsh.option.setNumber("Mesh.MeshSizeMax", size_max)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size_min)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
        gmsh.option.setNumber("Mesh.ElementOrder", order)
        gmsh.model.mesh.generate(2)          # 2-D -> surface (shell) elements
        gmsh.write(str(out_dir / "mesh.inp"))
    finally:
        gmsh.finalize()
    return out_dir / "mesh.inp"


def _parse_mesh(mesh_inp: Path):
    """Read gmsh's .inp: nodes {id:(x,y,z)} and elements [(id,[node ids]), ...]
    (across all *ELEMENT blocks). Node ids match the element connectivity."""
    nodes: dict[int, tuple] = {}
    elems: list[tuple] = []
    mode = None
    for line in mesh_inp.read_text().splitlines():
        s = line.strip()
        if not s:
            continue
        u = s.upper()
        if u.startswith("*NODE"):
            mode = "N"; continue
        if u.startswith("*ELEMENT"):
            mode = "E"; continue
        if s.startswith("*"):
            mode = None; continue
        p = [q for q in s.split(",") if q.strip() != ""]
        if mode == "N" and len(p) >= 4:
            nodes[int(p[0])] = (float(p[1]), float(p[2]), float(p[3]))
        elif mode == "E" and len(p) >= 4:
            elems.append((int(p[0]), [int(q) for q in p[1:]]))
    return nodes, elems


def _classify(nodes: dict, elems: list, x_spar: float, half_band: float):
    """Split elements into (skin, spar) by corner-node-centroid x within +-half_band
    of the 30%-chord spar line (catches top AND bottom skin at that chord = the caps)."""
    skin, spar = [], []
    for eid, conn in elems:
        cx = sum(nodes[n][0] for n in conn[:3]) / 3.0    # corner-node centroid x
        (spar if abs(cx - x_spar) < half_band else skin).append((eid, conn))
    return skin, spar


def _elem_block(name: str, lst: list) -> str:
    if not lst:
        return ""
    etype = _SHELL_TYPE.get(len(lst[0][1]), "S6")
    out = [f"*ELEMENT, TYPE={etype}, ELSET={name}"]
    out += [f"{eid}," + ",".join(str(n) for n in conn) for eid, conn in lst]
    return "\n".join(out) + "\n"


def _node_block(nodes: dict) -> str:
    return "*NODE\n" + "".join(f"{nid},{x},{y},{z}\n" for nid, (x, y, z) in nodes.items())


def _materials() -> str:
    return (f"*MATERIAL, NAME=PLA\n*ELASTIC\n{fem3d.PLA_E_MPA},{fem3d.PLA_NU}\n"
            f"*DENSITY\n{fem3d.PLA_RHO_T_MM3}\n"
            f"*MATERIAL, NAME=CARBON\n*ELASTIC\n{CARBON_E_MPA},{CARBON_NU}\n"
            f"*DENSITY\n{CARBON_RHO_T_MM3}\n")


def _parse_case(dat: Path):
    """Tip deflection (max |uz| over the printed TIP set) + max von Mises (skin)."""
    disp, vm = [], []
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
                disp.append(float(p[3]))
            except ValueError:
                mode = None
        elif mode == "S" and len(p) >= 8:
            try:
                sx, sy, sz, sxy, sxz, syz = (float(x) for x in p[2:8])
                vm.append(fem3d.math_vm(sx, sy, sz, sxy, sxz, syz))
            except ValueError:
                mode = None
    tip = max((abs(d) for d in disp), default=0.0)
    return float(tip), float(max(vm) if vm else 0.0)


def _tip_mean_uz(dat: Path) -> float:
    """Mean |uz| over the printed TIP set (every displacement row in job.dat is a TIP
    node, since the *NODE PRINT is NSET=TIP). This averages the tip-section vertical
    displacement over the chord and both skins, filtering the local point-*CLOAD
    dimpling that makes the max sensor mesh-noisy — a cleaner GLOBAL-bending metric
    for the mesh-refinement / solution-verification study."""
    uz = []
    mode = None
    for line in dat.read_text().splitlines():
        low = line.lower()
        if "displacements" in low:
            mode = "U"; continue
        if "stresses" in low:
            mode = None; continue
        p = line.split()
        if mode == "U" and len(p) >= 4:
            try:
                uz.append(abs(float(p[3])))
            except ValueError:
                mode = None
    return float(sum(uz) / len(uz)) if uz else 0.0


def _run_case(work: Path, static_head: str, skin_mm: float, has_spar: bool,
              spar_composite: bool) -> tuple:
    """Rewrite job.inp with the requested shell sections, run ccx, parse (tip, vm)."""
    if not has_spar:
        spar_sec = ""
    elif spar_composite:
        ply = skin_mm / 2.0
        spar_sec = (f"*SHELL SECTION, ELSET=SPAR, COMPOSITE\n"
                    f"{ply},,PLA\n{CARBON_PLY_MM},,CARBON\n{ply},,PLA\n")
    else:                                     # spar band as plain PLA (skin-only case)
        spar_sec = f"*SHELL SECTION, ELSET=SPAR, MATERIAL=PLA\n{skin_mm}\n"
    job = (static_head
           + f"*SHELL SECTION, ELSET=SKIN, MATERIAL=PLA\n{skin_mm}\n"
           + spar_sec
           + "*STEP\n*STATIC\n*BOUNDARY\nROOT,1,6\n"
           + work.joinpath("_cload.txt").read_text()
           + "*NODE PRINT, NSET=TIP\nU\n*EL PRINT, ELSET=SKIN\nS\n*END STEP\n")
    (work / "job.inp").write_text(job, encoding="utf-8")
    fem3d._run_ccx(work)
    return _parse_case(work / "job.dat")


def wing_fem_shell(dv, inp, res, load_factor: float | None = None, skin_mm: float = 1.2,
                   size_max: float = SIZE_MAX, size_min: float = SIZE_MIN,
                   _primary_only: bool = False) -> dict:
    """Thin-walled composite-shell wing FEM (CalculiX S6 shells).

    Meshes the wing SKIN as shell elements, assigns a PLA skin + carbon spar-cap
    composite layup, applies the maneuver load n*W as a uniform +z `*CLOAD` (root
    encastred) and solves the static case. Returns the (flexible) shell tip
    deflection + max skin von Mises, the pure-PLA-skin variant (spar removed, for
    the spar's effect), and the SOLID-model baseline (`fem3d.wing_fem3d`, same
    total load) so the dict shows the shell deflects MUCH more than the solid.

    Returns `{"available": False, "reason": ...}` (never raises) if Docker / ccx /
    gmsh / build123d are unavailable.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        return {"available": False, "reason": "docker not found"}
    try:
        import gmsh          # noqa: F401
        import build123d     # noqa: F401
    except Exception as e:   # pragma: no cover - dependency probe
        return {"available": False, "reason": f"missing dependency: {type(e).__name__}: {e}"}

    try:
        work = Path(tempfile.mkdtemp(prefix="fem_shell_"))
        wing, c_root, half = _build_shell_wing(
            dv, n_wings=int(getattr(inp, "n_wings", 1) or 1))
        mesh_inp = _mesh_skin(wing, work, size_max=size_max, size_min=size_min)
        nodes, elems = _parse_mesh(mesh_inp)
        if len(nodes) < 50 or len(elems) < 50:
            return {"available": False, "reason": "degenerate skin mesh"}

        x_spar = SPAR_CHORD_FRAC * c_root
        skin_el, spar_el = _classify(nodes, elems, x_spar, SPAR_HALF_BAND_MM)
        has_spar = len(spar_el) > 0

        # root = centre plane (encastre), tip = outer 3 mm (deflection sensor)
        ids = np.array(list(nodes.keys()))
        yv = np.array([nodes[int(n)][1] for n in ids])
        yc = 0.5 * (yv.min() + yv.max())
        hf = yv.max() - yc
        root = ids[np.abs(yv - yc) < 3.0]
        tip = ids[np.abs(yv - yc) > hf - 3.0]
        if len(root) == 0 or len(tip) == 0:
            return {"available": False, "reason": "no root/tip nodes found"}

        # maneuver load n*W*g as a uniform +z nodal load (Sum = same total as fem3d)
        F_N = load_factor * res.mtow_kg * 9.81
        f_per = F_N / len(nodes)
        (work / "_cload.txt").write_text(
            "*CLOAD\n" + "".join(f"{nid},3,{f_per:.6g}\n" for nid in nodes),
            encoding="utf-8")

        static_head = (_node_block(nodes)
                       + _elem_block("SKIN", skin_el)
                       + _elem_block("SPAR", spar_el)
                       + fem3d._nset("ROOT", root) + fem3d._nset("TIP", tip)
                       + _materials())

        # PRIMARY: PLA skin + carbon-composite spar cap (the realistic composite shell)
        tip_defl, max_vm = _run_case(work, static_head, skin_mm, has_spar,
                                     spar_composite=True)
    except Exception as e:
        return {"available": False, "reason": f"{type(e).__name__}: {e}"}

    if not (math.isfinite(tip_defl) and tip_defl > 0):
        return {"available": False, "reason": f"non-physical shell tip deflection {tip_defl}"}

    # Fast path for the mesh-refinement / solution-verification study: only the primary
    # composite-shell tip deflection is needed, so skip the two secondary ccx solves.
    if _primary_only:
        return {
            "available": True,
            "load_factor": load_factor,
            "skin_mm": skin_mm,
            "size_max": size_max,
            "size_min": size_min,
            "tip_deflection_mm": tip_defl,
            "tip_mean_defl_mm": _tip_mean_uz(work / "job.dat"),
            "max_vm_MPa": max_vm,
            "n_nodes": len(nodes),
            "n_elements": len(elems),
            "n_spar_elements": len(spar_el),
            "element_type": _SHELL_TYPE.get(len(elems[0][1]), "S6"),
            "total_lift_N": F_N,
        }

    # SECONDARY 1: pure PLA skin (spar band demoted to PLA) — isolates the spar effect
    skin_only = None
    try:
        so_tip, so_vm = _run_case(work, static_head, skin_mm, has_spar,
                                  spar_composite=False)
        skin_only = {"tip_deflection_mm": so_tip, "max_vm_MPa": so_vm}
    except Exception as e:  # pragma: no cover
        skin_only = {"available": False, "reason": f"{type(e).__name__}: {e}"}

    # SECONDARY 2: SOLID-PLA baseline (fem3d) with the SAME total load, for comparison
    solid_baseline = None
    try:
        sol = fem3d.wing_fem3d(dv, inp, res, load_factor)
        solid_baseline = {"tip_deflection_mm": sol["tip_deflection_mm"],
                          "max_vm_MPa": sol["max_vm_MPa"],
                          "n_nodes": sol["n_nodes"],
                          "beam_tip_mm": sol.get("beam_tip_mm")}
    except Exception as e:  # pragma: no cover
        solid_baseline = {"available": False, "reason": f"{type(e).__name__}: {e}"}

    ply = skin_mm / 2.0
    layup = (f"PLA skin shell {skin_mm:g} mm (closed airfoil = torsion box); carbon "
             f"spar-cap at {SPAR_CHORD_FRAC*100:.0f}% chord over a +-{SPAR_HALF_BAND_MM:g} mm "
             f"band (top & bottom skin) as *SHELL SECTION, COMPOSITE "
             f"PLA({ply:g})/CARBON({CARBON_PLY_MM:g})/PLA({ply:g}) mm, carbon "
             f"E={CARBON_E_MPA/1000:.0f} GPa.")

    solid_tip = (solid_baseline or {}).get("tip_deflection_mm") \
        if isinstance(solid_baseline, dict) else None
    ratio = (tip_defl / solid_tip) if solid_tip else None

    return {
        "available": True,
        "load_factor": load_factor,
        "skin_mm": skin_mm,
        "layup": layup,
        # headline: realistic thin-walled composite shell
        "tip_deflection_mm": tip_defl,
        "max_vm_MPa": max_vm,
        "n_nodes": len(nodes),
        "n_elements": len(elems),
        "n_spar_elements": len(spar_el),
        "element_type": _SHELL_TYPE.get(len(elems[0][1]), "S6"),
        "total_lift_N": F_N,
        # spar effect + solid comparison
        "skin_only": skin_only,
        "solid_baseline": solid_baseline,
        "shell_over_solid_tip_ratio": ratio,
        "note": ("thin-shell idealization: PLA skin (torsion box) + a MODEST carbon "
                 "spar-cap composite (a surface cap, NOT the real 8 mm buried rod, "
                 "which near the neutral axis adds little bending stiffness). Linear "
                 "static, small-deflection, uniform +z *CLOAD (Sum=n*W, same total as "
                 "fem3d's body force); real print also has infill+ribs. The shell "
                 "deflects far more than the solid-PLA model (the realistic, "
                 "physically-meaningful result). Indicative, not certified."),
    }
