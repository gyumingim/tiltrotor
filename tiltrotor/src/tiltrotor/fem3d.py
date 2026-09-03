"""3-D finite-element structural analysis of the wing via CalculiX (in Docker).

fem.py cross-checks the beam with a 1-D FEM. This goes to a real 3-D solid FEM:
gmsh tet-meshes the actual wing solid (quadratic C3D10), CalculiX (ccx) solves the
static maneuver load (distributed body force sized to n*W*g, root encastred), and we
read the 3-D von Mises field + tip deflection. That is the structural fidelity step
the 1-D beam approximates.

Honest scope: the wing is modelled as SOLID PLA (one material), not the real
infill-shell + carbon-spar composite, so it is stiffer/stronger than the real wing —
a first 3-D FEM (the capability), with a multi-material composite 3-D model as the
next refinement. Needs Docker + `calculix/ccx` image and `gmsh`.
"""
from __future__ import annotations

import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

CCX_IMAGE = "calculix/ccx:latest"
PLA_E_MPA = 3500.0
PLA_NU = 0.35
PLA_RHO_T_MM3 = 1.24e-9        # 1240 kg/m^3 in tonne/mm^3 (N-mm-t-s unit system)


def _mesh_wing_inp(dv, inp, res, out_dir: Path, size_max=14.0):
    import build123d as bd
    import gmsh
    from . import solid
    # ONE PANEL: a tandem's area is split between two full-span wings, so meshing the
    # full-area planform models a wing this aeroplane does not have (see
    # geometry.panel_chords -- the same defect the beam/shell/composite modules had).
    _n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    wing = solid._wing(dv, dv.wing_area_m2 / _n_panels, 0.0, spar_channel=False,
                       mat=inp.material)
    step = out_dir / "wing.step"
    bd.export_step(wing, str(step))
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("wing")
    gmsh.model.occ.importShapes(str(step))
    gmsh.model.occ.synchronize()
    gmsh.model.addPhysicalGroup(3, [v[1] for v in gmsh.model.getEntities(3)], name="EALL")
    gmsh.option.setNumber("Mesh.MeshSizeMax", size_max)
    gmsh.option.setNumber("Mesh.MeshSizeMin", size_max / 3)
    gmsh.option.setNumber("Mesh.ElementOrder", 2)          # quadratic tets (C3D10)
    gmsh.model.mesh.generate(3)
    gmsh.write(str(out_dir / "mesh.inp"))
    # [2026-09-03 DEFECT FIX] The volume MUST come from the mesh, not from
    # `wing.volume`. `_prep` turns it into the body-force acceleration
    #     accel = F_N / (rho * V)
    # and CalculiX then applies rho * V_MESH * accel, so the total load is the intended
    # manoeuvre lift ONLY if V is the mesh's own volume. It was not: measured on the
    # reference wing, OCC reported 2174.70 cm3 against the tet mesh's 5092.72 -- a
    # factor of 2.34 -- so the wing was being pulled at 463.9 N where 198.1 N was
    # intended, **+134%**, and every 3-D FEM stress and deflection this module has ever
    # reported was inflated by that. (OCC's `Shape.volume` is simply not trustworthy on
    # these spline-section lofts: a loft of a CONSTANT section 1000 mm long, whose
    # volume is unambiguously area*length, comes back 24% low, and a mirrored Compound
    # appears to count one half. A `Box` reports exactly right.) The mesh volume also
    # agrees with a hand integral of the section areas to ~1%, which is what settles
    # which of the two is wrong.
    V_mm3 = _tet_mesh_volume_mm3(gmsh)
    gmsh.finalize()
    return V_mm3


def _tet_mesh_volume_mm3(gmsh) -> float:
    """Volume of the generated 3-D mesh, summed over its tetrahedra.

    Quadratic (C3D10) tets are integrated on their four CORNER nodes: gmsh writes the
    corners first in each element's node list, and a straight-sided quadratic tet has
    exactly its linear tet's volume. Curved mid-side nodes would make this a slight
    under-estimate; gmsh does not curve them at these settings.
    """
    import numpy as np
    tags, coords, _ = gmsh.model.mesh.getNodes()
    xyz = {int(t): coords[3 * i:3 * i + 3] for i, t in enumerate(tags)}
    total = 0.0
    for etype, _etags, enodes in zip(*gmsh.model.mesh.getElements(dim=3)):
        n_per = {4: 4, 11: 10}.get(int(etype))      # TET4, TET10
        if n_per is None:
            continue
        for row in np.array(enodes).reshape(-1, n_per):
            a, b, c, d = (xyz[int(n)] for n in row[:4])
            total += abs(np.dot(np.subtract(b, a),
                                np.cross(np.subtract(c, a),
                                         np.subtract(d, a)))) / 6.0
    if total <= 0:
        raise RuntimeError("meshed wing has no volume — cannot set the body force")
    return float(total)


def _parse_nodes(mesh_inp: Path):
    """Read the *NODE block (id -> x,y,z) straight from the .inp (IDs guaranteed to
    match the element block, unlike gmsh's in-memory tags after export)."""
    ids, xyz = [], []
    in_node = False
    for line in mesh_inp.read_text().splitlines():
        s = line.strip()
        if s.upper().startswith("*NODE"):
            in_node = True
            continue
        if s.startswith("*"):
            in_node = False
            continue
        if in_node and s:
            p = s.split(",")
            if len(p) >= 4:
                ids.append(int(p[0]))
                xyz.append([float(p[1]), float(p[2]), float(p[3])])
    return np.array(ids), np.array(xyz)


def _nset(name, ids):
    lines = [f"*NSET, NSET={name}"]
    for i in range(0, len(ids), 8):
        lines.append(",".join(str(int(x)) for x in ids[i:i + 8]))
    return "\n".join(lines) + "\n"


def _parse_results(dat: Path):
    txt = dat.read_text()
    disp, vm = [], []
    mode = None
    for line in txt.splitlines():
        low = line.lower()
        if "displacements" in low:
            mode = "U"; continue
        if "stresses" in low:
            mode = "S"; continue
        p = line.split()
        if mode == "U" and len(p) >= 4:
            try:
                disp.append([float(p[1]), float(p[2]), float(p[3])])
            except ValueError:
                mode = None
        elif mode == "S" and len(p) >= 8:
            try:
                sx, sy, sz, sxy, sxz, syz = (float(x) for x in p[2:8])
                vm.append(math_vm(sx, sy, sz, sxy, sxz, syz))
            except ValueError:
                mode = None
    disp = np.array(disp) if disp else np.zeros((1, 3))
    return {"tip_deflection_mm": float(np.abs(disp[:, 2]).max()),
            "max_vm_MPa": float(max(vm)) if vm else 0.0}


def math_vm(sx, sy, sz, sxy, sxz, syz):
    return ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2
            + 6 * (sxy ** 2 + sxz ** 2 + syz ** 2)) ** 0.5 / 2 ** 0.5


def _prep(dv, inp, res, load_factor: float, size_max: float = 14.0):
    """Shared mesh + boundary conditions + body-force magnitude for the wing FEM.
    The wing is symmetric about y=0 -> ROOT = the centre plane (attaches to the
    fuselage), TIPS = the two ends. (Fixing an end instead leaves a rigid mode.)"""
    work = Path(tempfile.mkdtemp(prefix="fem3d_"))
    V_mm3 = _mesh_wing_inp(dv, inp, res, work, size_max=size_max)
    ids, xyz = _parse_nodes(work / "mesh.inp")
    ymin, ymax = xyz[:, 1].min(), xyz[:, 1].max()
    yc = 0.5 * (ymin + ymax)
    half = ymax - yc
    root = ids[np.abs(xyz[:, 1] - yc) < 3.0]
    tip = ids[np.abs(xyz[:, 1] - yc) > half - 3.0]
    # distributed body force whose TOTAL equals the maneuver lift n*W*g:
    # F = rho * V * accel  ->  accel = n*W*9.81 / (rho * V)   (N-mm-t-s)
    F_N = load_factor * res.mtow_kg * 9.81
    accel = F_N / (PLA_RHO_T_MM3 * V_mm3)                    # mm/s^2
    return work, ids, root, tip, accel, V_mm3


def _run_ccx(work: Path):
    import shutil
    docker = shutil.which("docker") or shutil.which("docker.exe") or "docker"
    vol = str(work).replace("\\", "/")                       # docker wants forward slashes
    subprocess.run([docker, "run", "--rm", "-v", f"{vol}:/data", CCX_IMAGE, "ccx", "job"],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def wing_fem3d(dv, inp, res, load_factor: float | None = None) -> dict:
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    work, ids, root, tip, accel, V_mm3 = _prep(dv, inp, res, load_factor)
    job = work / "job.inp"
    job.write_text(
        "*INCLUDE, INPUT=mesh.inp\n"
        + _nset("ROOT", root) + _nset("TIP", tip)
        + f"*MATERIAL, NAME=PLA\n*ELASTIC\n{PLA_E_MPA},{PLA_NU}\n*DENSITY\n{PLA_RHO_T_MM3}\n"
        + "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n"
        + "*STEP\n*STATIC\n*BOUNDARY\nROOT,1,3\n"
        + f"*DLOAD\nEALL,GRAV,{accel:.6g},0,0,1\n"
        + "*NODE PRINT, NSET=TIP\nU\n*EL PRINT, ELSET=EALL\nS\n*END STEP\n",
        encoding="utf-8")

    _run_ccx(work)
    r = _parse_results(work / "job.dat")

    from .fem import fem_beam
    beam = fem_beam(dv, inp, res, load_factor)
    r.update(n_nodes=len(ids), wing_volume_mm3=V_mm3, load_factor=load_factor,
             beam_tip_mm=beam.tip_deflection_mm, note="solid-PLA 3-D FEM (stiffer than infill+spar)")
    return r


def _parse_buckling(dat: Path):
    """CalculiX *BUCKLE writes 'B U C K L I N G   F A C T O R' then a table of
    (mode, eigenvalue). The eigenvalue is the multiplier on the applied load at
    which the structure buckles."""
    txt = dat.read_text()
    factors, grab = [], False
    for line in txt.splitlines():
        squashed = "".join(line.lower().split())        # CalculiX spaces out header letters
        if "bucklingfactor" in squashed:
            grab = True
            continue
        if grab:
            p = line.split()
            if len(p) >= 2:
                try:
                    factors.append(float(p[1]))
                except ValueError:
                    if factors:                          # numbers ended -> table done
                        break
    return factors


def wing_buckling(dv, inp, res, load_factor: float | None = None, n_modes: int = 4) -> dict:
    """Linear buckling (eigenvalue) analysis of the wing under the maneuver load — the
    thin-walled failure mode a stress-only check misses. Returns the critical buckling
    load factors (multipliers on the n-g reference load); lambda_crit > 1.5 (ultimate)
    means buckling-safe at ultimate load."""
    # buckling FACTORS are insensitive to mesh density -> a coarser mesh keeps the
    # eigenvalue solve tractable (the static run keeps the fine mesh for stress).
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    work, ids, root, tip, accel, V_mm3 = _prep(dv, inp, res, load_factor, size_max=24.0)
    job = work / "job.inp"
    job.write_text(
        "*INCLUDE, INPUT=mesh.inp\n"
        + _nset("ROOT", root) + _nset("TIP", tip)
        + f"*MATERIAL, NAME=PLA\n*ELASTIC\n{PLA_E_MPA},{PLA_NU}\n*DENSITY\n{PLA_RHO_T_MM3}\n"
        + "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n"
        + f"*STEP\n*BUCKLE\n{n_modes}\n*BOUNDARY\nROOT,1,3\n"
        + f"*DLOAD\nEALL,GRAV,{accel:.6g},0,0,1\n*END STEP\n",
        encoding="utf-8")
    _run_ccx(work)
    factors = _parse_buckling(work / "job.dat")
    # critical = smallest POSITIVE eigenvalue (the applied-load buckling factor);
    # CalculiX can also return negative eigenvalues = buckling under REVERSED load, which
    # must not be mistaken for a low positive margin.
    crit = min((f for f in factors if f > 0), default=0.0)
    return {
        "buckling_factors": factors,
        "critical_factor": crit,                             # x the n-g load
        "load_factor": load_factor,
        "ultimate_margin": crit / 1.5 if crit else 0.0,      # >1 => safe at 1.5x ultimate
        "buckling_safe": crit > 1.5,
        "n_nodes": len(ids),
        "note": "solid-section model: buckling is a thin-wall mode, so a solid wing is "
                "trivially safe; the real infill+skin structure needs a shell model.",
    }
