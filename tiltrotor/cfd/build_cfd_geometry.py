"""Build a clean watertight wing-body outer-mould-line solid for 3-D CFD.

Takes only the aerodynamic surfaces (fuselage + full wing + tail + tail boom +
root fairing) — no booms/motors/rotors/gear/spar/control-surface cuts — and
boolean-unions them into ONE watertight solid, exported as STEP (clean CAD
surfaces, best for boundary-layer meshing) and STL. Half-model on the symmetry
plane keeps the CFD cheap.

Usage: python cfd/build_cfd_geometry.py   ->  cfd/su2_cases/aircraft3d/{oml.step,oml.stl}
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))


def build(dv, inp, res, out_dir: Path) -> dict:
    import functools
    import operator
    import build123d as bd
    from tiltrotor import solid
    from tiltrotor.layout import compute_layout

    lay = compute_layout(dv, inp, res)
    fus = solid._fuselage(lay)
    wing = solid._wing(dv, dv.wing_area_m2, 0.0, spar_channel=False)  # solid wing (no channel)
    fair = solid._wing_root_fairings(dv, lay)
    tail = solid._tail(dv, inp, lay)
    tboom = solid._tail_boom(lay)
    raw = [p for p in (fus, wing, fair, tail, tboom) if p is not None]

    solids = []
    for p in raw:
        solids.extend(p.solids())
    oml = functools.reduce(operator.add, solids)          # boolean union -> watertight

    out_dir.mkdir(parents=True, exist_ok=True)
    step = out_dir / "oml.step"
    stl = out_dir / "oml.stl"
    bd.export_step(oml, str(step))
    bd.export_stl(oml, str(stl), tolerance=0.001, angular_tolerance=0.1)
    bb = oml.bounding_box()
    return {"step": str(step), "stl": str(stl),
            "n_solids_in": len(solids), "n_solids_out": len(oml.solids()),
            "bbox_mm": (round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1))}


if __name__ == "__main__":
    from tiltrotor.config import DesignVars, DesignInputs
    from tiltrotor.mission import evaluate
    import warnings
    warnings.filterwarnings("ignore")
    dv = DesignVars(1.499, 13.7, 0.40, 0.1, -3.4, 0.140, "sd7037")
    inp = DesignInputs()
    res = evaluate(dv, inp)
    info = build(dv, inp, res, ROOT / "cfd" / "su2_cases" / "aircraft3d")
    print(f"OML: {info['n_solids_in']} parts -> {info['n_solids_out']} solid(s), "
          f"bbox {info['bbox_mm']} mm")
    print(f"  {info['step']}")
    print(f"  {info['stl']}")
