"""Physical fuselage-group mass tests — run:
    .venv/Scripts/python.exe tests/test_weights.py

The pod + boom mass used to be a circular statistical fraction (0.12*MTOW). These
tests check the new PHYSICAL build-up: it is positive, responds to pod/boom geometry
(so it is derived, not constant), and cross-checks the legacy fraction to within the
non-optimum-factor band. Plain asserts, no pytest.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import (compute_layout, fuselage_dims_m, rotor_positions_m,
                              AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY)
from tiltrotor import weights as W

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _dims(dv, inp):
    v = (inp.mission.payload_kg / PAYLOAD_DENSITY + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN
    fL, fW, fH = fuselage_dims_m(v)
    rx = [x for x, _ in rotor_positions_m(dv, fW)]
    return fL, fW, fH, (max(rx) - min(rx)) + 0.10


def test_pod_and_boom_masses_positive():
    mat = DesignInputs().material
    fL, fW, fH, blen = _dims(DV, DesignInputs())
    assert W.printed_fuselage_mass_kg(fL, fW, fH, mat) > 0
    assert W.printed_boom_mass_kg(blen, 2, mat) > 0
    assert W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, mat) > 0


def test_group_responds_to_pod_size():
    """A bigger pod (more payload volume) must weigh more — proof it is geometry-
    derived, not a constant."""
    mat = DesignInputs().material
    small = DesignInputs()
    big = DesignInputs()
    big.mission.payload_kg = small.mission.payload_kg + 3.0    # more payload -> bigger pod
    g_small = W.fuselage_group_mass_kg(*_dims(DV, small)[:3], _dims(DV, small)[3], 2, mat)
    g_big = W.fuselage_group_mass_kg(*_dims(DV, big)[:3], _dims(DV, big)[3], 2, mat)
    assert g_big > g_small


def test_group_cross_checks_legacy_fraction():
    """Physical group mass should land within ~40% of the legacy 0.12*MTOW estimate —
    an independent-method agreement (the non-optimum factor is picked from structures
    basis, not fitted, so this is a genuine cross-check, not a tautology)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    fL, fW, fH, blen = _dims(DV, inp)
    grp = W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, inp.material)
    legacy = W.FUSELAGE_MASS_FRACTION * r.mtow_kg
    assert 0.6 * legacy < grp < 1.6 * legacy, f"grp={grp:.3f} legacy={legacy:.3f}"


def test_mtow_uses_physical_fuselage_and_stays_feasible():
    """The evaluated design uses the physical fuselage path and is feasible with a sane
    MTOW (the +/- shift from the fraction must not break the design)."""
    r = evaluate(DV, DesignInputs())
    assert r.feasible
    assert 2.0 < r.mtow_kg < 20.0


def test_mtow_fixed_term_no_circularity():
    """With a physical fuselage_kg, mtow_kg is a simple SUM (no 1/(1-f) closure)."""
    dv, inp = DV, DesignInputs()
    r = evaluate(dv, inp)
    fL, fW, fH, blen = _dims(dv, inp)
    fus = W.fuselage_group_mass_kg(fL, fW, fH, blen, 2, inp.material)
    m_phys = W.mtow_kg(dv, inp.mission.payload_kg, 0.5, 0.3, inp.material,
                       tail_kg=0.1, fuselage_kg=fus)
    m_manual = (inp.mission.payload_kg + 0.5 + W.wing_mass_kg(dv, inp.material) + 0.1
                + 0.3 + W.AVIONICS_MASS_KG + fus)
    assert abs(m_phys - m_manual) < 1e-9


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
