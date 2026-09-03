"""Turn a `DesignVars` into an AeroSandbox `Airplane`.

Kept deliberately geometry-only: no fuselage body is modeled here (its drag
is added as a lumped term in aero.py), which keeps the trapezoidal-wing math
easy to verify by hand. See the area/chord derivation in `_trapezoid_chords`.
"""
from __future__ import annotations

import aerosandbox as asb
import aerosandbox.numpy as np

from .config import REAR_WING_X_LE_OVER_ROOT, DesignVars


def _trapezoid_chords(area_m2: float, span_m: float, taper: float) -> tuple[float, float]:
    """Root and tip chord of a trapezoidal wing.

    For a full-span wing: S = (b/2) * c_root * (1 + taper), with taper = c_tip/c_root.
    => c_root = 2S / (b * (1 + taper)).
    Hand check: S=0.4, b=2, taper=1 -> c_root = 0.8/(2*2)=0.2, c_tip=0.2 (rectangular, area 0.4). OK.
    """
    c_root = 2 * area_m2 / (span_m * (1 + taper))
    c_tip = c_root * taper
    return c_root, c_tip


def build_wing(name: str, area_m2: float, dv: DesignVars, x_le: float = 0.0,
               z_le: float = 0.0, material=None) -> asb.Wing:
    """One symmetric trapezoidal wing: sweep, washout, DIHEDRAL and INCIDENCE.

    Dihedral raises the tip by half_span*tan(gamma) and is the geometry AVL needs to
    return a real Clb -- until 2026-09-02 both sections sat at z = 0, so every lateral
    result this project has published was for a flat wing. Incidence is applied as a
    twist offset on BOTH sections (it rotates the whole surface relative to the body
    datum), so the tip's total twist stays incidence + washout.

    `material` (a MaterialSpec) gives each section the PRINTABLE trailing edge the CAD
    will actually build -- 0.80 mm of wall, which is 0.33% of the 242 mm root chord but
    0.77% of the 104 mm tip, so root and tip are genuinely different sections. Passing
    it is what keeps the polar and the solid one aeroplane: NeuralFoil is XFOIL-trained
    and XFOIL models a blunt trailing edge with a source panel (Drela, AIAA-89-2166), so
    the polar sees the base drag itself and nothing needs to add it separately.
    Measured 2026-09-03 at cruise CL 0.669: section cd +0.20% at the root, +0.75% at
    mid-span, +1.60% at the tip. (Hoerner's own h/c correlation predicts 2.3-4x more,
    but it was fitted at Re 1e6-6e6 with a turbulent trailing-edge boundary layer and
    this wing runs 1.4e5-3.3e5 -- outside it. The Hoerner band, 1.8-2.4 drag counts on
    the whole wing, is carried as the conservative upper bound, not as the number.)

    Leaving `material` None keeps the sharp catalogue section, i.e. an aeroplane that
    cannot be printed. Every call site passes it; `test_printability` holds that.
    """
    c_root, c_tip = _trapezoid_chords(area_m2, dv.span_m, dv.taper)
    half_span = dv.span_m / 2
    x_tip = x_le + half_span * np.tand(dv.sweep_deg)  # leading-edge sweep offset
    gamma = float(getattr(dv, "dihedral_deg", 0.0) or 0.0)
    z_tip = z_le + half_span * np.tand(gamma)
    inc = float(getattr(dv, "incidence_deg", 0.0) or 0.0)
    from .airfoils import resolve, with_printable_te
    if material is None:
        af_root = af_tip = resolve(dv.airfoil)
    else:
        af_root = with_printable_te(dv.airfoil, c_root, material)
        af_tip = with_printable_te(dv.airfoil, c_tip, material)
    return asb.Wing(
        name=name,
        symmetric=True,
        xsecs=[
            asb.WingXSec(xyz_le=[x_le, 0, z_le], chord=c_root, twist=inc,
                         airfoil=af_root),
            asb.WingXSec(xyz_le=[x_tip, half_span, z_tip], chord=c_tip,
                         twist=inc + dv.twist_deg, airfoil=af_tip),
        ],
    )


def panel_chords(dv: DesignVars, n_wings: int = 1):
    """Root/tip chord of ONE panel of this configuration.

    Five structural modules opened with `_trapezoid_chords(dv.wing_area_m2, ...)` -- the
    FULL planform -- and then loaded that section with half the aircraft's weight. On a
    monoplane that is right. On a tandem the area is split between two full-span panels,
    so each panel's root chord is half (130.4 mm against 260.9 on the reference design)
    and each carries half the lift: sizing one full-area wing under half the weight is a
    wing the aeroplane does not have, and it is non-conservative in every direction
    (measured in `structures`: safety factor 1.557 reported against a real 1.166, tip
    deflection 77.9 mm against 207.9, bending stiffness 5.3x too high).
    """
    n = max(1, int(n_wings or 1))
    return _trapezoid_chords(dv.wing_area_m2 / n, dv.span_m, dv.taper)


def panel_half_lift_N(mtow_kg: float, load_factor: float, n_wings: int = 1,
                      g: float = 9.81) -> float:
    """Lift on ONE SIDE of ONE panel: the aircraft's limit lift split evenly."""
    return load_factor * float(mtow_kg) * g / (2.0 * max(1, int(n_wings or 1)))


def wing_panels(dv: DesignVars, n_wings: int = 1) -> list:
    """[(area_m2, x_le_m), ...] for a configuration -- the planform, without AeroSandbox.

    `build_airplane` splits the area for a tandem; anything that needs the SHAPE rather
    than an `asb.Airplane` had to re-derive that split, and `propulsion._wing_wake_overlap`
    simply did not: it integrated the rotor wake against a single full-area wing at x = 0
    for BOTH configurations, so a monoplane and a tandem returned exactly the same hover
    download, 1.0301. The tandem's rear rotors sit over its rear wing; its real overlap is
    680.7 cm2 against the 171.7 that assumption gives, and the download is 1.1193.
    """
    if n_wings == 1:
        return [(dv.wing_area_m2, 0.0)]
    if n_wings == 2:
        half = dv.wing_area_m2 / 2
        c_root, _ = _trapezoid_chords(half, dv.span_m, dv.taper)
        return [(half, 0.0), (half, REAR_WING_X_LE_OVER_ROOT * c_root)]
    raise ValueError(f"n_wings must be 1 or 2, got {n_wings}")


def build_airplane(dv: DesignVars, n_wings: int = 1, material=None) -> asb.Airplane:
    """Assemble the lifting surfaces.

    n_wings == 1 : single main wing carrying the full planform area.
    n_wings == 2 : tandem — area split evenly, rear wing placed one fuselage
                   length aft (approximated as 2.5 * root chord).

    `material` flows to `build_wing` so the polar is computed on the PRINTABLE section
    (see there). Every one of this function's eleven call sites already holds an
    `inp` -- they all pass `inp.n_wings` -- so every one passes `inp.material` too;
    a site that quietly did not would be analysing a wing nobody can print.
    """
    if n_wings == 1:
        wings = [build_wing("Main", dv.wing_area_m2, dv, material=material)]
    elif n_wings == 2:
        half_area = dv.wing_area_m2 / 2
        c_root, _ = _trapezoid_chords(half_area, dv.span_m, dv.taper)
        wings = [
            build_wing("Front", half_area, dv, x_le=0.0, material=material),
            build_wing("Rear", half_area, dv,
                       x_le=REAR_WING_X_LE_OVER_ROOT * c_root, material=material),
        ]
    else:
        raise ValueError(f"n_wings must be 1 or 2, got {n_wings}")
    return asb.Airplane(name="tiltrotor", wings=wings)
