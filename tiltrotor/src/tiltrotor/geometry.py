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


def build_wing(name: str, area_m2: float, dv: DesignVars, x_le: float = 0.0) -> asb.Wing:
    """One symmetric trapezoidal wing. LE sweep and linear washout applied to the tip."""
    c_root, c_tip = _trapezoid_chords(area_m2, dv.span_m, dv.taper)
    half_span = dv.span_m / 2
    x_tip = x_le + half_span * np.tand(dv.sweep_deg)  # leading-edge sweep offset
    from .airfoils import resolve
    af = resolve(dv.airfoil)
    return asb.Wing(
        name=name,
        symmetric=True,
        xsecs=[
            asb.WingXSec(xyz_le=[x_le, 0, 0], chord=c_root, twist=0.0, airfoil=af),
            asb.WingXSec(xyz_le=[x_tip, half_span, 0], chord=c_tip, twist=dv.twist_deg, airfoil=af),
        ],
    )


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


def build_airplane(dv: DesignVars, n_wings: int = 1) -> asb.Airplane:
    """Assemble the lifting surfaces.

    n_wings == 1 : single main wing carrying the full planform area.
    n_wings == 2 : tandem — area split evenly, rear wing placed one fuselage
                   length aft (approximated as 2.5 * root chord).
    """
    if n_wings == 1:
        wings = [build_wing("Main", dv.wing_area_m2, dv)]
    elif n_wings == 2:
        half_area = dv.wing_area_m2 / 2
        c_root, _ = _trapezoid_chords(half_area, dv.span_m, dv.taper)
        wings = [
            build_wing("Front", half_area, dv, x_le=0.0),
            build_wing("Rear", half_area, dv,
                       x_le=REAR_WING_X_LE_OVER_ROOT * c_root),
        ]
    else:
        raise ValueError(f"n_wings must be 1 or 2, got {n_wings}")
    return asb.Airplane(name="tiltrotor", wings=wings)
