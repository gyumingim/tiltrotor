"""Higher-fidelity HOVER DOWNLOAD (rotor wake pressing on the wing), grounded in
the tiltrotor download literature and including the side-by-side-rotor FOUNTAIN.

This is the literature-anchored complement to ``propulsion.hover_download_factor``
(a geometry-only estimate with a lumped CD=0.5). That function is left untouched
for backward compatibility; this module adds the derived physics and the fountain.

--------------------------------------------------------------------------------
1. DERIVATION OF THE WAKE DYNAMIC PRESSURE  (don't assume it -- momentum theory)
--------------------------------------------------------------------------------
Hover momentum theory for a rotor of disk area A carrying thrust T:
    induced velocity at the disk     v_i = sqrt(T / (2 rho A))
    far-wake (fully contracted) vel. w_far = 2 v_i         (Leishman, PoHA, ch.2)
    => far-wake dynamic pressure     q_wake = 1/2 rho w_far^2 = 1/2 rho (2 v_i)^2
                                            = 2 rho v_i^2 = 2 rho * T/(2 rho A)
                                            = T / A         == the disk loading.
A wing of immersed planform area S_imm sitting broadside in that wake feels a
download (a flat-plate normal force)
    D = CD_plate * q_wake * S_imm = CD_plate * (T/A) * S_imm
    => D / T = CD_plate * S_imm / A_disk                      (thrust-independent).
This is EXACTLY the structure of ``hover_download_factor`` (CD * s_overlap/s_disk);
here CD is grounded in test data and q_wake is derived rather than assumed.

--------------------------------------------------------------------------------
2. GROUNDING CD_plate  (effective flat-plate download coefficient)
--------------------------------------------------------------------------------
A rigid flat plate normal to a stream has CD ~ 1.98 (2-D) falling to ~1.1-1.2 for
a finite aspect-ratio plate (Hoerner, *Fluid-Dynamic Drag*). A tiltrotor wing in
the rotor wake reads LOWER because (a) strong spanwise-flow relief -- the wall jet
runs outboard/inboard off the wing rather than stagnating, and (b) the wing sits
at H/D ~ 0.2-0.7, in the still-contracting NEAR wake where the local q < T/A
(Felker & Light, "Aerodynamic Interactions Between a Rotor and Wing in Hover",
JAHS 33(2), 1988 / NASA TM-88255; McVeigh 0.658-scale V-22 OARF tests).

Measured clean-wing download is D/T ~ 0.11-0.14
    - Felker & Light V-22 wing: 0.14 T at mast height 0.217 R, 0.11 T at 0.655 R
    - NATO RTO-MP-AVT-111-29 ("The XV-15 Tiltrotor Download Reduction"): clean
      wing ~0.12 T; wing panel 11.4% of thrust at H/D = 1.0
With full-span flaperons deflected 60-70 deg (the standard alleviation) it drops
to D/T ~ 0.09-0.10 (NATO ~0.10; McVeigh 0.093 at 67 deg).

Backing the EFFECTIVE CD out of D/T = CD*S_imm/A with the XV-15 anchor geometry
(S_imm/A ~ 0.13) and removing the ~0.03 fountain part (below): clean CD ~ 0.65,
flap-deflected CD ~ 0.50. So the literature supports ~0.65 for a clean (flap-up)
wing -- the conservative default here -- and the old lumped 0.50 is really the
flap-DEFLECTED value.

--------------------------------------------------------------------------------
3. THE FOUNTAIN EFFECT  (side-by-side-rotor signature)
--------------------------------------------------------------------------------
With two rotors straddling the wing, each wake spreads into an inward wall jet
along the wing upper surface; the two jets collide at the symmetry plane and
spray UP as an unsteady "fountain" that re-impinges near the centreline, adding
download. Potsdam ("CFD Simulations of Tiltrotor Configurations in Hover", AHS
Forum 2002, NASA ARC): a full-aircraft (fountain-resolving) half-span model gives
D/T = 0.130 vs 0.100 for the configuration without the centreline fountain -- an
increment of ~0.03 (3% of thrust). Modelled here as a fixed increment FOUNTAIN_DT
= 0.03 scaled by a purely geometric indicator: it only switches on where the wing
crosses the centreline flanked by an immersing disk on BOTH sides (detected with
the existing overlap grid, ``_wing_wake_overlap(..., fountain_band=...)``). A quad
with fore/aft rotors clear of the wing centreline gets ~0 fountain; wingtip-
mounted side-by-side rotors get the full increment.

References: [Felker&Light88] JAHS 33(2)/NASA TM-88255; [NATO-DL] RTO-MP-AVT-111-29;
[Potsdam02] AHS Forum 2002; [McVeigh] 0.658-scale V-22 OARF; [Leishman] PoHA.
"""
from __future__ import annotations

from . import propulsion

# --- grounded constants (see the module docstring for the exact sources) ---
CD_PLATE_CLEAN = 0.65   # effective flat-plate download CD, clean wing (flap up)
CD_PLATE_FLAP = 0.50    # ... with flaperons deflected 60-70 deg (download alleviation)
FOUNTAIN_DT = 0.03      # fountain increment, fraction of thrust, when fully active
FOUNTAIN_BAND = 0.20    # centreline band (fraction of semispan) where the fountain lands

REFERENCES = ("[Felker&Light88] JAHS 33(2)/NASA TM-88255; [NATO-DL] RTO-MP-AVT-111-29; "
              "[Potsdam02] AHS Forum 2002; [McVeigh] 0.658-scale V-22 OARF; [Leishman] PoHA")
METHOD = ("D/T = CD_plate*S_imm/A_disk (q_wake=T/A from momentum theory) + "
          "FOUNTAIN_DT*fountain_scale (side-by-side centreline re-impingement)")


def _assemble(s_overlap, s_disk, s_fountain, s_band, cd_plate, res):
    """Turn overlap/fountain areas into the download dict (shared by both paths)."""
    direct = cd_plate * s_overlap / s_disk
    fountain_scale = s_fountain / s_band if s_band > 1e-9 else 0.0
    fountain = FOUNTAIN_DT * fountain_scale
    dl = direct + fountain
    out = {
        "download_direct": direct,               # D/T from direct wake impingement
        "download_fountain": fountain,           # D/T added by the centreline fountain
        "download_fraction": dl,                 # total download / thrust
        "fountain_scale": fountain_scale,        # 0..1 geometric activation
        "cd_plate": cd_plate,
        # thrust margin impact: rotors must lift W AND overcome D -> T = W/(1-dl)
        "thrust_augmentation": 1.0 / (1.0 - dl),
        "extra_thrust_fraction_of_weight": dl / (1.0 - dl),
        "method": METHOD,
        "references": REFERENCES,
    }
    if res is not None:
        w_N = res.mtow_kg * 9.81
        out["extra_thrust_N"] = w_N * dl / (1.0 - dl)
    return out


def hover_download(dv, inp, res=None, cd_plate=CD_PLATE_CLEAN,
                   fountain_band=FOUNTAIN_BAND) -> dict:
    """Literature-grounded hover download for the tool's own (quad) geometry.

    Reuses the EXISTING overlap grid (``propulsion._wing_wake_overlap``) for both
    the immersed area and the fountain footprint, so it stays geometrically
    consistent with ``hover_download_factor`` and the CLmax knockdown.
    """
    s_overlap, s_wing, s_disk, s_fountain, s_band = propulsion._wing_wake_overlap(
        dv, inp, fountain_band=fountain_band)
    out = _assemble(s_overlap, s_disk, s_fountain, s_band, cd_plate, res)
    out["immersed_fraction"] = s_overlap / s_wing if s_wing > 1e-9 else 0.0
    return out


def hover_download_xv15(cd_plate=CD_PLATE_CLEAN, fountain_band=FOUNTAIN_BAND) -> dict:
    """VALIDATION ANCHOR: the XV-15 -- side-by-side rotors at the wingtips, wing
    fully inside the wake span -- built directly (not via the quad layout). Should
    land in the published 10-15% download band. Published XV-15: R=3.81 m, wing
    span 9.8 m, wing area 15.7 m^2 (validation/validate_xv15.py [SP4517]/[Betz02])."""
    from .config import DesignInputs, DesignVars
    R, span, area = 3.81, 9.8, 15.7
    dv = DesignVars(span_m=span, aspect_ratio=span ** 2 / area, taper=1.0,
                    sweep_deg=0.0, twist_deg=0.0, rotor_radius_m=R, airfoil="naca4412")
    inp = DesignInputs(n_rotors=2)                       # twin proprotor, not the quad
    # tip-mounted, side-by-side; hub over the wing mid-chord so the disk spans the chord
    x_hub = 0.5 * dv.mean_chord_m
    rotors = [(x_hub, span / 2), (x_hub, -span / 2)]
    s_overlap, s_wing, s_disk, s_fountain, s_band = propulsion._wing_wake_overlap(
        dv, inp, rotors=rotors, fountain_band=fountain_band)
    out = _assemble(s_overlap, s_disk, s_fountain, s_band, cd_plate, None)
    out["immersed_fraction"] = s_overlap / s_wing if s_wing > 1e-9 else 0.0
    return out
