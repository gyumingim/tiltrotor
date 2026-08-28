"""Would an off-the-shelf propeller beat the blade this tool designs?

The tool solves a proprotor blade from scratch: elliptical chord at the requested
solidity, a hyperbolic twist law, and a pitch level trimmed so the rotor hovers at the
design tip speed. That is the right thing to do for a tiltrotor -- but it is worth
asking whether it actually buys anything over a propeller you can order.

The comparison is honest here for one specific reason: the six UIUC propellers whose
measured geometry sits in `validation/data/uiuc` are the SAME props the section model
and the hover/cruise BEMT were validated against. Their blade shape is non-dimensional
(c/R and twist against r/R), so running them at this aircraft's radius is a fair scaling,
not an extrapolation.

Two things decide it, and the first is not aerodynamic:

  * APC publish an RPM LIMIT per family -- Slow Flyer 65,000/D(in), Thin Electric
    150,000/D(in). At this rotor's hover rpm the Slow Flyer family is simply out, which
    removes the geometry that matches the designed blade most closely.
  * The mission is cruise-dominated (2 min hover against 30 min cruise, so 94% of the
    time and about 73% of the energy is cruise). A blade with the best hover figure of
    merit is optimised for 6% of the flight.

Run: .venv/Scripts/python.exe validation/compare_catalogue_props.py
"""
import math
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent / "src"))
sys.path.insert(0, str(_HERE))

from validate_bemt_static import DATA, read_geom            # noqa: E402

from tiltrotor import prop_forward as pf                    # noqa: E402
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig   # noqa: E402
from tiltrotor.mission import _n_stopped_rotors, evaluate   # noqa: E402

APC_RPM_LIMIT = {"apce": 150_000.0, "apcsf": 65_000.0, "apcsp": 65_000.0}


def main(radius_m: float = 0.15) -> int:
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=radius_m, airfoil="naca4412")
    res = evaluate(dv, inp)
    if not res.feasible:
        print(f"baseline design at R={radius_m} is not flyable: {res.reason}")
        return 1

    thrust = res.mtow_kg * 9.81 / inp.n_rotors
    drag = res.mtow_kg * 9.81 / res.cruise_LD
    n_pow = max(1, inp.n_rotors - _n_stopped_rotors(inp))
    t_hover = inp.mission.hover_time_min / 60.0
    t_cruise = inp.mission.target_endurance_min / 60.0
    d_in = 2.0 * radius_m / 0.0254
    hover_rpm = inp.rotor_tip_speed_ms / radius_m * 60.0 / (2.0 * math.pi)

    chord, pitch, _ = pf.design_blade_for_hover(
        inp, radius_m, thrust, inp.blade_washout_deg, inp.blade_chord_shape)
    ref_h = pf.fixed_pitch_hover(inp, radius_m, thrust, chord, pitch)
    ref_c = pf.fixed_pitch_cruise(inp, radius_m, drag / n_pow,
                                  inp.mission.cruise_speed_ms, chord, pitch)
    fm0, eta0 = ref_h["FM"], ref_c["eta"]

    print(f"D = {d_in:.1f} in, hover {hover_rpm:.0f} rpm, {thrust:.2f} N per rotor; "
          f"cruise {drag / n_pow:.2f} N over {n_pow} rotors at "
          f"{inp.mission.cruise_speed_ms:.0f} m/s")
    print(f"APC rpm limits at this diameter: Slow Flyer {65_000 / d_in:.0f}, "
          f"Thin Electric {150_000 / d_in:.0f}")
    print(f"mission: hover {t_hover:.3f} h + cruise {t_cruise:.3f} h "
          f"({100 * t_cruise / (t_hover + t_cruise):.0f}% of the time is cruise)\n")

    head = (f"  {'blade':14s} {'fam':>4s} {'sigma':>7s} {'bladeAR':>8s} {'hoverFM':>8s} "
            f"{'crEta':>7s} {'hoverWh':>8s} {'cruiseWh':>9s} {'totalWh':>8s} {'rpm':>6s}")
    print(head)

    rows = [("designed", None, chord, pitch)]
    for f in sorted(DATA.glob("*_geom.txt")):
        base = "_".join(f.stem.split("_")[:2])
        c, p, _root = read_geom(f)
        rows.append((base, base.split("_")[0], c, p))

    out = []
    for name, family, c, p in rows:
        fh = pf.fixed_pitch_hover(inp, radius_m, thrust, c, p)
        cr = pf.fixed_pitch_cruise(inp, radius_m, drag / n_pow,
                                   inp.mission.cruise_speed_ms, c, p)
        if not fh.get("FM") or not cr.get("eta") or not cr.get("feasible"):
            print(f"  {name:14s} {'':>4s} infeasible at this operating point")
            continue
        e_h = res.hover_power_W * fm0 / fh["FM"] * t_hover
        e_c = res.cruise_power_W * eta0 / cr["eta"] * t_cruise
        sigma = pf.solidity_of(c, inp.rotor_blades)
        ar = (1.0 - pf.ROOT_CUTOUT) * inp.rotor_blades / (sigma * math.pi)
        if family is None:
            ok = "-"
        else:
            lim = APC_RPM_LIMIT.get(family, 65_000.0) / d_in
            ok = "yes" if hover_rpm <= lim else f"NO({lim:.0f})"
        print(f"  {name:14s} {family or '-':>4s} {sigma:7.4f} {ar:8.2f} "
              f"{fh['FM']:8.4f} {cr['eta']:7.4f} {e_h:8.1f} {e_c:9.1f} "
              f"{e_h + e_c:8.1f} {ok:>6s}")
        out.append((name, e_h + e_c, ok))

    # --- what would actually settle the structural question -------------------
    # The aerodynamic comparison above is well-anchored: those chord and twist
    # distributions are measured, and they are the props this model was validated on.
    # The STRUCTURAL question is not, and it is worth being explicit about why.
    #
    # Root stress on this rotor decomposes as ~13% centrifugal, ~87% flap bending, and
    # bending goes as 1/(SECTION_FILL * c * t^2) -- so it is the blade's SECTION
    # THICKNESS that decides it, and validation/data/uiuc/*_geom.txt carries only c/R
    # and twist. APC's published rpm limit does not fill the gap: it is a CENTRIFUGAL
    # criterion (stress ~ Omega^2) and says nothing about the thrust bending a
    # propeller carries in a given installation.
    try:
        from tiltrotor import blade_structure as _bs
        Nb = inp.rotor_blades
        c_rep = inp.rotor_solidity * math.pi * radius_m / Nb
        M_root = (thrust / Nb) * (2.0 * radius_m / 3.0)
        print()
        print("structural side -- NOT settled by anything in this repo:")
        print(f"  {'t/c':>6s} {'fill':>6s} {'root bending':>14s}"
              "   (bending only; add ~8 MPa centrifugal)")
        for tc_ in (0.09, 0.12):
            for fill in (0.50, 0.68):
                t_ = tc_ * c_rep
                Z = fill * c_rep * t_ * t_ / 6.0
                print(f"  {tc_:6.2f} {fill:6.2f} {M_root / Z / 1e6:11.1f} MPa")
        print("  a thinner section RAISES stress (1/t^2) and a fuller one LOWERS it;")
        print("  neither is known for a catalogue propeller. The measurement that")
        print("  settles this is ONE section thickness at 0.75R.")
    except Exception as _e:
        print(f"structural side: skipped ({type(_e).__name__})")

    usable = [o for o in out if o[2] in ("yes", "-")]
    if usable:
        best = min(usable, key=lambda o: o[1])
        base = next((o for o in out if o[0] == "designed"), None)
        print(f"\nbest rpm-compatible: {best[0]} at {best[1]:.1f} Wh"
              + (f"  ({best[1] / base[1] - 1:+.1%} against the designed blade)"
                 if base else ""))
    print("\nThe energies scale the baseline hover/cruise powers by the FM and eta "
          "ratios; a real swap would also re-size the rotor group and MTOW, so treat "
          "the ORDER as the result and the last digit as indicative.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
