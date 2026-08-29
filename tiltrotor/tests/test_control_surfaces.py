"""Requirement-derived control-surface sizing (flight.py upgrade).

Run: .venv/Scripts/python.exe tests/test_control_surfaces.py

The chord fractions start as Raymer guidelines but must PASS the control-power
formulas (NACA Rep. 715 roll helix; Etkin/Nelson trim at CLmax; FAR-23 minimum
demonstrated crosswind). These tests pin the formulas' analytic properties and
the requirement-wins growth behavior.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import compute_layout
from tiltrotor import flight

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _cs():
    inp = DesignInputs()
    res = evaluate(DV, inp)
    lay = compute_layout(DV, inp, res)
    return flight.control_surfaces(DV, inp, res, lay), res


def test_flap_tau_analytic_endpoints():
    """Glauert tau: tau(0)=0 (no flap), tau(1)=1 (all-moving), monotone between."""
    assert abs(flight._flap_tau(0.0)) < 1e-12
    assert abs(flight._flap_tau(1.0) - 1.0) < 1e-12
    vals = [flight._flap_tau(c / 20) for c in range(21)]
    assert all(b > a for a, b in zip(vals, vals[1:]))
    # spot value from thin-airfoil theory: tau(0.25) = 1 - (2.0944-0.8660)/pi
    assert abs(flight._flap_tau(0.25) - 0.6090) < 5e-4


def test_default_design_meets_all_requirements():
    """Guideline fractions must pass every requirement formula on the design point."""
    cs, _ = _cs()
    assert cs["aileron"]["pb2V"] >= flight.ROLL_REQ_PB2V          # NACA Rep. 715
    assert cs["aileron"]["margin"] >= 1.0                         # 2x authority target
    assert cs["elevator"]["de_req_deg"] <= cs["elevator"]["limit_deg"]
    assert cs["rudder"]["dr_req_deg"] <= cs["rudder"]["limit_deg"]


def test_requirement_grows_chord_when_guideline_short():
    """_grow_to_meet: guideline passes -> unchanged; impossible -> capped at hi."""
    assert flight._grow_to_meet(0.25, lambda c: True) == 0.25
    assert flight._grow_to_meet(0.25, lambda c: False, hi=0.45) == 0.45
    got = flight._grow_to_meet(0.15, lambda c: c >= 0.30, hi=0.45)
    assert abs(got - 0.30) < 1e-6


def test_cut_dimensions_positive_and_physical():
    """Reported cut widths are positive and below half the local chord."""
    cs, _ = _cs()
    assert 0 < cs["aileron"]["cut_width_mm"] < 0.5 * DV.mean_chord_m * 1000
    assert 0 < cs["elevator"]["cut_width_mm"] < 98.5 * 0.5
    assert 0 < cs["rudder"]["cut_width_mm"] < 188.6 * 0.5


def test_elevator_excursion_not_double_counting_cruise_trim():
    """de_req covers only the cruise->CLmax CL excursion (incidence trims cruise):
    de_req must scale with static margin and vanish as CLmax -> cruise_CL."""
    cs, res = _cs()
    de = math.radians(cs["elevator"]["de_req_deg"])
    # reconstruct: de = SM*(1.35 - CL_cruise)/Cm_de -> Cm_de implied positive finite
    cm_de = res.static_margin * (1.35 - res.cruise_CL) / de
    assert 0.1 < cm_de < 2.0        # sane control power for V_H~0.26 tail


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_avl_control_verdicts_reach_the_dossier():
    """`control_effectiveness` runs AVL and its three verdicts reached NOTHING.

    Found 2026-08-29 by scanning for verdict-shaped dict keys that no other module or
    test reads: `elevator_ok`, `rudder_ok` and `trim_ok` are computed from AVL runs --
    elevator power Cm_de, rudder power Cn_dr and the cruise trim deflection -- and the
    function's only caller, `model_form`, takes the XFOIL drag out of the same module
    and drops the rest.

    Measured, all three pass: Cm_de -0.0138 against a -0.002 floor (7x), Cn_dr 0.00100
    against 0.0005 (2x), elevator trim -8.1 deg against a 20 deg limit. But `rudder_ok`
    is the thin one, on an aircraft whose own summary says it "loses yaw on 3 rotors" --
    the last verdict that should have been silent. It is now a dossier caveat.

    This asserts the WIRING, not the numbers: an independent higher-fidelity check must
    not be computed and discarded. The thresholds themselves live in `verify`.
    """
    import inspect
    from tiltrotor import dossier

    src = inspect.getsource(dossier)
    assert "control_effectiveness" in src, (
        "the dossier no longer consults verify.control_effectiveness. AVL's elevator, "
        "rudder and trim verdicts would go back to being computed and thrown away")
    for key in ("elevator_ok", "rudder_ok", "trim_ok"):
        assert key in src, f"the dossier stopped reading {key}"
    assert "binaries_available" in src, (
        "the AVL call must stay gated; without the binaries it has to skip, not fail")


def test_a_tandem_gets_all_three_control_surfaces_sized():
    """This test used to lock the OPPOSITE, and the gap it described is now closed.

    `control_surfaces` sized the elevator and rudder inside `if lay.tail is not None`,
    so a tandem got neither -- correctly at the time, because it had no fin at all and
    nothing was treating its rear wing as the pitch surface. `bom` guards with
    `if "elevator" in cs`, so nothing crashed; it just omitted the pitch and yaw servos
    and a builder found out late.

    Both surfaces exist now. The rear wing is the pitch surface (equivalent V_H 0.572,
    1.9x the monoplane tail's) and the fin sits on an aft boom sized to the same V_V the
    monoplane's fin gets. Measured: elevator 1800 mm span at 0.35 chord (the rear wing is
    a full-span elevon), rudder 216 mm at 0.40.

    What stays asserted is that a tandem is not silently short of a control axis.
    """
    from tiltrotor import layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.flight import control_surfaces

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    def surfaces(n_wings, add_tail=True):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings, add_tail=add_tail)
        res = mission.evaluate(dv, inp)
        return control_surfaces(dv, inp, res, layout.compute_layout(dv, inp, res))

    mono, tandem = surfaces(1), surfaces(2)
    for name, cs in (("monoplane", mono), ("tandem", tandem)):
        assert {"aileron", "elevator", "rudder"} <= set(cs), (
            f"{name} is missing a control axis: has {sorted(cs)}. A tandem without a "
            "sized elevator or rudder ships a BOM with no pitch or yaw servo")
        assert "not_sized" not in cs, f"{name} declares something unsized: {cs.get('not_sized')}"
        for k in ("elevator", "rudder"):
            assert cs[k]["span_mm"] > 50.0 and cs[k]["servo_kgcm"] > 0.0

    # the tandem's elevator lives on the rear WING, so it is far bigger than a tail's
    assert tandem["elevator"]["span_mm"] > 3.0 * mono["elevator"]["span_mm"], (
        "the tandem elevator is tail-sized; it should span the rear wing")

    # with the tail switched off entirely, the declaration must come back
    bare = surfaces(2, add_tail=False)
    assert set(bare.get("not_sized", [])) == {"elevator", "rudder"}, (
        "with add_tail=False a tandem has no fin and no sized surfaces, and it must say "
        "so rather than leaving the keys quietly absent")


def test_the_tandem_bom_lists_the_fin_and_its_boom():
    """Charged, balanced, drawn -- and for a while not in the parts list.

    The tandem's fin and boom are charged to MTOW by `mission`, placed by
    `_weight_balance`, put in the inertia tensor and drawn by `solid`. The BOM row was
    guarded by `if tail is not None`, so a builder reading the parts list would not have
    made either of them. Measured: fin 115 g (240x240 mm, S_v 577 cm2), boom 50 g
    (230 mm of OD20 tube).

    That is five files this fin had to reach. It is the same defect each time -- a
    quantity added in one place and not followed into the others -- which is why the
    check is that the parts list and the mass model agree, not that a particular row
    exists.
    """
    from tiltrotor import bom, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    res = mission.evaluate(dv, inp)
    rows = bom.compute_bom(dv, inp, res)
    rows = rows if isinstance(rows, list) else rows.get("rows", [])

    items = {r.item: r for r in rows}
    assert "Fin (printed)" in items and "Tail boom (carbon tube)" in items, (
        f"the tandem BOM has {sorted(items)}; its fin and boom are charged, balanced, "
        "in the inertia tensor and drawn in the CAD, so a builder must be told to make "
        "them")
    fin_g = items["Fin (printed)"].unit_mass_g
    boom_g = items["Tail boom (carbon tube)"].unit_mass_g
    assert 50.0 < fin_g < 400.0, f"fin listed at {fin_g:.0f} g"
    assert 10.0 < boom_g < 300.0, f"boom listed at {boom_g:.0f} g"

    # and the monoplane keeps its single tail row rather than gaining these
    mono_rows = bom.compute_bom(dv, DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                                mission.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2)))
    mono_rows = mono_rows if isinstance(mono_rows, list) else mono_rows.get("rows", [])
    mono_items = {r.item for r in mono_rows}
    assert "Tail (printed)" in mono_items
    assert "Fin (printed)" not in mono_items


def test_the_tandem_part_drawing_shows_the_fin_it_is_asked_to_build():
    """PART 4/4 used to say the tandem has no separate tail. It has one now.

    The sheet read "Tandem config: rear wing is the stabiliser (no separate tail)."
    while the BOM on the facing page asked for a 240x240 mm printed fin and 230 mm of
    OD20 tube. Two builder-facing documents, one aircraft, opposite answers.

    The check is that the drawing's numbers ARE the sizing's numbers, so the sheet cannot
    drift from the part again.
    """
    import matplotlib
    matplotlib.use("Agg")
    from tiltrotor import mission, partdrawings, solid
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout, tandem_fin

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    res = mission.evaluate(dv, inp)
    lay = compute_layout(dv, inp, res)
    parts = solid.build_parts(dv, inp, res, lay)
    assert "fin" in parts and "tail_boom" in parts, f"solid built {sorted(parts)}"

    fig = partdrawings._tandem_fin_sheet(dv, inp, res, lay, "2026-08-29", "T", parts)
    cells = {}
    for ax in fig.axes:
        for tb in ax.tables:
            rows = {}
            for (r, c), cell in tb.get_celld().items():
                rows.setdefault(r, {})[c] = cell.get_text().get_text()
            for r in rows.values():
                if 0 in r and 1 in r:
                    cells[r[0]] = r[1]
    matplotlib.pyplot.close(fig)

    fin = tandem_fin(dv, inp)
    assert cells, "PART 4/4 has no dimension table at all"
    assert cells["Fin height b_v"] == f"{fin.b_v_mm:.0f} mm"
    assert cells["Boom length"] == f"{fin.boom_len_mm:.0f} mm"
    assert cells["Fin / boom mass"] == (f"{fin.fin_mass_kg * 1000:.0f} / "
                                        f"{fin.boom_mass_kg * 1000:.0f} g")
    assert "no separate tail" not in " ".join(cells) .lower()

    # and both configurations still produce a complete drawing set
    for n_wings in (1, 2):
        i = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        pdf = partdrawings.build_part_drawings_pdf(dv, i, mission.evaluate(dv, i),
                                                   date_str="2026-08-29")
        assert pdf[:4] == b"%PDF" and len(pdf) > 20_000


def test_the_solid_is_the_aeroplane_the_numbers_describe():
    """Every dimension the analysis reports must be findable in the CAD bounding boxes.

    Checked for BOTH configurations, because every geometry defect this session found was
    a tandem one that the monoplane's tests could not see: the fin missing from the solid,
    from the BOM, from the drawings; the rotors 107 mm off; the wake integrated against a
    planform the aircraft did not have.

    The one place the CAD legitimately differs from `fus_len_mm` is the monoplane, whose
    tail boom is part of the continuous fuselage loft rather than a separate body -- so
    the pod is checked at its own extent instead.
    """
    from tiltrotor import export, mission, solid
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    TOL = 0.6      # mm; the loft is built from the same numbers, so this is tight

    for n_wings in (1, 2):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        res = mission.evaluate(dv, inp)
        lay = compute_layout(dv, inp, res)
        parts = solid.build_parts(dv, inp, res, lay)
        dims = export.geometry_dims(dv, inp)
        tag = f"n_wings={n_wings}"

        # --- wings: span, root chord and leading-edge station -----------------------
        keys = ["wing"] if n_wings == 1 else ["wing_front", "wing_rear"]
        assert len(keys) == len(dims["wings"]), tag
        for key, w in zip(keys, dims["wings"]):
            bb = parts[key].bounding_box()
            assert abs((bb.max.Y - bb.min.Y) - w["full_span_mm"]) < TOL, (
                f"{tag} {key}: CAD span {bb.max.Y - bb.min.Y:.1f} vs analysis "
                f"{w['full_span_mm']:.1f}")
            assert abs(bb.min.X - w["x_LE_offset_mm"]) < TOL, (
                f"{tag} {key}: CAD LE at {bb.min.X:.1f} vs analysis "
                f"{w['x_LE_offset_mm']:.1f} -- the panel is not where the polars put it")
            assert abs((bb.max.X - bb.min.X) - w["root_chord_mm"]) < TOL, (
                f"{tag} {key}: CAD chord {bb.max.X - bb.min.X:.1f} vs root "
                f"{w['root_chord_mm']:.1f}")

        # --- fuselage pod width and height ------------------------------------------
        fb = parts["fuselage"].bounding_box()
        assert abs((fb.max.Y - fb.min.Y) - lay.fus_width_mm) < TOL, tag
        assert abs((fb.max.Z - fb.min.Z) - lay.fus_height_mm) < TOL, tag

        # --- the stabiliser, whichever kind this configuration has ------------------
        t = dims["tail"]
        assert t is not None, tag
        if n_wings == 1:
            tb = parts["tail"].bounding_box()
            assert abs((tb.max.Y - tb.min.Y) - t["span_h_mm"]) < TOL, (
                f"{tag}: CAD H-stab span {tb.max.Y - tb.min.Y:.1f} vs "
                f"{t['span_h_mm']:.1f}")
            assert abs(tb.max.Z - t["height_v_mm"]) < TOL, (
                f"{tag}: CAD fin height {tb.max.Z:.1f} vs {t['height_v_mm']:.1f}")
        else:
            fin = parts["fin"].bounding_box()
            boom = parts["tail_boom"].bounding_box()
            assert abs(fin.min.X - t["x_LE_mm"]) < TOL, (
                f"{tag}: CAD fin LE {fin.min.X:.1f} vs sized {t['x_LE_mm']:.1f}")
            assert abs(fin.max.Z - t["height_v_mm"]) < TOL, (
                f"{tag}: CAD fin height {fin.max.Z:.1f} vs {t['height_v_mm']:.1f}")
            assert abs(boom.min.X - t["boom_x_start_mm"]) < TOL, tag
            assert abs((boom.max.X - boom.min.X) - t["boom_len_mm"]) < TOL, (
                f"{tag}: CAD boom {boom.max.X - boom.min.X:.1f} vs "
                f"{t['boom_len_mm']:.1f}")
            # the boom must actually reach the fin, not stop short of it
            assert abs(boom.max.X - fin.min.X) < TOL, (
                f"{tag}: boom ends at {boom.max.X:.1f}, fin starts at {fin.min.X:.1f}")

        # --- rotor hubs: the stations the download integration uses ------------------
        rb = parts["rotors"].bounding_box()
        xs = sorted({round(x, 3) for x, _ in lay.rotors_xy_mm})
        assert len(xs) == 2, tag
        assert rb.min.X > xs[0] - lay.rotor_radius_mm - TOL, tag
        assert rb.max.X < xs[1] + lay.rotor_radius_mm + TOL, tag
        # and the CAD discs must straddle both stations, not sit at one
        assert rb.min.X < xs[0] + lay.rotor_radius_mm, tag
        assert rb.max.X > xs[1] - lay.rotor_radius_mm, tag


def test_both_avl_models_are_the_same_aeroplane():
    """`verify` builds TWO AVL airplanes and they disagreed about where things are.

    `_full_airplane` (stability derivatives, neutral point) takes its geometry from
    `geometry.build_airplane` and `layout.tandem_fin`. `_ctrl_airplane` (elevator and
    rudder power) derived its own from the equivalent tail's ARM -- and on a tandem that
    arm measures to 0.25 of the AIRCRAFT MAC while the panel's aerodynamic centre is at
    0.25 of the PANEL chord, so it put the rear wing 25 mm aft (0.3651 m against 0.3401)
    and the fin 346 mm forward (0.3295 against 0.6762). Two AVL models of one aeroplane.

    Placing the fin correctly doubled the tandem's rudder power, 0.00108 to 0.00219,
    which is what a fin at its real arm is worth.
    """
    import dataclasses
    from tiltrotor import verify
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        ctrl = verify._ctrl_airplane(dv, inp)
        full = verify._full_airplane(dv, inp)

        def stations(ap):
            return sorted(round(float(w.xsecs[0].xyz_le[0]), 4) for w in ap.wings)

        s_ctrl, s_full = stations(ctrl), stations(full)
        assert len(s_ctrl) == len(s_full), (
            f"n_wings={n_wings}: control model has {len(s_ctrl)} surfaces, the full "
            f"model {len(s_full)}")
        for a, b in zip(s_ctrl, s_full):
            assert abs(a - b) < 1e-3, (
                f"n_wings={n_wings}: the two AVL models put surfaces at {s_ctrl} and "
                f"{s_full} -- they are not the same aeroplane")

        # and the chords must match too, not just the stations
        c_ctrl = sorted(round(float(w.xsecs[0].chord), 4) for w in ctrl.wings)
        c_full = sorted(round(float(w.xsecs[0].chord), 4) for w in full.wings)
        for a, b in zip(c_ctrl, c_full):
            assert abs(a - b) < 1e-3, (
                f"n_wings={n_wings}: chords {c_ctrl} vs {c_full}")
