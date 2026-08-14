# PROJECT MAP (압축 요약 — 전체 파악용)

## app/dashboard.py  (534 lines)
- Streamlit dashboard for the tiltrotor conceptual-design tool.
- functions: make_inputs, planform_figure, polar_figure, sizing_figure, solid_figure, vlm_mesh_figure

## src/tiltrotor/__init__.py  (24 lines)
- Tiltrotor conceptual-design tool.

## src/tiltrotor/aero.py  (69 lines)
- Cruise aerodynamics via AeroSandbox AeroBuildup.
- functions: _atmosphere, cruise_polar, cd_at_cl, cruise_drag_and_LD

## src/tiltrotor/ardupilot.py  (75 lines)
- Generate a starter ArduPilot (QuadPlane/tiltrotor) parameter file.
- functions: _stall_speed, build_param_file

## src/tiltrotor/bom.py  (108 lines)
- Phase 4 — Bill of Materials (conceptual parts list + masses).
- classes: BomRow
- functions: compute_bom, bom_total_g

## src/tiltrotor/config.py  (166 lines)
- Design inputs, mission, and design-variable definitions.
- classes: TiltConfig, Mission, ObjectiveWeights, MaterialSpec, Bounds, DesignInputs, DesignVars
- functions: validate_inputs

## src/tiltrotor/export.py  (541 lines)
- CAD-ready exports: a dimensioned PDF and airfoil coordinate files.
- functions: airfoil_geo, _wings, geometry_dims, airfoil_dat, _dim_h, _dim_v, _dim_angle, _draw_planform, _draw_airfoil, _draw_assembly, _title_block, _build_figure, _build_assembly_sheet, build_pdf, _stl_triangles

## src/tiltrotor/flight.py  (76 lines)
- Flight-worthiness: control surfaces + VTOL thrust margin.
- functions: _servo_torque_kgcm, control_surfaces, hover_thrust_check, flight_checks

## src/tiltrotor/geometry.py  (61 lines)
- Turn a `DesignVars` into an AeroSandbox `Airplane`.
- functions: _trapezoid_chords, build_wing, build_airplane

## src/tiltrotor/layout.py  (214 lines)
- Constraint-driven layout: fuselage box, rotor positions, boom length.
- classes: Tail, Layout
- functions: _optimal_fuselage_L_to_H, compute_tail, compute_layout, _weight_balance

## src/tiltrotor/mission.py  (182 lines)
- Full-design evaluation: hover + cruise, weight closure, feasibility.
- classes: Result
- functions: _n_stopped_rotors, _fuselage_form_drag_CDA, _cruise_extra_CDA, evaluate

## src/tiltrotor/optimize.py  (117 lines)
- Multi-objective optimization of the continuous planform + rotor size.
- classes: OptResult
- functions: _bounds_vector, _vector_to_dv, _score, _constraint_penalty, optimize

## src/tiltrotor/panelviz.py  (54 lines)
- Full-surface aerodynamic mesh from the Vortex-Lattice Method (no CFD).
- functions: compute_vlm_mesh

## src/tiltrotor/partdrawings.py  (327 lines)
- 부품별 검정선 제작도면 (Part fabrication drawings — clean black line art).
- functions: _sheet, _bl, _table, _wing_sheet, _boom_sheet, _fuselage_sheet, _tail_sheet, _solid_hulls, assembly_3view_sheet, build_part_drawings_pdf

## src/tiltrotor/printing.py  (96 lines)
- 3D-printing export: per-part watertight STL, auto-split to fit the printer bed.
- functions: _individual_solids, _split_for_bed, printable_parts, print_fit_report, export_parts_zip

## src/tiltrotor/propulsion.py  (131 lines)
- Rotor hover power (momentum theory) and cruise propulsive power.
- functions: figure_of_merit_bemt, hover_power_W, cruise_power_W, hover_download_factor, _root_tip_chords, rotor_acoustics, rotor_mass_kg

## src/tiltrotor/sizing.py  (88 lines)
- (1) Constraint diagram (matching chart) — the standard first sizing step.
- classes: SizingResult
- functions: compute_constraint_diagram

## src/tiltrotor/solid.py  (289 lines)
- Phase 1 — parametric 3D solid via build123d, exported to STEP / STL.
- functions: _section_face, _lofted_surface, _wing, _ellipse_face, _aileron_boxes, _tail_control_boxes, _fuselage, _booms, _motor_cans, _rotors, _tail_boom, _taper_chords, _tail, _vertical_section, build_parts

## src/tiltrotor/structures.py  (101 lines)
- Phase 3 — conceptual wing structural check (beam model).
- classes: StructResult
- functions: _max_thickness, compute_structures

## src/tiltrotor/verify.py  (205 lines)
- High-fidelity re-check of an optimized design with the REAL XFOIL and AVL solvers.
- functions: binaries_available, _full_airplane, _ctrl_airplane, control_effectiveness, run, _interp_at, verify, _dynamic_stability

## tools/download_solvers.py  (41 lines)
- Download the XFOIL and AVL binaries into <repo>/bin/ (Windows x64).
- functions: _get, main

## validation/validate.py  (106 lines)
- Validation of the tool against real data.
- functions: validate_airfoil, validate_dtu, validate_quadplane, validate_weight_fractions
