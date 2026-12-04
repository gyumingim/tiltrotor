# PROJECT MAP (압축 요약 — 전체 파악용)

## car/src/ev/assembly.py  (1181 lines)
- 전체 차량 결합 어셈블리 3D (build123d) -> STEP. 구조화된 서브어셈블리 트리.
- functions: _frame_refs, _front_axle, _span_box, _frame_channels, _aabb, _aabb_hit, _leaf_clearance_boxes, _penetrations, _relabel, _bbox_hit, panel_diet, carve_body, powertrain_pose, build_vehicle, _is_intended

## car/src/ev/bodyshell3d.py  (615 lines)
- 차체 셸 + 시트 3D (build123d) -> STEP/PNG. 롤링 섀시가 '차'로 읽히게 하는 최소 외피.
- functions: _cbox, _lohi, _box, _cyl_along, _cells, _zrange, segment_panel, _sec_face, _loft_panel, _floorpan, _seat, _sills, _nose, _rear, _dash

## car/src/ev/bom.py  (533 lines)
- Delivery-grade Bill of Materials (BOM) generator for the DIY EV microc
- functions: _infill, _bearing_model, collect, _sum, build_markdown, main

## car/src/ev/brake_thermal.py  (221 lines)
- 브레이크 열·사이징 검증 — 로터가 정지에너지를 흡수·냉각할 수 있는지 숫자로 검증.
- classes: Rotor
- functions: weight_split, single_stop, clamp_and_pressure, cooling_equilibrium, descent_power, report

## car/src/ev/cg_weights.py  (150 lines)
- 무게중심(CG)·전후/좌우 무게배분을 3D 기하에서 산출 (X10).
- functions: _leaf_mass_center, cg_report

## car/src/ev/cockpit3d.py  (1170 lines)
- [MECH-3] 콕핏 3D: 조향 칼럼 + 스티어링 휠 + 페달 어셈블리 + 시트벨트 앵커.
- functions: column_mount_ref, body_ref, _n, _sub, _add, _mul, _dot, _norm, _ang, _dist, _rod, _tube, driver_ref, leg_solve, leg_envelope

## car/src/ev/corner3d.py  (56 lines)
- 코너모듈 3D 생성기 (build123d) -> STEP.
- functions: corner_module

## car/src/ev/dashboard.py  (131 lines)
- EV 설계 대시보드 생성기 -> 자족 HTML (car/outputs/ev_dashboard.html).
- functions: img_b64, build

## car/src/ev/differential3d.py  (950 lines)
- 개방 차동 3D (build123d) -> STEP.  [MECH-1 전면 재작성: 진짜 직선베벨 치형 = D5 청산]
- functions: bevel_cone, cone_pt, _cone_plane, bevel_cutters, _revolve, side_blank_profile, hex_socket_spec, _hex_prism, side_top_z, side_gear, spider_gear, cross_pin_sizing, _rot_to, _axis_cyl, cross_pin

## car/src/ev/differential_kin.py  (197 lines)
- 차동(개방 베벨) 기구학 + 하중 검증 — 50/50 토크분배와 속도관계를 '숫자'로 확인.
- functions: bevel_geometry, diff_speeds, torque_split, corner, report

## car/src/ev/dimensions_sheet.py  (336 lines)
- 치수 종합 포스터 -> car/outputs/dimensions_sheet.png (현재 derive()/vehicle 수치로
- functions: collect, _fmt, _z, _fam, panel, rows, table, build

## car/src/ev/driveline_pla.py  (715 lines)
- DIY 전기차 구동계 - PLA 치수 산출 (파라미터). [v2: 스퍼 2단 + 트랙션 캡]
- functions: pla_allowable, lewis_Y, round_module, traction_cap, mesh_module, gear_stress, shaft_dia, planet_shift, gear_mass_stage, _stage_dict, planetary_stages, _stage_pick, practical_stages, spur_stages, derive

## car/src/ev/fea_frame.py  (281 lines)
- Headless FEA pipeline for the EV frame spine (8080 aluminum extrusion)
- functions: find_edge, find_top_face, main, print, _run

## car/src/ev/fea_frame_full.py  (399 lines)
- Headless FEA of the REAL EV backbone spine section (not a solid beam),
- functions: build_step_via_venv, make_frame_object, find_edge, find_top_face, main, print, _run

## car/src/ev/fea_gear.py  (628 lines)
- Headless FEA validation of the Lewis gear-tooth bending formula, run b
- functions: _driveline_const, ensure_step, face_normal, classify_faces, main, print, _run

## car/src/ev/frame3d.py  (1089 lines)
- 알루미늄 T-슬롯 백본 섀시 3D 생성기 (build123d) -> STEP.
- functions: pla_allow, governing, tower_reactions, seat_occupant_kg, saddle_lap_x, profile_face, beam, _pt_envelope, spine_x_rear, cross_x, rear_cross_x, _segments, _rect_tube, spine_saddle, rack_clearance_boxes

## car/src/ev/gearbox_spur3d.py  (1082 lines)
- 프린트-레디 스퍼(평행축) 2단 감속기 3D (build123d) -> STEP. [W2B]
- functions: bearing_for, journal_for, hollow_journal_for, _xy_pts, bed_fit, _dcut_shaft, _dcut_hole, safe_dcut_frac, _circlip_groove, _wedge, gear_blank, input_pinion, bored_pinion, sector_cut_angles, split_gear

## car/src/ev/gears3d.py  (831 lines)
- 유성 감속기 3D 생성기 (build123d, 외부 의존 없음).
- functions: valid_planetary, _involute, _inv_ang, _fil_coef, _dedupe, _tooth_geom, _flank_center, _fillet_place, _fillet_corner, root_fillet_geom, gear_face, spur_gear, herringbone_gear, spur_pair_phase, spur_pair

## car/src/ev/inspect3d.py  (88 lines)
- 3D 기하 인식 도구 — 사진 대신 '숫자'로 모델을 파악한다 (HARNESS 규칙).
- functions: _leaves, part_report, inspect, check_mesh

## car/src/ev/interference.py  (364 lines)
- Interference / clearance checker for the build123d vehicle assembly.
- classes: Leaf
- functions: _xform_point, collect_leaves, bbox_overlap, bbox_overlap_vol, bbox_gap, intersect_volume, find, min_group_gap, main

## car/src/ev/joints.py  (635 lines)
- 볼트 조인트 정밀검증 (VDI2230-lite 손계산) - B4 마운트가 만든 모든 체결부.
- functions: _mat_of, cap_bolt_shear, cap_bolt_tension, cap_slot_bearing, cap_plate_bearing, cap_pla_bearing, cap_pla_shear, cap_friction, cap_tnut_pullout, cap_face_bearing, cap_wall_comp, cap_wall_buckle, cap_key_bearing, cap_plate_bend_udl, cap_tab_bend

## car/src/ev/onepager.py  (1554 lines)
- 납품 심사용 설계 리뷰 페이지 생성기 -> car/outputs/design_onepager.html (자족).
- classes: Freshness, Runs
- functions: read, rjson, b64, esc, miss, grab, grab_md, grab_raw, line_with, cap, figure, stale_notice, doc_notice, doc_stamp, md_inline

## car/src/ev/optimize_driveline.py  (255 lines)
- PLA 2단 유성 구동계 최적화 (제약형) — 기어/링 크기·질량 최소화.
- functions: stage_module, gear_mass_stage, eval_stage, eval_design, search, current_design, fmt_stage, report

## car/src/ev/parts_export.py  (1142 lines)
- 제조 익스포터 [W2C] — 부품별 STL + 프린트 플랜 + 조립 순서서 원커맨드 생성.
- classes: Inventory
- functions: system_of, is_cots, _inter_shaft_note, material_of, tier_of, safe_name, walk_leaves, _vol, _source, collect, orientation_of, support_of, build_notes, part_row, export_rows

## car/src/ev/powertrain3d.py  (902 lines)
- 파워트레인 3D (build123d) -> STEP.  [W2B 재작성: 유성 코액셜 -> 스퍼 평행축]
- functions: _ceil_q, lug_solve, _lug_des, lug_angles, lug_xy, lug_cuts, lug_flange, motor, _hex_prism, halfshaft_split, halfshaft_segment, drive_hub, halfshaft_coupler, wheel_split_counts, _dovetail

## car/src/ev/regen.py  (590 lines)
- 원커맨드 전체 재생성 파이프라인 + 해시 매니페스트 (스테일 산출물 원천 차단).
- classes: Manifest, Step
- functions: _env, say, _planetary_derive, _build_component, render_component, sha256, rel, git_head, design_fingerprint, _steps, _skipped, run_viewer, main

## car/src/ev/render.py  (925 lines)
- 공용 사실적 렌더러 v2 — build123d Compound -> 조명 셰이딩 PNG.
- classes: _Scene
- functions: _material, _basecolor, _camera, iter_parts, _loc_matrix, iter_parts_local, tessellate_part_global, clear_triangulation, tessellate_part, _weld, _smooth_normals, _edge_map, _scene_from_parts, tessellate_scene, _shadow_layer

## car/src/ev/render_all.py  (140 lines)
- 전체 차량 다뷰 렌더 — tessellation 1회 -> 3뷰 재사용.
- functions: main

## car/src/ev/render_planetary.py  (31 lines)
- 유성기어 3D를 PNG로 렌더 — 형상 검증용.

## car/src/ev/spec_sheet.py  (497 lines)
- 내부 시스템 전 치수 덤프 -> car/SPEC_SHEET.md (수동 3D 모델링·납품 참고용).
- functions: gear_geom, bevel_geom, bearing_for, shaft_bearing_plan, build

## car/src/ev/steering_kin.py  (414 lines)
- 조향 기구학 검증 — 애커만(탑뷰 X-Y) + 범프스티어(프론트뷰 연동). 사진 아님, 숫자.
- functions: geom, _circle_intersect, solve_wheel, ideal_outer_deg, sweep, _rot_x, _rot_axis, bump_steer, ratio_check, report

## car/src/ev/subsystems3d.py  (1396 lines)
- 부가 서브시스템 3D (조향랙·배터리팩) -> STEP. 실차 재현 완성.
- functions: _cyl_x, _cyl_y, steering_loads, rack_design, _frame_floor_local, rack_layout, _pinion_boss_z, _pinion_notch, _mount_notch_z, rack_mounts, rack_mount_report, _dsec, rack_space_face, _space_centers, rack_bar

## car/src/ev/suspension3d.py  (3210 lines)
- 기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.  **전(全) PLA/TPU 판**
- functions: corner_load, tie_force, load_set, strap_geom, _orient_z_to, _rod, _bar, _big, _slab, _plane_side, _split_plate, _splice_holes, _splice_bolts, _bolt_area, _bolt_tau_allow

## car/src/ev/suspension_kin.py  (175 lines)
- 전륜 더블위시본 기구학(MBD-lite) — 서스펜션이 실제 링크로 작동하는지 검증.
- functions: hardpoints, _circle_intersect, solve, _line_intersect, _line_y0, report

## car/src/ev/suspension_opt.py  (92 lines)
- 전륜 위시본 하드포인트 최적화 (P7) — 기구학 솔버를 목적함수로.
- functions: make_hp, metrics, objective, optimize, report

## car/src/ev/trellis3d.py  (1734 lines)
- 익소카(EXO) 노출 트러스 — **전(全) PLA 프린트 튜브 + 프린트 노드 러그** 2차 구조물.
- classes: Frame
- functions: bond_allow, allow, SF_MIN, E_PLA, G_PLA, tube, bed_max_len, _hoop_st, _stations, topology, _local_axes, _k_local, build_cases, evaluate, size_members

## car/src/ev/validation.py  (666 lines)
- 요구사항 추적 매트릭스 생성기 — car/requirements.json -> car/VALIDATION.md.
- functions: say, cell, validate_schema, _file_text, resolve_evidence, run_check, load_runs, save_runs, execute_checks, probe, build_md, build, _req_schema_broken, main

## car/src/ev/vehicle.py  (555 lines)
- DIY 전기 마이크로카 통합 설계도구 — 입력 -> 전 서브시스템 공식 산출.
- classes: Vehicle
- functions: _classify_material, _classify_component, _is_al_extrusion, form_factor, leaf_mass_kg, mass_from_geometry, _mass_budget_estimate, mass_budget, mass_compare, roadload, brakes, steering, battery, performance, exo_mass_card

## car/src/ev/viewer.py  (508 lines)
- 자족형 인터랙티브 WebGL 뷰어 — build123d Compound -> 단일 HTML 문자열.
- functions: _vertex_normals, _cluster_key, decimate, collect_parts, pack_parts, build_mesh, _uid, _emit, _esc, _mesh_within_budget, viewer_fragment, viewer_html, extract_scripts

## car/src/wheel/draw_differential.py  (113 lines)
- 차동기어 원리 도식을 PNG 이미지로 렌더링 (matplotlib). 웹 아님, 실제 이미지 파일.
- functions: gear

## car/src/wheel/draw_differential_3d.py  (101 lines)
- 차동기어 3D 투시 도식 -> PNG. 4개 베벨기어가 직각으로 만나는 걸 보여줌.
- functions: bevel, rod, ring_hint

## car/src/wheel/render_wheel.py  (44 lines)
- 벌집 휠(타이어) 3D를 PNG로 렌더링.

## car/src/wheel/wheel_model.py  (154 lines)
- Parametric non-pneumatic wheel (NPT) — hexagonal-honeycomb band on a r
- classes: WheelParams
- functions: _ring, _honeycomb_band, _rigid_body, build_wheel

## car/tests/test_ev.py  (285 lines)
- EV 설계도구 검증 스위트 — 물리·기하 불변식 자동 검사 (비판 자아 자동화).
- functions: chk, test_planetary_conditions, test_sizing, test_traction_cap, test_module_policy, test_spur_backprop, test_planetary_legacy, test_roadload, test_brakes, test_steering, test_battery, test_performance, test_3d_valid, test_deep

## car/tests/test_geom3d.py  (554 lines)
- 3D 기하 어서션 스위트 - 조립체를 '사진'이 아니라 '숫자'로 검증 (HARNESS 규칙).
- functions: chk, _leaves, _bbox, test_ground_contact, test_four_wheels_corners, test_all_solids_valid, test_spur_mesh, test_gear_sanity, test_eaxle_axial_packaging, test_gearbox_bed_fit, test_gear_sector_split, test_bearing_concentric, test_motor_interface, _leaf_bbox, test_powertrain_placement

## tiltrotor/build_viewer.py  (120 lines)
- Build a standalone 3D viewer (outputs/viewer.html) from outputs/tiltro
- functions: read_binary_stl, main

## tiltrotor/generate.py  (550 lines)
- One-shot output generator — no web app needed.
- functions: main

## tiltrotor/test_mission.py  (28 lines)
- Mission-evaluation smoke test.

## tiltrotor/app/dashboard.py  (636 lines)
- Streamlit dashboard for the tiltrotor conceptual-design tool.
- functions: make_inputs, planform_figure, polar_figure, sizing_figure, solid_figure, transition_figure, vlm_mesh_figure

## tiltrotor/bin/su2/bin/SU2_CFD.py  (176 lines)
- functions: main

## tiltrotor/bin/su2/bin/compute_polar.py  (629 lines)
- functions: main

## tiltrotor/bin/su2/bin/compute_uncertainty.py  (188 lines)
- functions: main, sendOutputFiles

## tiltrotor/bin/su2/bin/continuous_adjoint.py  (184 lines)
- functions: main, continuous_adjoint, continuous_design

## tiltrotor/bin/su2/bin/direct_differentiation.py  (167 lines)
- functions: main, direct_differentiation

## tiltrotor/bin/su2/bin/discrete_adjoint.py  (245 lines)
- functions: main, discrete_adjoint, discrete_design

## tiltrotor/bin/su2/bin/finite_differences.py  (145 lines)
- functions: main, finite_differences

## tiltrotor/bin/su2/bin/fsi_computation.py  (259 lines)
- functions: main

## tiltrotor/bin/su2/bin/merge_solution.py  (75 lines)
- functions: main, merge_solution

## tiltrotor/bin/su2/bin/mesh_deformation.py  (98 lines)
- functions: main, mesh_deformation

## tiltrotor/bin/su2/bin/parallel_computation.py  (124 lines)
- functions: main, parallel_computation

## tiltrotor/bin/su2/bin/parallel_computation_fsi.py  (121 lines)
- functions: main, parallel_computation

## tiltrotor/bin/su2/bin/set_ffd_design_var.py  (422 lines)

## tiltrotor/bin/su2/bin/shape_optimization.py  (313 lines)
- functions: main, shape_optimization

## tiltrotor/bin/su2/bin/FADO/__init__.py  (20 lines)

## tiltrotor/bin/su2/bin/FADO/documentation.py  (61 lines)
- functions: printDocumentation

## tiltrotor/bin/su2/bin/FADO/evaluation.py  (236 lines)
- classes: ExternalRun

## tiltrotor/bin/su2/bin/FADO/function.py  (305 lines)
- classes: FunctionBase, Function, NonDiscreteness

## tiltrotor/bin/su2/bin/FADO/variable.py  (173 lines)
- classes: InputVariable, Parameter

## tiltrotor/bin/su2/bin/FADO/drivers/__init__.py  (5 lines)

## tiltrotor/bin/su2/bin/FADO/drivers/base_driver.py  (344 lines)
- classes: DriverBase

## tiltrotor/bin/su2/bin/FADO/drivers/constrained_optim_driver.py  (97 lines)
- classes: ConstrainedOptimizationDriver

## tiltrotor/bin/su2/bin/FADO/drivers/exterior_penalty.py  (257 lines)
- classes: ExteriorPenaltyDriver

## tiltrotor/bin/su2/bin/FADO/drivers/ipopt_driver.py  (163 lines)
- classes: IpoptDriver

## tiltrotor/bin/su2/bin/FADO/drivers/parallel_eval_driver.py  (283 lines)
- classes: ParallelEvalDriver

## tiltrotor/bin/su2/bin/FADO/drivers/scipy_driver.py  (166 lines)
- classes: ScipyDriver

## tiltrotor/bin/su2/bin/FADO/examples/example1_SU2/example.py  (85 lines)

## tiltrotor/bin/su2/bin/FADO/examples/example2_SU2/example.py  (81 lines)

## tiltrotor/bin/su2/bin/FADO/examples/example3_SU2/example.py  (187 lines)

## tiltrotor/bin/su2/bin/FADO/examples/example4_SU2/example.py  (167 lines)
- functions: makeAdjRun

## tiltrotor/bin/su2/bin/FADO/examples/ipopt/rosenbrock.py  (97 lines)

## tiltrotor/bin/su2/bin/FADO/examples/ipopt/topology_su2.py  (99 lines)

## tiltrotor/bin/su2/bin/FADO/examples/rosenbrock/adjoint.py  (40 lines)

## tiltrotor/bin/su2/bin/FADO/examples/rosenbrock/direct.py  (31 lines)

## tiltrotor/bin/su2/bin/FADO/examples/rosenbrock/example.py  (110 lines)
- classes: exampleAction

## tiltrotor/bin/su2/bin/FADO/optimizers/__init__.py  (2 lines)

## tiltrotor/bin/su2/bin/FADO/optimizers/fletcher_reeves.py  (142 lines)
- functions: fletcherReeves

## tiltrotor/bin/su2/bin/FADO/optimizers/line_searches.py  (158 lines)
- functions: goldenSection, quadraticInterp

## tiltrotor/bin/su2/bin/FADO/tools/__init__.py  (2 lines)

## tiltrotor/bin/su2/bin/FADO/tools/file_parser.py  (331 lines)
- classes: LabelReplacer, ArrayLabelReplacer, PreStringHandler, TableReader, LabeledTableReader, TableWriter

## tiltrotor/bin/su2/bin/FADO/tools/variable_transformation.py  (69 lines)
- classes: BoundConstraints, GradientScale

## tiltrotor/bin/su2/bin/FSI_tools/FSIInterface.py  (2915 lines)
- classes: Interface

## tiltrotor/bin/su2/bin/FSI_tools/FSI_config.py  (174 lines)
- classes: FSIConfig

## tiltrotor/bin/su2/bin/FSI_tools/__init__.py  (2 lines)

## tiltrotor/bin/su2/bin/SU2/__init__.py  (32 lines)
- classes: EvaluationFailure, DivergenceFailure

## tiltrotor/bin/su2/bin/SU2/eval/__init__.py  (15 lines)

## tiltrotor/bin/su2/bin/SU2/eval/design.py  (621 lines)
- classes: Design
- functions: obj_f, obj_p, obj_dp, obj_df, con_ceq, con_dceq, con_cieq, con_dcieq, touch, skip

## tiltrotor/bin/su2/bin/SU2/eval/functions.py  (981 lines)
- functions: function, aerodynamics, stability, multipoint, geometry, update_mesh

## tiltrotor/bin/su2/bin/SU2/eval/gradients.py  (1270 lines)
- functions: gradient, adjoint, stability, multipoint, findiff, geometry, directdiff

## tiltrotor/bin/su2/bin/SU2/io/__init__.py  (11 lines)

## tiltrotor/bin/su2/bin/SU2/io/config.py  (1227 lines)
- classes: Config
- functions: read_config, write_config, dump_config

## tiltrotor/bin/su2/bin/SU2/io/config_options.py  (165 lines)
- classes: OptionError, Option, MathProblem, DEFINITION_DV, DV_KIND

## tiltrotor/bin/su2/bin/SU2/io/data.py  (499 lines)
- classes: mat_bunch
- functions: load_data, save_data, load_pickle, save_pickle, rec2dict, flatten_list, append_nestdict

## tiltrotor/bin/su2/bin/SU2/io/filelock.py  (121 lines)
- classes: filelock, FileLockException

## tiltrotor/bin/su2/bin/SU2/io/historyMap.py  (2053 lines)

## tiltrotor/bin/su2/bin/SU2/io/redirect.py  (266 lines)
- classes: output, folder

## tiltrotor/bin/su2/bin/SU2/io/state.py  (427 lines)
- classes: State
- functions: State_Factory

## tiltrotor/bin/su2/bin/SU2/io/tools.py  (1255 lines)
- functions: read_gradients, read_plot, read_history, get_headerMap, getTurboPerfIndex, update_persurface, read_aerodynamics, get_objectiveSign, get_constraintSign, get_adjointSuffix, add_suffix, get_dvMap, get_dvKind, get_dvID, get_gradFileFormat

## tiltrotor/bin/su2/bin/SU2/opt/__init__.py  (7 lines)

## tiltrotor/bin/su2/bin/SU2/opt/project.py  (526 lines)
- classes: Project

## tiltrotor/bin/su2/bin/SU2/opt/scipy_tools.py  (526 lines)
- functions: scipy_slsqp, scipy_cg, scipy_bfgs, scipy_powell, obj_f, obj_df, con_ceq, con_dceq, con_cieq, con_dcieq

## tiltrotor/bin/su2/bin/SU2/run/__init__.py  (10 lines)

## tiltrotor/bin/su2/bin/SU2/run/adjoint.py  (117 lines)
- functions: adjoint

## tiltrotor/bin/su2/bin/SU2/run/deform.py  (124 lines)
- functions: deform

## tiltrotor/bin/su2/bin/SU2/run/direct.py  (154 lines)
- functions: direct

## tiltrotor/bin/su2/bin/SU2/run/geometry.py  (115 lines)
- functions: geometry

## tiltrotor/bin/su2/bin/SU2/run/interface.py  (305 lines)
- functions: CFD, DEF, DOT, GEO, SOL, SOL_FSI, build_command, run_command

## tiltrotor/bin/su2/bin/SU2/run/merge.py  (130 lines)
- functions: merge, merge_unsteady, merge_solution, merge_multizone

## tiltrotor/bin/su2/bin/SU2/run/projection.py  (123 lines)
- functions: projection

## tiltrotor/bin/su2/bin/SU2/util/__init__.py  (8 lines)

## tiltrotor/bin/su2/bin/SU2/util/bunch.py  (394 lines)
- Bunch is a subclass of dict with attribute-style access.
- classes: Bunch
- functions: bunchify, unbunchify

## tiltrotor/bin/su2/bin/SU2/util/filter_adjoint.py  (551 lines)
- functions: main, process_surface_adjoint, laplace, fft_filter, window

## tiltrotor/bin/su2/bin/SU2/util/lhc_unif.py  (91 lines)
- functions: lhc_unif, vec_dist

## tiltrotor/bin/su2/bin/SU2/util/misc.py  (17 lines)
- functions: check_array

## tiltrotor/bin/su2/bin/SU2/util/mp_eval.py  (128 lines)
- classes: mp_eval, QueueMaster, TaskMaster

## tiltrotor/bin/su2/bin/SU2/util/ordered_bunch.py  (416 lines)
- OrderedBunch is a subclass of OrderedDict with attribute-style access.
- classes: OrderedBunch
- functions: ordered_bunchify, ordered_unbunchify

## tiltrotor/bin/su2/bin/SU2/util/ordered_dict.py  (270 lines)
- Backport of OrderedDict() class that runs on Python 2.4, 2.5, 2.6, 2.7
- classes: OrderedDict

## tiltrotor/bin/su2/bin/SU2/util/plot.py  (96 lines)
- functions: write_plot, tecplot, paraview

## tiltrotor/bin/su2/bin/SU2/util/polarSweepLib.py  (1213 lines)
- functions: parLocator, stringLocator, readList, readParameter, setContribution, setPolaraType, setVelDir, processAddAngle, updatedControlFile, retrievePhysicalData, fMachIsentropic, extractUy, loadArray, locateSteps, find_index

## tiltrotor/bin/su2/bin/SU2/util/switch.py  (54 lines)
- classes: switch

## tiltrotor/bin/su2/bin/SU2/util/which.py  (58 lines)
- functions: which, is_exe

## tiltrotor/bin/su2/bin/SU2_Nastran/__init__.py  (1 lines)

## tiltrotor/bin/su2/bin/SU2_Nastran/pysu2_nastran.py  (1178 lines)
- classes: ImposedMotionClass, RefSystem, Point, Solver

## tiltrotor/cfd/build_cfd_geometry.py  (61 lines)
- Build a clean watertight wing-body outer-mould-line solid for 3-D CFD.
- functions: build

## tiltrotor/cfd/gen_aircraft_mesh.py  (87 lines)
- 3-D CFD volume mesh around the wing-body OML (gmsh OCC), wall-function
- functions: gen

## tiltrotor/cfd/gen_airfoil_mesh.py  (100 lines)
- Generate a 2-D C/O-mesh around an airfoil with a boundary layer, in SU
- functions: _recluster, gen_mesh

## tiltrotor/cfd/gen_fuselage_axi_mesh.py  (107 lines)
- Axisymmetric mesh of the Haack fuselage (body of revolution) for SU2 R
- functions: _profile, gen

## tiltrotor/cfd/run_airfoil_su2.py  (104 lines)
- Drive a full 2-D airfoil RANS in SU2: mesh -> config -> solve -> parse
- functions: _parse_history, run

## tiltrotor/cfd/dust/tilt_case/tool_model_values.py  (45 lines)
- Corridor / download model values for OUR tiltrotor, for the DUST cross

## tiltrotor/cfd/openfoam/airfoil_transition/genmesh.py  (147 lines)
- Generate a 2-D airfoil mesh for OpenFOAM (single-cell extrusion in z),
- functions: _recluster, _blunt_te, gen_mesh

## tiltrotor/cfd/su2_cases/sd7037_transition/gci.py  (50 lines)
- Grid Convergence Index (GCI) - Roache/ASME V&V-20 mesh-convergence stu
- functions: cd, main

## tiltrotor/cfd/su2_cases/sd7037_transition/summarize.py  (42 lines)
- Summarise the sd7037 transition study: parse each SU2 history + the LM
- functions: final, main

## tiltrotor/scripts/rbdo_compare.py  (34 lines)
- RBDO before/after: baseline vs robust optimizer design — CLOSE THE LOO

## tiltrotor/src/tiltrotor/__init__.py  (24 lines)
- Tiltrotor conceptual-design tool.

## tiltrotor/src/tiltrotor/acoustics.py  (224 lines)
- Far-field rotor-noise estimate — acoustic signature = military detecta
- functions: _isa, _besselj, a_weighting_db, _atm_absorption_db_per_m, acoustic_signature

## tiltrotor/src/tiltrotor/ads33_hover.py  (299 lines)
- ADS-33E-PRF hover / low-speed handling qualities — the RIGHT standard 
- functions: _freq_response, _cross, bandwidth_phase_delay, _design_and_assess_axis, _grade, ads33_hover_handling

## tiltrotor/src/tiltrotor/aero.py  (69 lines)
- Cruise aerodynamics via AeroSandbox AeroBuildup.
- functions: _atmosphere, cruise_polar, cd_at_cl, cruise_drag_and_LD

## tiltrotor/src/tiltrotor/aeroelastic_tailoring.py  (208 lines)
- Aeroelastic tailoring — bend-twist coupling from the composite layup s
- functions: _sign_label, bend_twist_coupling, coupled_GJ_eff, tailoring_sweep

## tiltrotor/src/tiltrotor/aeroelasticity.py  (166 lines)
- Aeroelastic clearance — divergence, control reversal, natural modes, f
- functions: _wing_props, divergence_speed, natural_frequencies, _flutter_state_matrix, flutter_speed, is_aeroelastically_clear, aeroelastic_summary

## tiltrotor/src/tiltrotor/airfoils.py  (35 lines)
- Airfoil resolver — lets a design use a CUSTOM (optimized) section, not
- functions: register, is_custom, resolve

## tiltrotor/src/tiltrotor/analysis_report.py  (101 lines)
- Flight-dynamics analysis charts (PDF) — visualizes the nonlinear trans
- functions: build_analysis_pdf, _build_fig

## tiltrotor/src/tiltrotor/ardupilot.py  (75 lines)
- Generate a starter ArduPilot (QuadPlane/tiltrotor) parameter file.
- functions: _stall_speed, build_param_file

## tiltrotor/src/tiltrotor/battery_mission.py  (137 lines)
- Mission-coupled battery electro-thermal model — SOC, voltage sag, and 
- functions: battery_mission

## tiltrotor/src/tiltrotor/bemt.py  (174 lines)
- Radially-integrated Blade-Element Momentum Theory (BEMT) for the propr
- classes: Prop
- functions: _prandtl_F, bemt_hover, _solve_collective, ideal_vs_linear_blade, prop_bemt

## tiltrotor/src/tiltrotor/blade_structure.py  (275 lines)
- Proprotor BLADE structural dynamics — rotating flap/lag/torsion freque
- functions: blade_dynamics

## tiltrotor/src/tiltrotor/bom.py  (108 lines)
- Phase 4 — Bill of Materials (conceptual parts list + masses).
- classes: BomRow
- functions: compute_bom, bom_total_g

## tiltrotor/src/tiltrotor/cfd.py  (104 lines)
- CFD bridge: run real CFD on the exported geometry, then anchor the fas
- functions: calibrate_drag_margin, write_cfd_recipe

## tiltrotor/src/tiltrotor/cg_envelope.py  (130 lines)
- CG / loading envelope — does the CG stay inside the stability band acr
- functions: cg_envelope

## tiltrotor/src/tiltrotor/composite.py  (255 lines)
- Phase 3+ — ply-level composite check for the carbon spar cap (CLT + Ts
- functions: _Q_material, _Qbar, build_abd, _strain_to_material, _tsai_wu, _max_stress, compute_composite

## tiltrotor/src/tiltrotor/config.py  (190 lines)
- Design inputs, mission, and design-variable definitions.
- classes: TiltConfig, Mission, ObjectiveWeights, MaterialSpec, Bounds, DesignInputs, DesignVars
- functions: validate_inputs

## tiltrotor/src/tiltrotor/control_allocation.py  (287 lines)
- One-rotor-out control-allocation feasibility -- the honest hover verdi
- functions: _quad_spin_signs, hover_effectiveness, _trim_3dof, motor_out_allocation

## tiltrotor/src/tiltrotor/control_design.py  (234 lines)
- Longitudinal stability-augmentation system (SAS) / pitch autopilot des
- functions: _omega_zeta, _lqr_gain, _step_metrics, design_pitch_sas

## tiltrotor/src/tiltrotor/control_schedule.py  (346 lines)
- Gain-SCHEDULED longitudinal (pitch) SAS across the full speed envelope
- functions: _build_plant, _level1_target, _grade_closed_loop, _design_point, _apply_fixed_gains, _monotonic, _same_sign, _envelope_speeds, gain_schedule

## tiltrotor/src/tiltrotor/conversion_corridor.py  (360 lines)
- Conversion corridor — the tiltrotor's defining flight-envelope deliver
- functions: _whirl_flutter_speed, _drag_N, _power_limited_Vmax, conversion_corridor

## tiltrotor/src/tiltrotor/density_altitude.py  (277 lines)
- Hot-day / density-altitude hover performance (PIRT §6 gap closure).
- functions: _T_ISA_K, _rho_ISA, density_actual, density_altitude_m, _hp_fixed_fm, _max_thrust_for_power, _row, hot_day_performance, _row_for

## tiltrotor/src/tiltrotor/dossier.py  (1633 lines)
- DESIGN DOSSIER — the program-level, all-disciplines design report (PDF
- functions: _f, _vcolor, _worse, _table, _banner, _gather, _scorecard, _recommendations, _planform, _page_cover, _vn_plot, _polar_plot, _page_aero, _page_structures, _whirl_progression_plot

## tiltrotor/src/tiltrotor/download_model.py  (139 lines)
- Higher-fidelity HOVER DOWNLOAD (rotor wake pressing on the wing), grou
- functions: _assemble, hover_download, hover_download_xv15

## tiltrotor/src/tiltrotor/dynamic_inflow.py  (217 lines)
- Pitt-Peters DYNAMIC INFLOW — the finite-state rotor inflow lag in hove
- functions: hover_induced_velocity_ms, inflow_time_constant_s, simulate_linearized_inflow, dynamic_inflow_hover

## tiltrotor/src/tiltrotor/electrical.py  (51 lines)
- Electrical power-system spec — wire gauge, connectors, ESC and fuse ra
- functions: _pick_awg, _pick_connector, electrical_spec

## tiltrotor/src/tiltrotor/export.py  (476 lines)
- CAD-ready exports: a dimensioned PDF and airfoil coordinate files.
- functions: airfoil_geo, _wings, geometry_dims, airfoil_dat, _dim_h, _dim_v, _dim_angle, _draw_planform, _draw_airfoil, _draw_assembly, _title_block, _build_figure, _build_assembly_sheet, build_pdf, _stl_triangles

## tiltrotor/src/tiltrotor/failure_modes.py  (68 lines)
- Failure-mode / redundancy analysis — survivability after a single fail
- functions: _cruise_rotor_count, motor_out_analysis

## tiltrotor/src/tiltrotor/fatigue.py  (336 lines)
- Fatigue life of the printed-PLA wing under continuous-turbulence gust 
- functions: _reversals, rainflow_cycles, goodman_equivalent_amplitude, sn_cycles_to_failure, miner_damage, gust_stress_history, fatigue_life

## tiltrotor/src/tiltrotor/fem.py  (143 lines)
- 1-D finite-element cross-check of the analytical beam (structures.py).
- classes: FEMResult
- functions: solve_cantilever_beam, fem_beam

## tiltrotor/src/tiltrotor/fem3d.py  (216 lines)
- 3-D finite-element structural analysis of the wing via CalculiX (in Do
- functions: _mesh_wing_inp, _parse_nodes, _nset, _parse_results, math_vm, _prep, _run_ccx, wing_fem3d, _parse_buckling, wing_buckling

## tiltrotor/src/tiltrotor/fem_shell.py  (397 lines)
- Thin-walled COMPOSITE SHELL FEM of the wing via CalculiX (in Docker).
- functions: _decimated_coords, _section_face, _build_shell_wing, _mesh_skin, _parse_mesh, _classify, _elem_block, _node_block, _materials, _parse_case, _tip_mean_uz, _run_case, wing_fem_shell

## tiltrotor/src/tiltrotor/flight.py  (376 lines)
- Flight-worthiness: control surfaces + VTOL thrust margin.
- functions: _servo_torque_kgcm, _flap_tau, _lift_slope, _grow_to_meet, aileron_roll_check, _wing_cm_ac, elevator_trim_check, rudder_crosswind_check, control_surfaces, hover_thrust_check, battery_power_check, transition_corridor, simulate_transition, flight_checks

## tiltrotor/src/tiltrotor/flight_envelope.py  (268 lines)
- Flight envelope — the certified-style V-n (velocity-load-factor) diagr
- functions: _clmax, _structural_limits, _gust_slope, flight_envelope

## tiltrotor/src/tiltrotor/flightdynamics.py  (150 lines)
- 6-DOF flight-dynamics modal analysis (fixed-wing / cruise mode).
- functions: inertia_tensor, _mode, flight_modes

## tiltrotor/src/tiltrotor/flutter_modal.py  (406 lines)
- Modal flutter analysis grounded in the 3-D FEM.
- functions: theodorsen_C, _pk_state_matrix, _pk_root, _section_props, _parse_frequencies, _parse_tip_modes, _classify_modes, wing_modal, flutter_pk, flutter_summary

## tiltrotor/src/tiltrotor/flutter_shell.py  (278 lines)
- SHELL-based modal flutter — flutter on the REALISTIC thin-walled flexi
- functions: _shell_sections, wing_modal_shell, _verdict, flutter_flexible

## tiltrotor/src/tiltrotor/fsi.py  (179 lines)
- One-way aero->structure coupling (FSI-lite) of the wing via CalculiX (
- functions: _upper_skin_nodes, _elliptic_cloads, wing_fsi

## tiltrotor/src/tiltrotor/fsi_twoway.py  (330 lines)
- Two-way STATIC aeroelastic coupling of the wing (aero <-> structure).
- functions: _ell_share, _station_geometry, _cloads_from_stations, _parse_dat, _elastic_twist, _solve, wing_fsi_twoway

## tiltrotor/src/tiltrotor/geometry.py  (62 lines)
- Turn a `DesignVars` into an AeroSandbox `Airplane`.
- functions: _trapezoid_chords, build_wing, build_airplane

## tiltrotor/src/tiltrotor/ground_resonance.py  (266 lines)
- Ground / air resonance — the Coleman-Feingold mechanical rotor instabi
- functions: _support_frequencies, ground_resonance

## tiltrotor/src/tiltrotor/gust.py  (103 lines)
- Gust response — discrete-gust load factor and a 1-cosine time simulati
- functions: _lift_curve_slope, pratt_gust_load, gust_response_1cosine, gust_summary

## tiltrotor/src/tiltrotor/handling_qualities.py  (189 lines)
- Handling-qualities (flying-qualities) grading — MIL-STD-1797A / MIL-F-
- functions: _level_short_period, _level_phugoid, _level_dutch_roll, _level_spiral, _mode_result, handling_qualities

## tiltrotor/src/tiltrotor/joint_sizing.py  (171 lines)
- Load-derived sizing of the removable wing-to-fuselage joint.
- functions: wing_joint_sizing

## tiltrotor/src/tiltrotor/jsbsim_fdm.py  (247 lines)
- Nonlinear 6-DOF flight simulation via JSBSim — the time-domain flight 
- functions: _derivatives, _aircraft_xml, simulate_flight, _extract_mode, _gust_run, simulate_gust_response

## tiltrotor/src/tiltrotor/layout.py  (245 lines)
- Constraint-driven layout: fuselage box, rotor positions, boom length.
- classes: Tail, Layout
- functions: _optimal_fuselage_L_to_H, compute_tail, fuselage_dims_m, rotor_positions_m, compute_layout, _weight_balance

## tiltrotor/src/tiltrotor/loadcases.py  (70 lines)
- Structural load-case envelope + margin-of-safety table (military subst
- classes: LoadCaseRow
- functions: margin_of_safety_table

## tiltrotor/src/tiltrotor/machupx_analysis.py  (117 lines)
- 3-D nonlinear lifting-line cross-check via MachUpX (USU AeroLab).
- functions: _airfoil_linear_model, _airplane_dict, machupx_cruise

## tiltrotor/src/tiltrotor/mfmc_uq.py  (577 lines)
- Multi-Fidelity Monte Carlo (MFMC) uncertainty quantification.
- functions: optimal_control_variate_coeffs, optimal_sample_ratios, selection_condition_ok, optimal_allocation, estimator_variance, mc_variance_equal_cost, variance_reduction_ratio, estimate_statistics, _nested_mean, mfmc_estimate, hifi_reference_mc, _reynolds_nominal, _mach_nominal, make_airfoil_sampler, make_airfoil_models

## tiltrotor/src/tiltrotor/mission.py  (222 lines)
- Full-design evaluation: hover + cruise, weight closure, feasibility.
- classes: Result
- functions: _n_stopped_rotors, _fuselage_form_drag_CDA, _slung_payload_CDA, _cruise_extra_CDA, evaluate

## tiltrotor/src/tiltrotor/mission_capability.py  (41 lines)
- Mission capability — endurance / loiter with the payload systems runni
- functions: mission_capability

## tiltrotor/src/tiltrotor/model_form.py  (150 lines)
- Model-form (epistemic) uncertainty — how wrong could the MODELS be, as
- functions: _rel, model_form_uncertainty

## tiltrotor/src/tiltrotor/oas_mdo.py  (155 lines)
- Coupled aero-structural optimization of the wing via OpenAeroStruct (O
- functions: _wing_mesh, aerostructural_optimize

## tiltrotor/src/tiltrotor/optimize.py  (334 lines)
- Multi-objective optimization of the continuous planform + rotor size.
- classes: OptResult
- functions: _bounds_vector, _vector_to_dv, _score, _robust_penalty, _constraint_penalty, optimize, compare_designs

## tiltrotor/src/tiltrotor/optimize_adjoint.py  (83 lines)
- Adjoint (gradient-based) wing-shape refinement.
- functions: adjoint_wing_optimize

## tiltrotor/src/tiltrotor/optimize_airfoil.py  (167 lines)
- Airfoil SHAPE optimization by adjoint (CasADi reverse-mode) + NeuralFo
- functions: _squeeze, _cd_at_cl, optimize_airfoil, _xfoil_cd_at, promote_airfoil

## tiltrotor/src/tiltrotor/panelviz.py  (54 lines)
- Full-surface aerodynamic mesh from the Vortex-Lattice Method (no CFD).
- functions: compute_vlm_mesh

## tiltrotor/src/tiltrotor/pareto.py  (91 lines)
- Multi-objective Pareto front over the design's three competing objecti
- classes: ParetoPoint
- functions: _simplex, _dominates, pareto_front, write_pareto_csv

## tiltrotor/src/tiltrotor/partdrawings.py  (392 lines)
- 부품별 검정선 제작도면 (Part fabrication drawings — clean black line art).
- functions: _sheet, _bl, _table, _wing_sheet, _boom_sheet, _shifted, _fuselage_sheet, _tail_sheet, _solid_hulls, _cg_marker, assembly_3view_sheet, build_part_drawings_pdf

## tiltrotor/src/tiltrotor/pbox.py  (464 lines)
- Probability boxes (p-boxes) — honest EPISTEMIC-uncertainty propagation
- classes: PBox
- functions: _cdf_value, _interval_binop, wing_sf_pbox

## tiltrotor/src/tiltrotor/performance.py  (305 lines)
- Payload-range diagram + full-mission performance breakdown.
- functions: _reconstruct_polar, _cruise_power_at_weight, mission_profile, payload_range

## tiltrotor/src/tiltrotor/printing.py  (98 lines)
- 3D-printing export: per-part watertight STL, auto-split to fit the pri
- functions: _individual_solids, _split_for_bed, printable_parts, print_fit_report, export_parts_zip

## tiltrotor/src/tiltrotor/propulsion.py  (180 lines)
- Rotor hover power (momentum theory) and cruise propulsive power.
- functions: figure_of_merit_bemt, hover_power_W, cruise_power_W, _wing_wake_overlap, hover_download_factor, wing_immersed_fraction, _root_tip_chords, rotor_acoustics, rotor_mass_kg

## tiltrotor/src/tiltrotor/reliability.py  (279 lines)
- Reliability-based margin assessment — turn the deterministic pass/fail
- classes: ConstraintReliability
- functions: _constraint_margins, _beta_from_P, reliability_analysis

## tiltrotor/src/tiltrotor/sizing.py  (88 lines)
- (1) Constraint diagram (matching chart) — the standard first sizing st
- classes: SizingResult
- functions: compute_constraint_diagram

## tiltrotor/src/tiltrotor/solid.py  (565 lines)
- Phase 1 — parametric 3D solid via build123d, exported to STEP / STL.
- functions: _section_face, _lofted_surface, _wing, _spar_channel_geom, _spar_rod, _wing_with_channel, _haack, _fus_scale, _ellipse_face, _aileron_boxes, _tail_control_boxes, _wing_root_fairings, _combine_connected, _fuselage, _booms

## tiltrotor/src/tiltrotor/structures.py  (121 lines)
- Phase 3 — conceptual wing structural check (beam model).
- classes: StructResult
- functions: _max_thickness, compute_structures

## tiltrotor/src/tiltrotor/substantiation.py  (225 lines)
- Design substantiation package — the requirements-traceable V&V report.
- functions: _verdict, build_substantiation, write_substantiation_pdf, _build_fig2, _build_fig

## tiltrotor/src/tiltrotor/survivability.py  (279 lines)
- Power-loss survivability — the height-velocity (HV) "dead-man's curve"
- functions: _drag_polar_coeffs, _rotor_energy, power_loss_survivability

## tiltrotor/src/tiltrotor/thermal.py  (243 lines)
- Lumped-parameter (0-D) thermal model for the motor / ESC / battery in 
- functions: _surface_area_m2, _forced_h_cylinder, _time_to_limit_min, thermal_analysis

## tiltrotor/src/tiltrotor/trade_study.py  (481 lines)
- Design-space TRADE STUDY + global sensitivity over the DESIGN variable
- functions: _bounds_of, _default_base_dv, _dv_from_vector, _apply_var, _whirl_margin, _flutter_margin, _system_reliability, _point_metrics, _finite_pairs, _direction, one_at_a_time, _oat_trade_line, _dv_dict, _dir_sign, _guidance

## tiltrotor/src/tiltrotor/turbulence.py  (192 lines)
- Continuous-turbulence gust loads — Dryden PSD atmospheric turbulence m
- functions: dryden_psd_wg, dryden_scale_lengths_m, continuous_turbulence_loads

## tiltrotor/src/tiltrotor/uq.py  (162 lines)
- Uncertainty quantification (UQ) — propagate input uncertainty to the o
- functions: _perturbed_inputs, _sample, _problem, _stats, _analyze, _interactions, uncertainty_analysis, interaction_analysis

## tiltrotor/src/tiltrotor/verify.py  (206 lines)
- High-fidelity re-check of an optimized design with the REAL XFOIL and 
- functions: binaries_available, _full_airplane, _ctrl_airplane, control_effectiveness, _interp_at, verify, _dynamic_stability

## tiltrotor/src/tiltrotor/weight_statement.py  (37 lines)
- Group weight statement — the standard mass breakdown + empty-weight fr
- functions: weight_statement

## tiltrotor/src/tiltrotor/weights.py  (162 lines)
- Mass estimate (conceptual level).
- functions: _ellipsoid_area_m2, printed_fuselage_mass_kg, printed_boom_mass_kg, fuselage_group_mass_kg, _airfoil_props, printed_wing_mass_kg, wing_mass_kg, battery_mass_kg, tail_mass_kg, mtow_kg

## tiltrotor/src/tiltrotor/whirl_assessment.py  (319 lines)
- THE definitive proprotor whirl-flutter verdict — the analyses tied int
- functions: _finite, whirl_assessment

## tiltrotor/src/tiltrotor/whirl_delta3.py  (447 lines)
- Proprotor whirl flutter WITH delta-3 (pitch-flap) coupling — the XV-15
- functions: _flap_pitch_aero_moment, _delta3_matrices, _delta3_state_matrix, _sweep_delta3, whirl_flutter_delta3, delta3_sweep

## tiltrotor/src/tiltrotor/whirl_flutter.py  (359 lines)
- Proprotor WHIRL FLUTTER — the defining tiltrotor aeroelastic instabili
- functions: _pylon_overhang_m, _proprotor_hub_derivatives, _whirl_matrices, _state_matrix, _whirl_direction, whirl_flutter

## tiltrotor/src/tiltrotor/whirl_flutter_flap.py  (394 lines)
- Proprotor whirl flutter WITH rotor flap / gimbal dynamics — a fidelity
- functions: _flap_aero_damping, _flap_pylon_params, _flap_matrices, _flap_state_matrix, whirl_flutter_flap

## tiltrotor/tests/test_acoustics.py  (75 lines)
- Rotor-noise / acoustic-signature tests — run:
- functions: test_acoustic_signature_physical, test_a_weighting_penalizes_low_frequency, test_higher_tip_speed_is_louder

## tiltrotor/tests/test_ads33.py  (100 lines)
- ADS-33E hover handling-qualities tests — run:
- functions: test_phase_delay_tracks_transport_delay, test_bandwidth_definitions_on_known_system, test_vehicle_result_sane, test_tracking_is_stricter_than_general, test_yaw_authority_below_pitch, test_froude_scaling_raises_boundaries

## tiltrotor/tests/test_agard445.py  (165 lines)
- AGARD 445.6 flutter-benchmark harness tests — run:
- functions: test_vstar_definition_reproduces_docs_imperial, test_vstar_definition_reproduces_docs_SI, test_bs_is_root_semichord_not_section, test_frustum_volume_matches_docs, test_mu_bar_consistent_with_mass_rho_volume, test_section_properties_scale_correctly, test_pk_solve_finite_over_band, test_pk_flutter_speed_monotone_in_density, test_vstar_band_monotone_in_r_alpha2, test_M0338_comparison_runs_and_produces_finite_band, test_flutter_frequency_near_measured

## tiltrotor/tests/test_battery_mission.py  (78 lines)
- Mission-coupled battery electro-thermal tests — run:
- functions: _run, test_quadratic_sag_hand_example, test_late_mission_hover_draws_more_current, test_temperature_and_soc_sane, test_isr_load_lowers_end_soc, test_reference_design_passes

## tiltrotor/tests/test_blade.py  (94 lines)
- Proprotor blade structural-dynamics tests — run:
- functions: test_flap_frequency_per_rev_sane, test_southwell_stiffening, test_lag_and_torsion_present, test_centrifugal_tension_large, test_blade_stress_and_safety, test_tip_deflection_reduced_by_rotation

## tiltrotor/tests/test_cg_envelope.py  (85 lines)
- CG / loading-envelope tests — run: .venv/Scripts/python.exe tests/test
- functions: _env, test_nominal_matches_layout_single_source, test_case_directions_physical, test_limits_and_travel_consistent, test_payload_drop_no_longer_destabilizes, test_sm_band_sane

## tiltrotor/tests/test_composite.py  (88 lines)
- Ply-level composite (CLT + Tsai-Wu) tests — run:
- functions: test_abd_shape_and_symmetry, test_failure_indices_finite_and_positive, test_critical_ply_identified, test_ply_safe_at_1g_and_margin_reported, test_load_factor_monotonic

## tiltrotor/tests/test_control.py  (104 lines)
- Pitch-SAS / stability-augmentation tests — run:
- functions: _design, test_sas_improves_short_period, test_gains_finite, test_step_response_well_damped, test_improved_is_bool, test_augmented_cap_in_level1_band, test_lqr_alternative_also_level1

## tiltrotor/tests/test_control_allocation.py  (154 lines)
- One-rotor-out control-allocation tests -- run:
- functions: test_effectiveness_matrix_shape_and_hover_trim_balances, test_all_motors_full_rank_and_trim_in_limits, test_one_out_rank_drops_to_three_every_case, test_one_out_attitude_trim_unique_and_exact, test_one_out_yaw_is_not_controllable, test_verdict_fields_and_reference_numbers_finite, test_spin_signs_are_diagonal_quad_x

## tiltrotor/tests/test_control_surfaces.py  (82 lines)
- Requirement-derived control-surface sizing (flight.py upgrade).
- functions: _cs, test_flap_tau_analytic_endpoints, test_default_design_meets_all_requirements, test_requirement_grows_chord_when_guideline_short, test_cut_dimensions_positive_and_physical, test_elevator_excursion_not_double_counting_cruise_trim

## tiltrotor/tests/test_corridor.py  (92 lines)
- Conversion-corridor tests — run: .venv/Scripts/python.exe tests/test_c
- functions: test_corridor_arrays_and_edges, test_corridor_low_edge_rises_toward_airplane, test_corridor_exists_and_narrowest_reported, test_corridor_custom_tilts

## tiltrotor/tests/test_delta3.py  (117 lines)
- Delta-3 (pitch-flap coupling) whirl-flutter tests.
- functions: _setup, test_delta3_returns_finite_positive_speed, test_delta3_zero_reproduces_flap_baseline, test_negative_delta3_stabilises, test_sweep_all_finite_and_monotonic, test_best_delta3_identified, test_min_delta3_that_clears

## tiltrotor/tests/test_density_altitude.py  (125 lines)
- Hot-day / density-altitude hover-performance tests — run:
- functions: test_isa_sl_reproduces_sized_hover_power_exactly, test_hover_power_up_margin_down_with_T_and_h, test_density_35C_sea_level_matches_hand_calc, test_verdict_fields_present_and_finite, test_limiting_condition_fires_on_c_rate

## tiltrotor/tests/test_dossier.py  (57 lines)
- Design-dossier PDF smoke test — run:
- functions: test_dossier_pdf, test_dossier_scorecard_and_verdict

## tiltrotor/tests/test_download.py  (136 lines)
- Hover-download (rotor wake on wing) tests for the literature-grounded 
- functions: test_wake_dynamic_pressure_derivation, test_xv15_download_in_published_band, test_quad_much_smaller_than_xv15, test_fountain_zero_without_centerline_overlap, test_fountain_active_for_side_by_side, test_download_monotonic_in_immersed_area, test_backward_compat_unchanged, test_all_outputs_finite_and_sane

## tiltrotor/tests/test_dynamic_inflow.py  (95 lines)
- Pitt-Peters dynamic-inflow (hover uniform state) tests — run:
- functions: test_tau_lambda_formula_hand_value, test_tau_lambda_decreases_with_disk_loading, test_ode_steady_state_recovers_momentum_inflow, test_effective_lag_is_series_sum_and_larger, test_reference_design_all_finite_positive

## tiltrotor/tests/test_envelope.py  (103 lines)
- Flight-envelope (V-n diagram) tests — run:
- functions: _env, test_speeds_ordered, test_load_factors_within_structural_limits, test_gust_lines_finite, test_maneuver_boundary_sane, test_aeroelastic_clearance_and_binding, test_envelope_ok_is_bool

## tiltrotor/tests/test_fatigue.py  (136 lines)
- Fatigue-life (rainflow + Goodman + Ezeh-Susmel S-N + Miner) tests — ru
- functions: test_rainflow_astm_e1049, test_miner_constant_amplitude_matches_analytic, test_goodman_tensile_mean_reduces_life, test_doubling_amplitude_strongly_reduces_life, test_reference_design_finite_positive_life, test_life_reproducible_and_seed_sensitive, test_severe_turbulence_shortens_life

## tiltrotor/tests/test_fem_shell.py  (64 lines)
- Thin-walled composite-shell wing FEM test — run:
- functions: test_fem_shell_more_flexible_than_solid

## tiltrotor/tests/test_flutter.py  (99 lines)
- Modal flutter tests — run: .venv/Scripts/python.exe tests/test_flutter
- functions: test_theodorsen_limits, test_flutter_pk_fallback, test_flutter_pk_frequencies_change_speed, test_wing_modal_and_flutter

## tiltrotor/tests/test_flutter_shell.py  (110 lines)
- SHELL-modal flutter tests — run: .venv/Scripts/python.exe tests/test_f
- functions: _finite_pos, test_wing_modal_shell_frequencies, test_flutter_flexible_lower_than_solid

## tiltrotor/tests/test_fsi.py  (59 lines)
- FSI-lite test — run: .venv/Scripts/python.exe tests/test_fsi.py
- functions: test_wing_fsi_elliptic_vs_uniform

## tiltrotor/tests/test_fsi_twoway.py  (56 lines)
- Two-way static-aeroelastic FSI test —
- functions: test_fsi_twoway

## tiltrotor/tests/test_ground_resonance.py  (97 lines)
- Ground / air (Coleman-Feingold) resonance screen tests.
- functions: _finite_pos, test_ground_resonance_basic, test_stiff_inplane_is_immune, test_coalescence_diagram_shape

## tiltrotor/tests/test_handling.py  (87 lines)
- Handling-qualities tests — run: .venv/Scripts/python.exe tests/test_ha
- functions: _grade, test_cap_positive, test_every_mode_has_a_level, test_overall_verdict_is_bool, test_unavailable_is_graceful

## tiltrotor/tests/test_joint_sizing.py  (90 lines)
- Wing-joint load-derived sizing tests — run:
- functions: _sz, test_root_loads_match_structures_relations, test_every_dimension_is_finite_and_positive, test_spar_engagement_meets_bending_with_SF, test_pin_and_bolt_have_positive_margin_and_named_driver, test_heavier_design_needs_more_spar_engagement

## tiltrotor/tests/test_mfmc.py  (202 lines)
- Multi-Fidelity Monte Carlo (MFMC) UQ tests
- functions: _synthetic_models, _synthetic_sampler, test_synthetic_alpha_and_ratios_match_hand_math, test_synthetic_variance_formula_matches_empirical, test_synthetic_degrades_to_mc_when_uncorrelated, _airfoil_setup, test_airfoil_mfmc_unbiased_and_reduces_variance

## tiltrotor/tests/test_mms_beam.py  (118 lines)
- MMS (Method of Manufactured Solutions) code verification of the beam F
- functions: w_ms1, w_ms2, _tip_error_ms1, test_ms1_hand_value, test_ms1_converges_to_manufactured_solution, test_ms1_observed_order_of_accuracy, test_ms2_nodal_superconvergence_exact, test_refactor_did_not_change_fem_beam

## tiltrotor/tests/test_model_form.py  (59 lines)
- Model-form (epistemic) uncertainty tests — run:
- functions: test_rel_discrepancy_definition, test_bands_have_floor_and_evidence, test_structures_pair_present_and_consistent, test_flutter_model_form_finding_is_reported

## tiltrotor/tests/test_pbox.py  (197 lines)
- Probability-box (epistemic-uncertainty) tests — run:
- functions: test_degenerate_reproduces_normal_quantiles, test_pure_interval_prob_below_definition, test_parametric_normal_corner_matches_bruteforce, test_monotone_propagation_increasing_exact, test_monotone_propagation_decreasing_swaps, test_envelope_ordering_invariant_everywhere, test_parametric_normal_prob_below_matches_corner_envelope, test_wing_sf_pbox_reference_design, test_wing_sf_pbox_widening_ignorance_is_monotone

## tiltrotor/tests/test_performance.py  (108 lines)
- Fast tests for performance.py — run: .venv/Scripts/python.exe tests/te
- functions: _finite, test_mission_profile_energy_and_soc, test_mission_profile_fits_with_reserve_when_flight_only, test_mission_profile_isr_eats_reserve, test_payload_range_curves_monotone, test_payload_range_named_points, test_payload_range_custom_payloads

## tiltrotor/tests/test_rbdo.py  (92 lines)
- RBDO robust-optimizer tests — run: .venv/Scripts/python.exe tests/test
- functions: _designs, _safety_factor, _survivable_gust, _whirl_margin, test_robust_returns_feasible_design, test_robust_clears_whirl_flutter, test_robust_buffers_structural_and_gust_margins, test_robust_improves_system_reliability

## tiltrotor/tests/test_reliability.py  (102 lines)
- Reliability-based margin assessment tests — run:
- functions: _run, test_return_dict_has_expected_keys, test_probabilities_in_unit_interval, test_beta_is_finite_and_consistent_with_P, test_governing_is_least_reliable, test_system_reliability_bounded_and_le_marginals, test_infeasible_counted_and_bounded

## tiltrotor/tests/test_schedule.py  (119 lines)
- Gain-scheduled pitch-SAS tests — run: .venv/Scripts/python.exe tests/t
- functions: _schedule, test_schedule_has_points_and_finite_gains, test_augmentation_never_worse_than_bare, test_schedule_is_smooth_and_level1, test_scheduling_beats_fixed_cruise_gains, test_closed_loop_step_is_well_damped

## tiltrotor/tests/test_smoke.py  (555 lines)
- Fast smoke tests — run: .venv/Scripts/python.exe tests/test_smoke.py
- functions: test_geometry_area_matches, test_both_tilt_configs_feasible, test_front2_costs_more_than_all4, test_weight_balance, test_layout_hover_balanced, test_tail_gives_target_static_margin, test_verify_matches_fast_within_reason, test_structures_sane, test_transition_and_climb_modeled, test_constraint_diagram, test_bom_total_near_mtow, test_solid_builds_and_exports, test_structure_calibration_scales_mtow, test_ardupilot_param_file, test_vlm_full_mesh

## tiltrotor/tests/test_solution_verification.py  (78 lines)
- Solution-verification property tests for the FSI coupling (punch list 
- functions: _run, test_relax_zero_consistency_coupled_equals_oneway, test_relax_half_contracts_and_converges

## tiltrotor/tests/test_survivability.py  (77 lines)
- Power-loss survivability tests — run:
- functions: _finite, test_power_loss_survivability

## tiltrotor/tests/test_tailoring.py  (68 lines)
- Aeroelastic-tailoring tests — run: .venv/Scripts/python.exe tests/test
- functions: test_psi_bounded_and_zero_for_symmetric_crossply, test_psi_sign_flips_with_ply_rotation, test_sweep_all_divergence_positive_and_bounded_psi, test_sweep_best_beats_baseline_and_sign_trend

## tiltrotor/tests/test_thermal.py  (94 lines)
- Thermal-model tests — run: .venv/Scripts/python.exe tests/test_thermal
- functions: _analyze, test_temperatures_are_physical, test_limiting_component_identified, test_motor_hotter_than_esc, test_thermal_ok_is_bool, test_hover_thermal_limit_reported, test_prop_wash_cools_motor

## tiltrotor/tests/test_trade_study.py  (165 lines)
- Design-space trade-study + global-sensitivity tests — run:
- functions: _oat, _sens, test_oat_returns_nonempty_sweep_for_each_variable, test_oat_metrics_present_and_finite_on_feasible_points, test_oat_directions_and_trade_present, test_oat_bigger_rotor_lowers_whirl_margin, test_sens_returns_dominant_driver_per_metric, test_sens_indices_finite_and_ranked, test_sens_guidance_block_and_counts, test_sens_reproducible

## tiltrotor/tests/test_turbulence.py  (134 lines)
- Continuous-turbulence (Dryden PSD) gust-load tests — run:
- functions: test_psd_integrates_to_variance, test_psd_variance_trapezoid_converges, test_sigma_n_scales_linearly_with_sigma_w, test_closed_form_matches_numerical_integration, test_sigma_n_increases_with_airspeed, test_wing_loading_sensitivity_direction, test_dynamic_alleviation_reduces_load, test_severity_bands_ordered, test_all_outputs_finite_and_positive

## tiltrotor/tests/test_uq_interactions.py  (159 lines)
- Second-order (interaction) Sobol tests — run:
- functions: test_analytic_interaction_matches_derivation, test_additive_function_has_no_resolved_interactions, test_vehicle_second_order_finite_and_consistent, test_vehicle_additivity_diagnostics_present, test_backward_compatible_default_off

## tiltrotor/tests/test_verification_suite.py  (133 lines)
- Formal verification suite, part 2 — analytic benchmarks & solution ver
- functions: test_clt_single_ply_exact, test_clt_90deg_rotation_swaps_axes, test_clt_rotation_invariant, test_clt_symmetric_stackup_B_zero_D_posdef, test_whirl_hub_derivative_integration_converges, test_bemt_fm_limit_cd0_zero, test_hover_power_closed_form_hand_value

## tiltrotor/tests/test_weights.py  (89 lines)
- Physical fuselage-group mass tests — run:
- functions: _dims, test_pod_and_boom_masses_positive, test_group_responds_to_pod_size, test_group_cross_checks_legacy_fraction, test_mtow_uses_physical_fuselage_and_stays_feasible, test_mtow_fixed_term_no_circularity

## tiltrotor/tests/test_whirl.py  (106 lines)
- Proprotor whirl-flutter tests — run: .venv/Scripts/python.exe tests/te
- functions: _run, test_whirl_flutter_returns_valid_speed, test_whirl_frequency_positive, test_stable_at_low_speed, test_whirl_direction_reported, test_clearance_is_boolean_and_consistent, test_margins_and_envelope_sane, test_no_flutter_flag_when_range_truncated, test_softer_wing_lowers_flutter_speed

## tiltrotor/tests/test_whirl_assessment.py  (82 lines)
- Whirl-flutter assessment tests — run: .venv/Scripts/python.exe tests/t
- functions: test_real_nu_beats_assumed_nu, test_five_cases_finite_and_positive, test_governing_case_and_verdict, test_delta3_helps_monotonically

## tiltrotor/tests/test_whirl_flap.py  (94 lines)
- Whirl flutter WITH rotor flap / gimbal dynamics — run:
- functions: _run, test_flap_flutter_found_and_physical, test_stable_at_low_speed, test_flap_and_rigid_same_order, test_flap_frequency_reported, test_gimbal_stiffness_raises_flutter_speed, test_clearance_consistent_with_margin

## tiltrotor/tests/test_whirl_rbdo.py  (92 lines)
- FLAP whirl-flutter RBDO tests — run: .venv/Scripts/python.exe tests/te
- functions: _designs, _flap_margin, test_default_path_unchanged_and_feasible, test_robust_returns_feasible_design, test_robust_improves_flap_whirl_margin, test_flap_whirl_box_ceiling_is_honest

## tiltrotor/tools/download_solvers.py  (41 lines)
- Download the XFOIL and AVL binaries into <repo>/bin/ (Windows x64).
- functions: _get, main

## tiltrotor/validation/validate.py  (106 lines)
- Validation of the tool against real data.
- functions: validate_airfoil, validate_dtu, validate_quadplane, validate_weight_fractions

## tiltrotor/validation/validate_agard445.py  (336 lines)
- VALIDATION against the AGARD 445.6 weakened-wing flutter benchmark.
- functions: frustum_volume_ft3, vstar, section_properties, pk_flutter_speed, flutter_vstar_band, _verdict, report_point, main

## tiltrotor/validation/validate_hover_curve.py  (96 lines)
- Full-curve hover-FM validation: the tool's BEMT vs three PUBLIC propro
- functions: tool_fm, compare, main

## tiltrotor/validation/validate_uiuc_jsweep.py  (44 lines)
- UIUC J-sweep cruise-efficiency validation (punch list A5 harness).
- functions: main

## tiltrotor/validation/validate_uiuc_props.py  (114 lines)
- UIUC propeller static-data validation: the tool's BEMT FM at the SMALL
- functions: thrust_weighted_sigma, main

## tiltrotor/validation/validate_xv15.py  (694 lines)
- VALIDATION against a real, flight-proven tiltrotor: NASA/Bell XV-15 (+
- functions: _pct, row, build_xv15, check_geometry_and_speed, check_figure_of_merit, check_blade_frequencies, check_whirl_endtoend, check_whirl_core, check_flap_model, check_weights, check_v22, check_disk_and_power_loading, check_download, check_cruise, check_nondimensionals
