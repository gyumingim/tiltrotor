# 설계 파라미터 의존그래프 (PDG) — 게이트 보고서

> 이 문서와 `car/outputs/pdg_report.json` 은 **캐시다**. 매 실행 `car/src/ev/`
> 39개 모듈을 AST 로 다시 읽어 전량 재유도하며, 사람이 손으로 관리하는 입력은
> `car/src/ev/pdg/registry.json`(무엇이 같은 물리량인가) 하나뿐이다.
> 생성: `python car/src/ev/pdg/gate.py`

## 그래프 규모

| 노드 | 수 | 엣지 | 수 |
|---|---|---|---|
| const (모듈수준 UPPER 대입) | 620 | defines (module→const) | 620 |
| module (car/src/ev/*.py) | 39 | member_of (const→quantity) | 22 |
| req (requirements.json) | 39 | retires (quantity→폐기값) | 2 |
| check (checks + result_probe) | 9 | verifies (req→check) | 46 |
| quantity (registry 등가클래스) | 7 | evidences (req→const\|module\|artifact) | 137 |
| artifact (매니페스트 등재 / 실재) | 19 / 240 | ran (check→validation_runs) | 9 |

정적평가 커버리지 **91.6%** (568/620) — `ast.literal_eval` 단독 77.9% 대비 +13.7%p. 그중 수치 스칼라 442개.

실행 1.429s (파싱 0.499s + 평가 0.003s). 무거운 패키지 임포트: **0개** — OCC 가 OOM 으로 죽어도 이 게이트는 돈다.

`content_sha256` = `f528657b2f59c64d0c85cac6cbb30b5baa100910fb48cb5738f3153b02737810`

이 문서에서 **벽시계(위 실행시간 줄)를 뺀 전량**이 저 해시로 잠겨 있다. 캐시를
지우고 다시 돌리면 해시가 같아야 한다 — 그것이 '이 문서는 진실원천이 아니라
유도 결과'라는 주장의 증명이다. `gate.py --verify-determinism` 이 매번 확인한다.

## 게이트 판정 (래칫: 위반 <= 기준선이면 WARN, 초과하면 FAIL)

| # | 무엇을 세는가 | 위반 | 기준선 | 판정 |
|---|---|---|---|---|
| G1 | 물리량 1개 = 선언 1곳 (초과 선언 사이트 수) | 13 | 13 | WARN |
| G2 | 같은 물리량 = 같은 값 (canonical 과 갈린 멤버 수) | 2 | 2 | WARN |
| G3 | 폐기값이 코드에 남아 있지 않다 | 0 | 0 | PASS |
| G4 | verified REQ 는 검사를 가진다 | 4 | 4 | WARN |
| G5 | 검사 1종에 REQ 가 몰리지 않는다 (<=8) | 2 | 2 | WARN |
| G6 | verified REQ 의 검사는 이번 런에서 실행됐다 | 0 | 0 | PASS |
| G7 | 산문이 인용한 값 = 실제 값 | 1 | 1 | WARN |

총 위반 **22건**. `--strict` 는 전 게이트 0 을 요구한다(현재는 실패한다 — 그게 정직한 상태다).

## 위반 상세 (파일::라인)

### G1 — 물리량 1개 = 선언 1곳 (초과 선언 사이트 수) (13건)

| 위치 | 심볼 | 실측 | 요구 | 사유 |
|---|---|---|---|---|
| `car/src/ev/suspension3d.py:93` | `suspension3d.DESIGN_MASS_KG` | 3선언 | 1선언(canonical driveline_pla.M_TOTAL_KG) | 물리량 'design_mass' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/powertrain3d.py:65` | `powertrain3d.TIRE_M_TOTAL` | 3선언 | 1선언(canonical driveline_pla.M_TOTAL_KG) | 물리량 'design_mass' 중복 선언. 타이어 사이징 총질량 - 같은 물리량인데 200kg 로 갈라져 있다 |
| `car/src/ev/vehicle.py:15` | `vehicle.G` | 5선언 | 1선언(canonical driveline_pla.G_ACC) | 물리량 'gravity' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/brake_thermal.py:21` | `brake_thermal.G` | 5선언 | 1선언(canonical driveline_pla.G_ACC) | 물리량 'gravity' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/fea_frame.py:69` | `fea_frame.G` | 5선언 | 1선언(canonical driveline_pla.G_ACC) | 물리량 'gravity' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/fea_frame_full.py:79` | `fea_frame_full.G` | 5선언 | 1선언(canonical driveline_pla.G_ACC) | 물리량 'gravity' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/suspension3d.py:97` | `suspension3d.MU_TIRE` | 2선언 | 1선언(canonical driveline_pla.MU_TIRE) | 물리량 'mu_tire' 중복 선언. 주석이 '결정 2와 동일 값'이라고 적혀 있다 = import 였어야 한다 |
| `car/src/ev/fea_frame_full.py:66` | `fea_frame_full.YIELD` | 3선언 | 1선언(canonical frame3d.AL_YIELD) | 물리량 'al_yield' 중복 선언. 주석이 'matches frame3d.AL_YIELD' 라고 적혀 있다 = import 였어야 한다 |
| `car/src/ev/fea_frame.py:50` | `fea_frame.YIELD` | 3선언 | 1선언(canonical frame3d.AL_YIELD) | 물리량 'al_yield' 중복 선언. 145 = 전형치. frame3d 가 보수적 110 으로 내렸는데 따라오지 않았다 -> G2 위반의 실체 |
| `car/src/ev/fea_frame.py:70` | `fea_frame.DYN` | 3선언 | 1선언(canonical suspension3d.DYN) | 물리량 'dyn_factor' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/fea_frame_full.py:80` | `fea_frame_full.DYN` | 3선언 | 1선언(canonical suspension3d.DYN) | 물리량 'dyn_factor' 중복 선언. canonical 을 import/유도하라 |
| `car/src/ev/differential_kin.py:24` | `differential_kin.WHEEL_DIA_M` | 2선언 | 1선언(canonical assembly.WHEEL_DIA) | 물리량 'wheel_dia' 중복 선언. 단위만 다른 같은 값(m). scale 로 정규화해 값 불일치(G2)와 선언 중복(G1)을 분리해 본다 |
| `car/src/ev/spec_sheet.py:76` | `spec_sheet.PACK` | 2선언 | 1선언(canonical vehicle.COTS_PACK) | 물리량 'pack_voltage' 중복 선언. 스펙시트가 팩 카탈로그를 다시 적는다 |

### G2 — 같은 물리량 = 같은 값 (canonical 과 갈린 멤버 수) (2건)

| 위치 | 심볼 | 실측 | 요구 | 사유 |
|---|---|---|---|---|
| `car/src/ev/powertrain3d.py:65` | `powertrain3d.TIRE_M_TOTAL` | 200 | 150 (= driveline_pla.M_TOTAL_KG) | 물리량 'design_mass' 값 불일치 [kg]. 타이어 사이징 총질량 - 같은 물리량인데 200kg 로 갈라져 있다 |
| `car/src/ev/fea_frame.py:50` | `fea_frame.YIELD` | 145 | 110 (= frame3d.AL_YIELD) | 물리량 'al_yield' 값 불일치 [MPa]. 145 = 전형치. frame3d 가 보수적 110 으로 내렸는데 따라오지 않았다 -> G2 위반의 실체 |

### G4 — verified REQ 는 검사를 가진다 (4건)

| 위치 | 심볼 | 실측 | 요구 | 사유 |
|---|---|---|---|---|
| `car/requirements.json` | `req~hub-bearing~1` | checks=[] status=verified | checks>=1 | 검증됐다고 표시했는데 그것을 재현할 검사가 없다: 차동 사이드기어(허브) 베어링은 6814 (보어 70 / 외경 90 / 폭 10 mm) 로 shall. |
| `car/requirements.json` | `req~oversize-split~1` | checks=[] status=verified | checks>=1 | 검증됐다고 표시했는데 그것을 재현할 검사가 없다: 베드를 초과하는 모든 부품은 볼트 + 정합 도웰을 갖춘 분할설계를 제공 shall. |
| `car/requirements.json` | `req~print-conditions~1` | checks=[] status=verified | checks>=1 | 검증됐다고 표시했는데 그것을 재현할 검사가 없다: 기어·토크 전달 부품은 채움 100%(SOLID 등급)로, 기어축을 빌드 Z 축과 평행하게 눕혀서 출력 shall. |
| `car/requirements.json` | `req~regen-manifest~1` | checks=[] status=verified | checks>=1 | 검증됐다고 표시했는데 그것을 재현할 검사가 없다: 배포 산출물(스펙시트·BOM·V&V·렌더·사이트)은 재생성 파이프라인 1회 실행으로 전량 갱신되고, 매니페스트 sha256 이 |

### G5 — 검사 1종에 REQ 가 몰리지 않는다 (<=8) (2건)

| 위치 | 심볼 | 실측 | 요구 | 사유 |
|---|---|---|---|---|
| `car/requirements.json` | `suite:test_ev` | 12 REQ | <=8 REQ | 검사 1종이 REQ 12건의 유일한 근거다 - 그 검사가 죽으면 12건이 한꺼번에 근거를 잃는다 |
| `car/requirements.json` | `suite:test_geom3d` | 12 REQ | <=8 REQ | 검사 1종이 REQ 12건의 유일한 근거다 - 그 검사가 죽으면 12건이 한꺼번에 근거를 잃는다 |

### G7 — 산문이 인용한 값 = 실제 값 (1건)

| 위치 | 심볼 | 실측 | 요구 | 사유 |
|---|---|---|---|---|
| `car/src/ev/powertrain3d.py:1118` | `vehicle.INFILL_TIRE` | 0.35 | 1 | [string] 산문이 옛 값을 인용한다: " [정직] vehicle.INFILL_TIRE = 0.35 는 이 설계에 **더 이상 맞지 않는다**" |

## 등가클래스 (registry.json)

| 물리량 | 단위 | canonical | 선언 | 별칭 | 정적값 | 폐기값 |
|---|---|---|---|---|---|---|
| design_mass | kg | `driveline_pla.M_TOTAL_KG` | 3 | 2 | 150, 200 | 337 |
| gravity | m/s^2 | `driveline_pla.G_ACC` | 5 | 0 | 9.81 | - |
| mu_tire | - | `driveline_pla.MU_TIRE` | 2 | 0 | 0.75 | - |
| al_yield | MPa | `frame3d.AL_YIELD` | 3 | 0 | 110, 145 | - |
| dyn_factor | - | `suspension3d.DYN` | 3 | 0 | 2 | - |
| wheel_dia | mm | `assembly.WHEEL_DIA` | 2 | 0 | 450 | - |
| pack_voltage | V | `vehicle.COTS_PACK` | 2 | 0 | 48 | 72 |

`선언` 은 값을 스스로 정하는 곳, `별칭` 은 canonical 을 (전이적으로) 참조만 하는
곳이다. 중복을 `import`/유도로 바꾸면 선언이 별칭으로 내려가고 G1 이 그만큼 준다.

폐기값 감시는 **청산 증명**이기도 하다: 히트 0 이면 그 값이 코드에서 사라졌다는
것을 매 실행 재확인한 것이다(예: 72V → 48V 개정).

## 레지스트리 후보 (사람이 채울 큐 — 자동 등재하지 않는다)

`detect.comment_pointing()`: 수치 리터럴 상수인데 주석이 **다른 ev 모듈**을 지목하는 곳 **42건 / 16모듈**. 전부가 중복은 아니다(`0.6 x 640` 같은 유도 근거도 여기 걸린다) — 물리를 아는 사람이 골라 `registry.json` 으로 옮겨라.

| 위치 | 심볼 | 값 | 지목 모듈 | 주석 |
|---|---|---|---|---|
| `car/src/ev/assembly.py:34` | `AXLE_CLEAR` | 150 | frame3d | frame3d._segments 와 동일(전축 크로스 오프셋) |
| `car/src/ev/assembly.py:40` | `N_PACKS` | 1 | subsystems3d,vehicle | 트레이 하면이 척추 상면(Z_TOP)에 앉는다는 조건이 높이를 유일하게 정한다: / BAT_DZ = Z_TOP - spine_top_dz |
| `car/src/ev/bodyshell3d.py:31` | `SEG_MAX` | 246 | gearbox_spur3d | ===================== 분할(베드핏) 파라미터 ===================== / BED 는 gearbox_spu |
| `car/src/ev/differential3d.py:101` | `BEVEL_WIDTH_FRAC` | 0.3 | spec_sheet | ===================== 공정/체결 상수 (하중값·설계치수는 전부 derive()에서 온다) ======= / 이폭 b = |
| `car/src/ev/differential3d.py:411` | `GB_CAGE_BOLT_D` | 6.5 | gearbox_spur3d | gearbox_spur3d.build_gearbox 의 최종기어 케이지 플랜지와 **같은 값**(복기 금지) |
| `car/src/ev/differential3d.py:411` | `GB_CAGE_N` | 6 | gearbox_spur3d | gearbox_spur3d.build_gearbox 의 최종기어 케이지 플랜지와 **같은 값**(복기 금지) |
| `car/src/ev/differential3d.py:411` | `GB_CAGE_PCD` | 130 | gearbox_spur3d | gearbox_spur3d.build_gearbox 의 최종기어 케이지 플랜지와 **같은 값**(복기 금지) |
| `car/src/ev/differential_kin.py:22` | `M_GEO` | 5 | differential3d | differential3d.py 하드코딩 모듈(형상 생성 기준) |
| `car/src/ev/differential_kin.py:24` | `WHEEL_DIA_M` | 0.45 | driveline_pla | 휠 지름 [m] (driveline_pla 기본) |
| `car/src/ev/differential_kin.py:19` | `Z_SIDE` | 24 | differential3d | ---- 기준 형상 (differential3d.py 기본값) ---- / 사이드기어(액슬 2개) 잇수 |
| `car/src/ev/driveline_pla.py:81` | `KF_EXT` | 2.09 | fea_gear | 외접 스퍼/헤링본 메시 전용 (2026-07-31 fea_gear 스윕 실측): |
| `car/src/ev/driveline_pla.py:98` | `ROOT_FILLET_PER_M` | 0.5 | fea_gear,gears3d,parts_export,spec_sheet | 0.50*m 은 1.3mm 랜드를 남기는 '인쇄할 가치가 있는 최대 필렛'. / 소비처(전부 import, 복기 금지): gears3d. |
| `car/src/ev/fea_frame_full.py:85` | `I_REAL` | 1.539e+06 | frame3d | real T-slot 8080 strong-axis I [mm^4] (frame3d PROFILES) |
| `car/src/ev/fea_frame_full.py:66` | `YIELD` | 110 | frame3d | 6063-T5 min yield [MPa] (matches frame3d AL_YIELD) |
| `car/src/ev/frame3d.py:23` | `AXLE_Z_REF` | 225 | assembly,suspension3d | frame3d 는 '프레임 로컬'(척추 중심 0)로 형상을 만들고 assembly 가 +AXLE_Z 올려 놓는다. / 그런데 프레임의 소 |
| `car/src/ev/frame3d.py:80` | `CROSS_LOAD_Y` | 460 | suspension3d | 아웃보드 타워 발 Y (= suspension3d.tower_nodes foot_y[0]) |
| `car/src/ev/frame3d.py:139` | `SLOT_LIP_T` | 2 | joints | T슬롯 립(체결면 벽) 두께 [mm]. 40/80계열 벤더 단면도 전형값(문헌라벨). / 본 3D 프로파일 단면은 '솔리드 근사'라 모델 |
| `car/src/ev/parts_export.py:64` | `PANEL_F` | 0.15 | vehicle | 채움 설정. 벽·상하면이 이미 상당 부피를 채우므로 '채움%' 보다 크다. / [PANEL/TIRE/TPU_SOLID] 3D 솔리드가 * |
| `car/src/ev/parts_export.py:65` | `TIRE_F` | 1 | vehicle | 1.00 — V스포크 에어리스(형상으로 비움). vehicle.py 소유 |
| `car/src/ev/parts_export.py:66` | `TPU_SOLID_F` | 1 | vehicle | 1.00 — TPU 부츠/스프링블록은 실물 솔리드. vehicle.py 소유 |
| `car/src/ev/powertrain3d.py:133` | `LUG_PILOT_FIT` | 0.3 | suspension3d | (suspension3d.SPINDLE_R 는 하중이 푸는 값)이 이 안에 살 두께 3mm 를 남기고 / 들어가야 한다. suspensi |
| `car/src/ev/powertrain3d.py:142` | `LUG_STEEL_TAU` | 384 | suspension3d | 주차 드럼/밴드(전륜)가 휠 안쪽 축방향 -23mm 부터 들어오므로 스포크가 그 자리를 / 비켜야 한다. suspension3d.hub_ |
| `car/src/ev/powertrain3d.py:102` | `RIM_RELIEF_W` | 14 | suspension3d | 전륜 주차 캠 레버(suspension3d, 최대반경 ~144, 축방향으로 림 안쪽 면을 10mm 넘어 / 들어온다)가 종전엔 R157  |
| `car/src/ev/powertrain3d.py:64` | `TIRE_RHO_TPU` | 0.00121 | vehicle | TPU 밀도 [g/mm3] — vehicle.DENSITY["tpu"] 와 동일(assert 감시) |
| `car/src/ev/powertrain3d.py:93` | `WHEEL_WIDTH` | 65 | assembly | 휠 폭 [mm] — 타이어 폭이 유일 선언(assembly/trellis 가 import) |
| `car/src/ev/spec_sheet.py:61` | `QUILL_CLEARANCE` | 4 | gearbox_spur3d | 출력 퀼(중공축) 내경 여유. 출처: gearbox_spur3d.build_gearbox / quill_id = axle_bore_d + |
| `car/src/ev/spec_sheet.py:46` | `ROOT_FILLET_PER_M` | 0.5 | driveline_pla,fea_gear,parts_export | 프린트 필수조건: 기어 루트필렛. **선언이 아니라 import 다** (req~single-source~1): / 단일진실원천은 dri |
| `car/src/ev/steering_kin.py:30` | `L_M` | 2.1 | vehicle | ---- 차량 상수 (vehicle.py steering(): L=length-0.9, t=width-0.25) ---- / 휠베이스 [ |
| `car/src/ev/steering_kin.py:32` | `R_STATED_M` | 4.2 | vehicle | vehicle.py 명시 회전반경 [m] (설계 목표) |
| `car/src/ev/subsystems3d.py:740` | `PACK_BUMP_G` | 3 | joints | 과도(범프/리바운드) 배수 — joints.J6 이 인용하는 값 |
| `car/src/ev/subsystems3d.py:745` | `PACK_SPINE_HALF_W` | 40 | frame3d | AL8080 척추 반폭(frame3d.SPINE_HALF_W 와 같은 값) |
| `car/src/ev/suspension3d.py:184` | `CROSS_TOP_DZ` | 40 | frame3d | 전축 크로스/척추 상면 Z - 휠축 Z (frame3d 단일 선언) |
| `car/src/ev/suspension3d.py:358` | `FILLET_R` | 3 | frame3d | 프로파일 외곽 라운드 (frame3d.profile_face: fillet r=3) |
| `car/src/ev/suspension3d.py:191` | `SADDLE_TOP_Z_REF` | 281 | assembly,frame3d | 새들 상면 Z 는 '호출부(assembly)가 주는 값'이고 frame3d 가 유일 선언이다 - SADDLE["t"] / 가 두꺼워지면( |
| `car/src/ev/suspension3d.py:317` | `SLOT_D` | 6 | frame3d | frame3d 는 이 값을 상수로 노출하지 않고 함수 안 리터럴로 갖고 있다(그 파일은 본 / 세션 소유가 아니라 상수화하지 않았다).  |
| `car/src/ev/suspension3d.py:317` | `SLOT_W` | 8 | frame3d | frame3d 는 이 값을 상수로 노출하지 않고 함수 안 리터럴로 갖고 있다(그 파일은 본 / 세션 소유가 아니라 상수화하지 않았다).  |
| `car/src/ev/suspension3d.py:319` | `SPINE_SLOT_CY` | 20 | frame3d | 척추 8080 하면 홈 중심 \|Y\|: frame3d 는 cy = -w/2 + 20 + i*40 (nx=2 -> -20, +20) |
| `car/src/ev/trellis3d.py:193` | `RHO_PLA` | 0.00124 | assembly | g/mm^3 (= 1.24 g/cc). assembly.DENS["PLA"] 와 동일 값. |
| `car/src/ev/validation.py:65` | `DEFAULT_TIMEOUT_S` | 600 | suspension3d,vehicle | 검사 벽시계 상한 [s]. checks[k].timeout_s 로 개별 재정의할 수 있고, slow=true 인 / 검사는 SLOW 쪽을 |
| `car/src/ev/vehicle.py:83` | `EXO_SHELL` | 1 | trellis3d | 있다: 튜브 = perimeter x 압출폭으로 유도한 중공 단면, 러그 = 구각+환형 슬리브 셸, / 발 = 솔리드 브래킷. 따라서 부 |
| `car/src/ev/vehicle.py:70` | `FOAM_SEAT` | 0.1 | bom | 질량회계(form_factor)는 부츠를 실물 솔리드로 보고, BOM 은 프린트 물량으로 본다. / 두 관점 차이는 의도된 것이고(bom |
| `car/src/ev/vehicle.py:67` | `TPU_THINWALL` | 0.35 | powertrain3d | 있고**(스포크·그루브·보이드가 전부 솔리드에 반영돼 있다) 프린트는 100% 채움이 전제다 / (powertrain3d.tire_rep |

## 미청산 위반 — 왜 안 고쳤는가 (KG-1 착지 2026-08-07)

이 계층을 만든 세션은 **소유권이 있는 결함만** 고쳤다. 나머지는 다른 에이전트가
동시 편집 중인 파일이라 손대지 않고 여기 남긴다 — 숨기는 것과 미루는 것은 다르다.

| 게이트 | 대상 | 처리 |
|---|---|---|
| G3 (2건) | `fea_frame.py:52` · `fea_frame_full.py:68` 의 `MASS_KG = 337.0` | **청산 완료.** 진실원천 `driveline_pla.M_TOTAL_KG` 에서 유도하도록 교체. FEA 결과가 실제로 달라진다(아래 표). |
| G2 (1건) | `powertrain3d.TIRE_M_TOTAL = 200.0` | 미청산 — powertrain3d 는 본 세션 소유 밖. 타이어 사이징이 헌법 150kg 이 아니라 200kg 으로 돌고 있다(보수측이지만 단일진실원천 위반). |
| G2 (1건) | `fea_frame.YIELD = 145.0` vs `frame3d.AL_YIELD = 110.0` | 미청산 — 본 세션 허용범위가 '337 잔재 청산만'이라 항복강도는 건드리지 않았다. 145 는 6063-T5 전형치, 110 은 ASTM B221 스펙 최소치(보수). **FoS 보고가 낙관 쪽으로 32% 부풀어 있다.** |
| G1 (13건) | gravity 5선언 · dyn 3 · al_yield 3 · mu_tire 2 · wheel_dia 2 등 | 미청산 — vehicle/suspension3d/powertrain3d/assembly/spec_sheet 는 전부 동시 편집 중. 위 '위반 상세' 표의 파일::라인이 그대로 작업지시서다. |
| G4 (4건) | `req~hub-bearing~1` `req~oversize-split~1` `req~print-conditions~1` `req~regen-manifest~1` | 미청산 — `car/requirements.json` 은 동시 편집 중. 넷 다 verified 인데 재현할 검사가 없다. |
| G5 (2건) | `suite:test_ev` 12 REQ · `suite:test_geom3d` 12 REQ | 미청산 — 같은 사유. 이 두 검사가 죽으면 REQ 24건이 한꺼번에 근거를 잃는다. |
| G7 (1건) | `powertrain3d.py:1118` 이 `vehicle.INFILL_TIRE = 0.35` 인용 | 미청산 — powertrain3d 소유 밖. 실제 값은 1.00 으로 이미 고쳐졌고 산문만 옛 값을 말한다. |

### 337kg 청산 전후 (FreeCAD 1.1 + CalculiX 실행 실측)

| 스크립트 | 항목 | 청산 전 (337kg) | 청산 후 (150kg) | 변화 |
|---|---|---|---|---|
| `fea_frame.py` (솔리드 80x80 검증빔) | 총하중 W [N] | 6612 | 2943 | -55.5% |
|  | FEA 최대 von Mises [MPa] | 20.347 | 9.057 | -55.5% |
|  | FEA 최대 처짐 [mm] | 3.407 | 1.517 | -55.5% |
|  | 항복 마진 FoS | 7.1 | 16.0 | +125% |
| `fea_frame_full.py` (실 T슬롯 단면) | 총하중 W [N] | 6612 | 2943 | -55.5% |
|  | FEA 파이버 von Mises [MPa] | 45.367 | 20.193 | -55.5% |
|  | FEA 최대 처짐 [mm] | 7.628 | 3.395 | -55.5% |
|  | 전역 최대 von Mises [MPa] | 134.048 | 59.666 | -55.5% |
|  | 안전율 SF (항복 110) | 2.42 | 5.45 | +125% |

두 스크립트 모두 **OVERALL VALIDATION: PASS** 유지(FEA vs 손계산 오차 +0.0~+1.6%). 값이 정확히 150/337 = 0.4451 배로 스케일한다 — 선형 정적 해석이므로
이게 물리적으로 옳은 응답이고, 동시에 **이 상수가 결과를 실제로 지배했다**는 증거다.

주의: `fea_frame_full.py` 는 `Hand-calc SF (45.1 MPa)` 를 **문자열에 박아** 찍고
있었다(45.1 = 337kg 시절 값). 같이 고쳤다. 이런 '심볼 없는 산문 숫자'는 G7 이
잡지 못한다 — G7 은 `mod.SYM = 숫자` 형태만 본다. 알려진 한계다.

## 이 계층이 존재하는 이유 (실측 근거)

- `fea_frame.MASS_KG` / `fea_frame_full.MASS_KG` 가 **337kg** 이었다. 설계질량은
  2026-07-31 에 150kg 으로 확정(헌법 결정2)됐는데 프레임 FEA 는 그 뒤로도 337kg
  짜리 차를 계속 풀고 있었다. 텍스트 grep 은 오탐에 묻히지만 **모듈상수 스코프로**
  **한정하면 정확히 이 2건**이다 — 그 정밀도가 G3 의 존재 이유다.
- `vehicle.INFILL_TIRE` 는 1.00 으로 고쳐졌는데 `powertrain3d` 의 산문은 아직
  0.35 를 인용한다(G7).
- `suspension3d.hub_layout r_rim_in` 스테일이 주차 캠 레버 x 림 실간섭
  10,689mm3 를 은폐했다 — 파라미터 의존그래프가 있었으면 즉시 잡혔을 부류다.

