# 요구사항 추적 매트릭스 (V&V) — DIY 전기 마이크로카 KIT-mu1 (car/)

> **이 파일은 자동생성물이다. 손으로 고치지 마라** — `car/requirements.json` 이 기계 원본이고 이 문서는 그 렌더 결과다. 마크다운을 고치면 다음 재생성에서 덮어써지고, 그 차이가 곧 드리프트다.
> 생성 `car/src/ev/validation.py` · 2026-08-07T16:17:49+09:00

## 0. 정직한 천장 — M&S 신뢰도 자체평가

**NASA-STD-7009B (2024) 기준: Verification 2 / Validation 1.**

Verification 2 = derive() 파생량 전량이 문서화된 어서션 스위트로 검사되고 FEA 가 독립 해석해와 대조된다. Validation 1 = 개념적 검증만 성립한다 - 실물 시편·차량 실측 referent 가 없으므로 레벨 2 이상은 주장할 수 없다.

검증방법 분류는 NASA SEH 5.3 을 따른다 — **Analysis**(모델·해석), **Inspection**(산출물·기록의 검사), **Demonstration**, **Test**(실물 end product). 본 매트릭스의 `T(실물시험)` 은 **0건**이다: 하드웨어 시제·도로시험이 없으므로 pytest 를 Test 로 표기하지 않는다(범주 오류 방지). 대신 아래 1절의 검사들을 **실제로 실행해** 그 결과를 표의 '결과' 칸에 싣는다.

## 1. 요약

| 상태 | 건수 | 뜻 |
|---|---:|---|
| 검증됨 (`verified`) | 29 | 성공기준이 실행 가능한 증거로 충족됨(해석·검사 수준). |
| 미결 (`open`) | 6 | 미충족 또는 미해결. 경로가 notes 에 있어야 한다. |
| 위험수용 (`risk-accepted`) | 4 | 요구를 그대로 못 지키나 근거를 남기고 수용함. 근거·완화책이 notes 에 있어야 한다. |
| 증거파손 (`broken-evidence`) | 0 | 증거 포인터가 전부 해석됨 |
| **합계** | **39** | |

검증방법 분포: A(해석) 21건 · I(검사) 18건 · D(시연) 0건 · T(실물시험) 0건.

분류 분포: Constraint 3 · Functional 2 · Interface 3 · Performance 9 · Physical 14 · Process 3 · Regulatory 1 · Safety 4.

증거 포인터 137개 중 해석 실패 **0개**.

## 2. 검사 실행 결과 (이 문서를 만든 실행)

| 검사 | 명령 | 결과 | exit | 초 | PASS 줄 | 비고 |
|---|---|---|---:|---:|---:|---|
| `suite:test_ev` | `car/tests/test_ev.py` | **PASS** | 0 | 81.7 | 148 | - |
| `suite:test_geom3d` | `car/tests/test_geom3d.py` | **PASS** | 0 | 321.7 | 106 | 2026-07-31 22~23시 실행분은 메모리 부족으로 중단됐다: 3회 연속 OCP.Standard_OutOfMemory (Standard_MMgrRaw::Allocate(): malloc failed), 각각 67 / 74 / 67 개 PASS 뒤 사망. **어서… |
| `report:driveline` | `car/src/ev/driveline_pla.py` | **PASS** | 0 | 3.2 | - | - |
| `report:joints` | `car/src/ev/joints.py` | **PASS** | 0 | 3.1 | - | - |
| `report:steering_kin` | `car/src/ev/steering_kin.py` | **PASS** | 0 | 3.1 | - | - |
| `report:suspension_kin` | `car/src/ev/suspension_kin.py` | **PASS** | 0 | 3.1 | - | - |
| `report:differential_kin` | `car/src/ev/differential_kin.py` | **PASS** | 0 | 0.2 | - | - |
| `report:vehicle` | `car/src/ev/vehicle.py` | **PASS** | 0 | 246.0 | - | - |
| `report:suspension3d` | `car/src/ev/suspension3d.py` | **PASS** | 0 | 163.5 | - | 간헐 결함: bodyshell3d._nose() 의 build123d loft 가 재현성 없이 실패해(같은 입력에 성공/실패가 갈린다) strap_closure_report() 단계에서 죽고 종료코드 1 이 되는 경우가 있다. 사이징·라벨감사 수치는 그 앞에서 전부 … |

## 3. 요구사항 추적 매트릭스

`ID` 는 OpenFastTrace 식 `req~<이름>~<리비전>` 이다. **문장을 고치면 리비전을 올린다** — 옛 리비전을 가리키던 증거가 그 순간 스테일로 드러나기 때문이다.

| ID | 요구사항 (shall) | 분류 | 방법 | 성공기준 | 결과(실측) | 상태 | 부모 |
|---|---|---|---|---|---|---|---|
| `req~design-mass~1` | 차량은 운전자를 포함한 총질량을 150 kg 이하로 shall. | Physical | A(해석) | 기하 바텀업 총질량(공차 + 운전자 70 kg) <= 150 kg | 공차 143kg + 운전자 70 = 총 213kg (출처: geometry) | **미결** | - |
| `req~traction-cap~1` | 구동계 설계 바퀴총토크는 모터경로 토크(모터토크 x KS x 감속비 x eta^n)와 트랙션 캡(mu x m x g x rear_frac x r) 중 작은 값으로 shall. | Performance | A(해석) | T_cap = 0.75 x 150 kg x 9.81 x 0.55 x 0.225 m = 136.57 N.m, T_out = min(T_motor 173.22, T_cap) = 136.57, torque_governed_by = 'traction_cap' | 트랙션캡 mu0.75 x 150kg x 9.81 x 후축0.55 x r0.225m = 바퀴총 136.6 N.m (물리천장 - KS 미적용) | **검증됨** | `req~design-mass~1` |
| `req~top-speed~1` | 차량은 평지에서 최고속도 40 km/h 를 낼 수 있도록 총감속비를 정 shall. | Performance | A(해석) | wheel_rpm = 471.57 rpm, i_target = 6.3617, 실 감속비 i_act = 6.3979 (편차 +0.57%) | [성능] 최고속 40km/h . 0-40 3.0s . 등판 43% . 항속 18km (설계 70Wh/km, 이론순항 25) | **검증됨** | - |
| `req~all-polymer~1` | 구조부품은 PLA 또는 TPU 로만 구성 shall. COTS 구매품(베어링·볼트·너트·모터·컨트롤러·배터리·브레이크 로터/캘리퍼)은 예외로 한다. | Constraint | I(검사) | 3D 리프 라벨 감사에서 STEEL_/METAL_ 접두 라벨이 COTS 예외 목록 밖에 0개 | STEEL_/METAL_ 라벨 0개 -> 0 (통과) | **검증됨** | - |
| `req~braking-arch~2` | 주제동은 회생제동으로 하고, 기계식 백업·비상·주차 제동 계통을 별도로 갖 shall. | Safety | A(해석) | 회생 = 주제동 / 기계식 백업(출력축 디스크) + 기계식 주차(PLA 드럼-밴드) 2계통 존재, 주차 브레이크 지속 SF >= 2.0 | 주차 브레이크 (PLA 드럼 Ø150 + PLA 밴드 9x24, 랩 300deg) | **검증됨** | `req~all-polymer~1` |
| `req~backup-brake~1` | 감속기 출력축은 COTS 강재 디스크(직경 203 mm)와 기계식 캘리퍼를 장착할 수 있는 플랜지 인터페이스를 제공 shall. | Safety | I(검사) | 조립체에 PLA_brake_flange 와 STEEL_brake_rotor_D203 라벨이 실재하고, 로터 6볼트 BCD 44 mm 가 플랜지와 동심 | 백업 브레이크 Ø203 6볼트 BCD44 출력축 플랜지 존재 | **검증됨** | `req~braking-arch~2` |
| `req~reducer-arch~2` | 감속기는 평행축 스퍼 2단 헤링본으로 하고 각 단 잇수는 17T/43T (총감속비 6.3979) 로 shall. | Functional | A(해석) | stages 2단, 각 단 (z_pinion, z_gear) = (17, 43), i_act = 6.39792, 3D 조립이 herringbone=True | 감속 바퀴 472rpm -> 목표 6.362 / 실비 6.3979:1 (43/17x43/17) | **검증됨** | `req~top-speed~1` |
| `req~stage-module~3` | 감속 1단 모듈은 6.5 mm, 2단 모듈은 8.5 mm 로 shall. | Physical | A(해석) | stage1 m = 6.50 (a = 195.0 mm), stage2 m = 8.50 (a = 255.0 mm), 두 단 모두 sigma_max <= sigma_lim 19.55 MPa | [스퍼 2단] 피니언17T / 기어43T i=2.5294 / 모듈 m8.50(원시 8.244) / 이폭 b=34.0mm / 중심거리 a=255.0mm / 백래시 0.40mm | **검증됨** | `req~reducer-arch~2` |
| `req~diff-arch~1` | 차동은 개방형 직선베벨 사이드기어 24T / 스파이더 16T, 모듈 6.5 mm (피치경 156 / 104 mm), 스파이더 4개로 shall. | Functional | A(해석) | m_diff = 6.5, Z_side = 24, Z_spider = 16, D_side = 156.0, D_spider = 104.0, n_spider = 4, wL + wR = 2 x w_cage, 토크 50/50 | [차동 직선베벨] side24 spider16x4 / 공통모듈 m6.50(원시 6.224) / 백래시 0.45mm / 루트필렛 >= 3.25mm (0.50*m) | **검증됨** | `req~traction-cap~1` |
| `req~bevel-no-herringbone~1` | 직선베벨(차동)의 허용굽힘응력에 헤링본 보정 1.15 를 적용하지 않 shall. | Constraint | I(검사) | derive(reducer='spur') 반환의 sigma_diff == sigma_bend (17.0 MPa), sigma_lim(19.55) 이 아님 | 검사 1종 전부 PASS | **검증됨** | `req~diff-arch~1` |
| `req~hub-bearing~1` | 차동 사이드기어(허브) 베어링은 6814 (보어 70 / 외경 90 / 폭 10 mm) 로 shall. | Interface | I(검사) | SPEC_SHEET 의 DIFF_HUB_BEARING == ('6814', 70.0, 90.0, 10.0) | (문서·코드 검사) | **검증됨** | `req~diff-arch~1` |
| `req~module-policy~1` | 모듈 선정은 프린트 정책(비표준 모듈 허용, 고정 그리드 올림)을 따 shall. | Constraint | I(검사) | MODULE_POLICY == 'print', round_module 이 STD_MODULES 가 아니라 MODULE_STEP 그리드로 올림 | 검사 1종 전부 PASS | **위험수용** | - |
| `req~backlash~1` | 백래시는 차동 0.45 mm, 감속 2단 0.40 mm, 감속 1단 0.30 mm 로 하고 치형에 구워 넣 shall. | Physical | I(검사) | BACKLASH_SPUR == (0.30, 0.40), BACKLASH_DIFF == 0.45, 3D 치형이 치두께를 j/2 씩 깎아 생성 | 검사 2종 전부 PASS | **검증됨** | `req~module-policy~1` |
| `req~root-fillet~2` | 모든 기어 이뿌리 필렛 반경은 0.50 x 모듈 이상으로 shall. | Physical | I(검사) | (1) FILLET_PER_M == 0.50 이고 (2) SPEC_SHEET / PRINT_PLAN 이 단별 필렛 하한(1단 3.25 / 2단 4.25 / 차동 3.25 mm)을 명기하며 (3) 출력용 3D 치형(gears3d.gear_face)에 실제로 r >= 0.50 x m 의 루트필렛이 존재 | [차동 직선베벨] side24 spider16x4 / 공통모듈 m6.50(원시 6.224) / 백래시 0.45mm / 루트필렛 >= 3.25mm (0.50*m) | **검증됨** | `req~kf-ext~1` |
| `req~kf-ext~1` | 외접 스퍼/헤링본 메시의 이뿌리 응력집중계수는 FEA 실측 상한 2.09 를 적용 shall. | Performance | A(해석) | KF_EXT == 2.09 이고 spur_stages / gear_stress 가 외접 메시에서 이 값을 사용, 그 결과 2단 피니언 sigma 17.84 <= 19.55 MPa | 검사 2종 전부 PASS | **검증됨** | `req~gear-stress~1` |
| `req~gear-stress~1` | 전 기어의 Lewis 이뿌리 굽힘응력은 응력집중계수 적용 후 PLA 허용굽힘응력 이하로 shall. | Performance | A(해석) | 감속기 전 기어 sigma <= sigma_lim 19.55 MPa (헤링본 보너스 포함), 차동 전 기어 sigma <= sigma_diff 17.0 MPa | [스퍼 1단] 피니언17T / 기어43T i=2.5294 / 모듈 m6.50(원시 6.051) / 이폭 b=26.0mm / 중심거리 a=195.0mm / 백래시 0.30mm | **검증됨** | `req~pla-allowable~1` |
| `req~pla-allowable~1` | 과도·간헐 하중(기어 이빨·충격)에 대한 PLA 허용굽힘응력은 17.0 MPa 이하로 shall (평행축 헤링본 메시 한정 19.55 MPa). | Physical | A(해석) | pla_allowable(duty='continuous') 가 (17.0, 9.35) 을 반환하고 sigma_lim == 19.55 | 재료허용 굽힘 17.0MPa . 평행축 메시(헤링본 x1.15) -> 19.5MPa . 직선베벨 차동 -> 17.0MPa (헤링본 아님) . 전단 9.4MPa | **위험수용** | - |
| `req~pla-sustained~1` | 상시하중(탑승자 하중·차량 자중을 상시 지지하는 부재)에 대한 PLA 허용응력은 굽힘 5.0 MPa / 전단 2.76 MPa 이하로 shall. | Physical | A(해석) | PLA_SUS_BEND == 5.0, PLA_SUS_SHEAR == 2.76, 지속 케이스에서 동하중 계수(2g)와 마찰·조향 하중을 0 으로 두고 허용치만 낮춘 하중집합이 별도로 존재 | [다리 단면] 과도 허용 17.0 / 지속 허용 5.0 MPa, E 3300MPa. 스트럿은 정지시에도 중량을 떠받친다 -> 전 부재 지속하중. | **검증됨** | `req~pla-allowable~1` |
| `req~tpu-sustained~1` | TPU 엘라스토머 스프링의 정적(상시) 압축응력은 1.20 MPa 이하, 정적 압축변형률은 15% 이하로 shall. | Physical | A(해석) | spring_sizing() 의 sig_st <= TPU_SUS_SIG (1.20 MPa) 이고 eps_st <= TPU_SUS_EPS (0.15) | [지속] 정적 응력 0.92 <= TPU 지속허용 1.20 MPa (SF 1.30) / 정적 변형률 11.5% <= 15% -> OK | **검증됨** | `req~all-polymer~1` |
| `req~pla-thermal~1` | 하중경로상의 PLA 부품은 사용 중 표면온도를 PLA 유리전이온도(57 도) 미만으로 유지 shall. | Safety | A(해석) | 정상 사용 중 하중경로 PLA 부품 표면온도 < 57 도 | (문서·코드 검사) | **위험수용** | `req~pla-allowable~1` |
| `req~motor-cots~1` | 감속기 입력 플랜지는 BLDC-D130BLD3000 의 실치수(파일럿 110 mm, 볼트 PCD 145 mm 4개, 축 22 mm, 키 6 mm)와 정합 shall. | Interface | I(검사) | (MOTOR_PILOT_D, MOTOR_BOLT_PCD, MOTOR_BOLT_N, MOTOR_SHAFT_D, MOTOR_KEY_W) == (110.0, 145.0, 4, 22.0, 6.0) | 모터 인터페이스 파일럿Ø110 PCD145 x4, 축Ø22 키6 | **검증됨** | `req~reducer-arch~2` |
| `req~pinion-hub-adapter~1` | 1단 피니언은 모터 축에 직결하지 않고 강재 키드 허브어댑터를 거쳐 6 x M5 볼트로 체결 shall. | Physical | I(검사) | 감속기 조립체에 강재 키드 허브어댑터 라벨이 실재하고 PLA 피니언에 키홈이 없음 | 강재 키드 허브어댑터 존재 (PLA 키홈 지압 23>17MPa 회피) | **검증됨** | `req~motor-cots~1` |
| `req~no-interference~1` | 조립체 내 임의 두 부품의 교차부피는 1 mm^3 이하로 shall (백래시로 의도설계된 간극과 압입 공차는 제외). | Physical | I(검사) | 차량 레벨 cross-subassembly 총 교차부피 <= 1 mm^3 | 차량 레벨 간섭 0 mm3 (bbox 후보 130쌍, 위반 0건) | **검증됨** | - |
| `req~bed-fit~1` | 감속기·파워트레인의 모든 프린트 부품은 베드 256 x 256 x 256 mm 안에 들어 shall (빌드 Z 축 회전 허용). | Physical | I(검사) | PT_INFO['printed'] 전 부품의 bed_fit(solid, BED)['fits'] == True | 베드핏 256^3: 프린트 부품 21종 중 초과 0종 [] | **검증됨** | - |
| `req~oversize-split~1` | 베드를 초과하는 모든 부품은 볼트 + 정합 도웰을 갖춘 분할설계를 제공 shall. | Physical | I(검사) | PRINT_PLAN 3절 OVERSIZE 목록의 부품 수 == 0 | (문서·코드 검사) | **검증됨** | `req~bed-fit~1` |
| `req~sector-split~1` | 베드를 넘는 대기어는 이빨 사이 공간 중심에서 3섹터로 분할하고, 섹터당 도웰 2개와 볼트 3개로 재조립 shall. | Physical | I(검사) | 섹터 3개, 절단각 == (k + 0.5) x (360/z_gear), 랩 외반경 < 치근반경, 허브링 외경 <= 256 mm, 재조립 부피비 1.000 +- 1% | stage2 재조립 부피비 0.99627 (차이=체결구멍 0.37%, 기준 +-1%) | **검증됨** | `req~bed-fit~1` |
| `req~ground-clearance~2` | 프레임·마운트·배터리·차체·조향·전축의 최저점은 지상고 120 mm 이상으로 shall. 파워트레인 최종단 대기어는 카트급 지상고(25~40 mm)로 별도 분류하고 스키드 가드를 권고한다. | Physical | I(검사) | chassis / battery / body / steering / front_axle 최저 z >= 120 mm. 파워트레인 최저 z 는 축높이 225 - 최종단 팁반경 191.2 = 33.9 mm 로 수치 명기. | [정직] 파워트레인 최저 z 33.9 = 축높이 225 - 최종단 팁반경 191.2 (PLA_gear_stage2_sector1) < 요구 120 -> 배치 불가, 감속기 기하(단수/모듈) 문제로 명시 | **위험수용** | - |
| `req~frame-strength~1` | 프레임 척추의 최대 굽힘응력은 알루미늄 항복강도 대비 안전계수 2.0 이상을 확보 shall. 검증은 유한요소해와 Euler-Bernoulli 손계산의 오차 2% 이내 대조로 수행한다. | Performance | A(해석) | FEA vs Euler-Bernoulli 오차 <= 2%, 척추·T슬롯 단면 SF >= 2.0, 하중 입력이 현행 설계질량과 일치 | (문서·코드 검사) | **미결** | `req~design-mass~1` |
| `req~joint-sf~1` | 볼트·브래킷 조인트의 지배 파괴모드 안전계수는 2.0 이상으로 shall. | Performance | A(해석) | J1~J6 전 조인트의 지배모드 SF >= 2.0 | J5 조향랙 브래킷 -> 전축크로스 후면 T슬롯 Y(슬롯 평행) 마찰 과도 14.50 14.50 0.00 [~]마찰지배 | **검증됨** | `req~design-mass~1` |
| `req~bump-steer~1` | 랙을 고정한 상태에서 휠 트래블 +-50 mm 구간의 토각 변화(범프스티어)는 1.5 도 이하로 shall. | Performance | A(해석) | max /toe(bump)/ <= 1.5 도, 전 범프에서 타이로드 해 존재(링크 잠김 없음) | 최대 /토각변화/ = 0.740 deg @ ±50mm (OK <=1.5deg) | **검증됨** | - |
| `req~steering-ackermann~2` | 실사용 조향역(내측 5 도 ~ 40 도)에서 애커먼 부합도는 30% 이상 100% 이하로 shall. | Performance | A(해석) | 실사용역 Ackermann 평균이 30~100% 밴드 안, 최대 애커먼 오차 명기 | 실사용역(inner 5..40) Ackermann 평균 = 79.9 % (중간각 80.1 %, 록에서 100.0 %) | **검증됨** | - |
| `req~range~1` | 차량은 1회 충전으로 40 km 를 주행 shall. | Performance | A(해석) | range_km_actual >= 40 km | [성능] 최고속 40km/h . 0-40 3.0s . 등판 43% . 항속 18km (설계 70Wh/km, 이론순항 25) | **미결** | - |
| `req~print-conditions~1` | 기어·토크 전달 부품은 채움 100%(SOLID 등급)로, 기어축을 빌드 Z 축과 평행하게 눕혀서 출력 shall. | Process | I(검사) | PRINT_PLAN 부품표에서 기어류 등급 == SOLID(재료계수 1.00), 방향 == 눕혀서 평치(기어축 = 빌드 Z), 특기란에 모듈·백래시·루트필렛 하한 명기 | (문서·코드 검사) | **검증됨** | `req~pla-allowable~1` |
| `req~single-source~1` | 모든 사이징 수치는 driveline_pla.derive() 한 곳에서만 산출 shall. 어떤 값도 두 파일에서 계산하지 않는다. | Process | I(검사) | spec_sheet / bom / powertrain3d / gearbox_spur3d / parts_export / onepager / 테스트가 derive() 결과만 사용하고 잇수·모듈·백래시를 재선언하지 않음 | 검사 1종 전부 PASS | **검증됨** | - |
| `req~regen-manifest~1` | 배포 산출물(스펙시트·BOM·V&V·렌더·사이트)은 재생성 파이프라인 1회 실행으로 전량 갱신되고, 매니페스트 sha256 이 일치 shall. | Process | I(검사) | manifest.json 의 전 artifact 가 존재하고 실계산 sha256 이 기록과 일치, failed_steps 와 quarantined_steps 가 공집합 | (문서·코드 검사) | **검증됨** | `req~single-source~1` |
| `req~regulatory-envelope~1` | 차량 제원은 한국 초소형자동차 기준(정격출력 15 kW 이하, 길이 3.6 m / 너비 1.5 m / 높이 2.0 m 이하, 차량중량 600 kg 이하) 이내로 shall. | Regulatory | A(해석) | 모터 정격 3 kW <= 15 kW, 전장 3.0 m <= 3.6, 전폭 1.5 m <= 1.5, 공차중량 155 kg <= 600 kg | 검사 1종 전부 PASS | **검증됨** | - |
| `req~trellis-mass~1` | 익소카 노출 트러스의 승하차 설계하중 등급은 트러스 질량과 함께 사용자가 결정해야 shall. | Physical | A(해석) | 등급별 트러스 질량표가 산출되고, 채택 등급과 그때의 순증 질량(트러스 - 삭제 패널)이 차량 질량표에 반영된다. | [EXO 결정카드] 트러스 CAD 실측 42.17kg - 삭제패널 15.46kg (실4.87/대시1.65/리어8.94) = 순증 | **미결** | `req~design-mass~1` |
| `req~exo-package~1` | 익소카 노출 트러스는 승객 셀·서스펜션·조향·파워트레인 점유공간을 침범하지 않아야 shall 하고, 도어가 없으므로 승하차 개구를 확보해야 shall. | Interface | I(검사) | build_vehicle(exo=True) 의 차량 레벨 cross-subassembly 간섭 = 0 mm3, 그리고 사이드 트러스 승하차 베이의 내접 통과경 >= 300 mm. | 검사 1종 전부 PASS | **미결** | - |
| `req~steer-sweep~1` | 전륜은 조향 락투락 전 구간에서 고정 구조물과 15 mm 이상 이격되어야 shall. | Safety | A(해석) | 랙 ±rack_travel(65 mm) 전 구간에서 전륜 회전 포락 vs 전 고정부 최소이격 >= 15 mm. | 검사 1종 전부 PASS | **미결** | - |

## 4. 증거 (Evidence)

각 포인터는 생성 시점에 **실재 확인**된다 — 파일이 있어야 하고, `::심볼` 이 붙었으면 그 파일에 해당 정의(`def`/`class`/모듈 수준 대입)가 있어야 한다. 해석되지 않으면 그 요구사항은 `broken-evidence` 로 강등된다.

| ID | 증거 포인터 | 검사(실행) |
|---|---|---|
| `req~design-mass~1` | `car/src/ev/driveline_pla.py::M_TOTAL_KG` · `car/src/ev/vehicle.py::mass_budget` · `car/src/ev/cg_weights.py::cg_report` · `car/AUTONOMOUS_QUEUE.md` | `report:vehicle` |
| `req~traction-cap~1` | `car/src/ev/driveline_pla.py::traction_cap` · `car/src/ev/driveline_pla.py::derive` · `car/tests/test_ev.py::test_traction_cap` · `car/SPEC_SHEET.md` | `suite:test_ev`, `report:driveline` |
| `req~top-speed~1` | `car/src/ev/driveline_pla.py::derive` · `car/tests/test_ev.py::test_spur_backprop` · `car/tests/test_ev.py::test_performance` · `car/research/COTS_SELECTION.md` | `suite:test_ev`, `report:vehicle` |
| `req~all-polymer~1` | `car/src/ev/suspension3d.py::label_audit` · `car/src/ev/suspension3d.py::sizing_report` · `car/BOM.md` | `report:suspension3d` |
| `req~braking-arch~2` | `car/src/ev/suspension3d.py::park_sizing` · `car/src/ev/gearbox_spur3d.py::ROTOR_D` · `car/research/COTS_SELECTION.md` · `car/ASSEMBLY.md` | `report:suspension3d` |
| `req~backup-brake~1` | `car/tests/test_geom3d.py::test_motor_interface` · `car/src/ev/gearbox_spur3d.py::caliper_bracket` · `car/ASSEMBLY.md` · `car/BOM.md` | `suite:test_geom3d` |
| `req~reducer-arch~2` | `car/src/ev/driveline_pla.py::SPUR_TEETH` · `car/src/ev/gearbox_spur3d.py::build_gearbox` · `car/tests/test_ev.py::test_spur_backprop` · `car/tests/test_geom3d.py::test_spur_mesh` · `car/research/COTS_SELECTION.md` | `suite:test_ev`, `suite:test_geom3d`, `report:driveline` |
| `req~stage-module~3` | `car/src/ev/driveline_pla.py::spur_stages` · `car/tests/test_ev.py::test_sizing` · `car/tests/test_geom3d.py::test_spur_mesh` · `car/SPEC_SHEET.md` | `suite:test_ev`, `report:driveline` |
| `req~diff-arch~1` | `car/src/ev/driveline_pla.py::derive` · `car/src/ev/differential3d.py::build_differential` · `car/tests/test_ev.py::test_module_policy` · `car/src/ev/differential_kin.py::report` | `suite:test_ev`, `report:differential_kin`, `report:driveline` |
| `req~bevel-no-herringbone~1` | `car/src/ev/driveline_pla.py::derive` · `car/tests/test_ev.py::test_module_policy` · `car/SPEC_SHEET.md` | `suite:test_ev` |
| `req~hub-bearing~1` | `car/src/ev/spec_sheet.py::DIFF_HUB_BEARING` · `car/SPEC_SHEET.md` · `car/ASSEMBLY.md` | - |
| `req~module-policy~1` | `car/src/ev/driveline_pla.py::round_module` · `car/src/ev/driveline_pla.py::MODULE_STEP` · `car/tests/test_ev.py::test_module_policy` | `suite:test_ev` |
| `req~backlash~1` | `car/src/ev/driveline_pla.py::BACKLASH_SPUR` · `car/src/ev/driveline_pla.py::BACKLASH_DIFF` · `car/tests/test_ev.py::test_module_policy` · `car/tests/test_geom3d.py::test_spur_mesh` · `car/PRINT_PLAN.md` | `suite:test_ev`, `suite:test_geom3d` |
| `req~root-fillet~2` | `car/src/ev/fea_gear.py::FILLET_PER_M` · `car/src/ev/spec_sheet.py::ROOT_FILLET_PER_M` · `car/src/ev/gears3d.py::gear_face` · `car/SPEC_SHEET.md` · `car/PRINT_PLAN.md` | `report:driveline` |
| `req~kf-ext~1` | `car/src/ev/driveline_pla.py::KF_EXT` · `car/src/ev/fea_gear.py::FILLET_PER_M` · `car/tests/test_ev.py::test_sizing` · `car/SPEC_SHEET.md` | `suite:test_ev`, `report:driveline` |
| `req~gear-stress~1` | `car/src/ev/driveline_pla.py::gear_stress` · `car/src/ev/driveline_pla.py::mesh_module` · `car/tests/test_ev.py::test_sizing` · `car/tests/test_geom3d.py::test_gear_sanity` | `suite:test_ev`, `report:driveline` |
| `req~pla-allowable~1` | `car/src/ev/driveline_pla.py::pla_allowable` · `car/src/ev/driveline_pla.py::MATERIALS` · `car/COEFFICIENTS.md` | `report:driveline` |
| `req~pla-sustained~1` | `car/src/ev/suspension3d.py::PLA_SUS_BEND` · `car/src/ev/suspension3d.py::load_set` · `car/src/ev/frame3d.py::GROUND_CLEAR_MIN` · `car/src/ev/suspension3d.py::sizing_report` | `report:suspension3d` |
| `req~tpu-sustained~1` | `car/src/ev/suspension3d.py::TPU_SUS_SIG` · `car/src/ev/suspension3d.py::spring_sizing` · `car/src/ev/suspension3d.py::sizing_report` | `report:suspension3d` |
| `req~pla-thermal~1` | `car/src/ev/brake_thermal.py` · `car/src/ev/driveline_pla.py::MATERIALS` · `car/research/BEST_PRACTICES.md` | - |
| `req~motor-cots~1` | `car/src/ev/gearbox_spur3d.py::MOTOR_PILOT_D` · `car/tests/test_geom3d.py::test_motor_interface` · `car/research/COTS_SELECTION.md` | `suite:test_geom3d` |
| `req~pinion-hub-adapter~1` | `car/tests/test_geom3d.py::test_motor_interface` · `car/src/ev/gearbox_spur3d.py::MOTOR_KEY_W` · `car/ASSEMBLY.md` | `suite:test_geom3d` |
| `req~no-interference~1` | `car/tests/test_geom3d.py::test_vehicle_interference_zero` · `car/src/ev/assembly.py::vehicle_interference_report` · `car/src/ev/interference.py::intersect_volume` | `suite:test_geom3d` |
| `req~bed-fit~1` | `car/tests/test_geom3d.py::test_gearbox_bed_fit` · `car/src/ev/gearbox_spur3d.py::BED` · `car/PRINT_PLAN.md` | `suite:test_geom3d` |
| `req~oversize-split~1` | `car/PRINT_PLAN.md` · `car/src/ev/parts_export.py` · `car/AUTONOMOUS_QUEUE.md` | - |
| `req~sector-split~1` | `car/tests/test_geom3d.py::test_gear_sector_split` · `car/src/ev/gearbox_spur3d.py::split_volume_report` · `car/ASSEMBLY.md` | `suite:test_geom3d` |
| `req~ground-clearance~2` | `car/tests/test_geom3d.py::test_ground_clearance` · `car/src/ev/frame3d.py::GROUND_CLEAR_MIN` · `car/AUTONOMOUS_QUEUE.md` | `suite:test_geom3d` |
| `req~frame-strength~1` | `car/src/ev/fea_frame.py` · `car/src/ev/fea_frame_full.py` · `car/src/ev/frame3d.py` | - |
| `req~joint-sf~1` | `car/src/ev/joints.py::build_joints` · `car/src/ev/joints.py::SF_MIN` · `car/src/ev/joints.py::report` | `report:joints` |
| `req~bump-steer~1` | `car/src/ev/steering_kin.py::bump_steer` · `car/src/ev/steering_kin.py::report` · `car/src/ev/suspension_kin.py` | `report:steering_kin`, `report:suspension_kin` |
| `req~steering-ackermann~2` | `car/src/ev/steering_kin.py::report` · `car/tests/test_ev.py::test_steering` · `car/SPEC_SHEET.md` | `report:steering_kin`, `suite:test_ev` |
| `req~range~1` | `car/src/ev/vehicle.py::battery` · `car/tests/test_ev.py::test_battery` · `car/src/ev/vehicle.py::design_report` · `car/research/COTS_SELECTION.md` | `report:vehicle`, `suite:test_ev` |
| `req~print-conditions~1` | `car/PRINT_PLAN.md` · `car/src/ev/parts_export.py` · `car/src/ev/driveline_pla.py::pla_allowable` · `car/SPEC_SHEET.md` | - |
| `req~single-source~1` | `car/src/ev/driveline_pla.py::derive` · `car/src/ev/spec_sheet.py::ROOT_FILLET_PER_M` · `car/tests/test_geom3d.py::test_spur_mesh` · `car/OPUS_GUIDELINES.md` | `suite:test_geom3d` |
| `req~regen-manifest~1` | `car/src/ev/regen.py::Manifest` · `car/outputs/manifest.json` · `car/src/ev/onepager.py` | - |
| `req~regulatory-envelope~1` | `car/src/ev/vehicle.py::Vehicle` · `car/research/BEST_PRACTICES.md` · `car/SPEC_SHEET.md` | `report:vehicle` |
| `req~trellis-mass~1` | `car/src/ev/trellis3d.py::trellis_report` · `car/src/ev/trellis3d.py::load_sensitivity` · `car/src/ev/vehicle.py::exo_mass_card` · `car/AUTONOMOUS_QUEUE.md` | `report:vehicle` |
| `req~exo-package~1` | `car/src/ev/assembly.py::exo_conflict_report` · `car/src/ev/assembly.py::ingress_report` · `car/src/ev/frame3d.py::EXO_DEFAULT` | `suite:test_geom3d` |
| `req~steer-sweep~1` | `car/src/ev/assembly.py::front_steer_sweep_report` · `car/src/ev/suspension3d.py::STEER_GEOM` · `car/src/ev/steering_kin.py::solve_wheel` | `suite:test_geom3d` |

## 5. 정직한 미결 (open / broken-evidence)

### `req~design-mass~1` — 차량은 운전자를 포함한 총질량을 150 kg 이하로 shall.

- **성공기준**: 기하 바텀업 총질량(공차 + 운전자 70 kg) <= 150 kg
- **왜 필요한가**: 헌법 결정2. 전 PLA/TPU 구성의 상한이자 트랙션 캡·프레임 하중·서스펜션 사이징의 유일한 질량 입력이다.
- **현재**: **미충족.** 기하 실측 공차는 약 153~155 kg 이고 운전자 70 kg 을 더하면 약 223~225 kg 이다(+50% 수준). 정확한 현재값은 위 '결과(실측)' 칸이 매 실행마다 vehicle.py 출력에서 뽑아 온다 - 여기 숫자를 고정으로 적어 두면 그 자체가 스테일 원본이 되므로 적지 않는다. 실측질량 기준 트랙션 캡은 약 205 N.m 인데 사이징 캡은 136.6 N.m 이므로 기어가 실차에서 과소사이징될 위험이 있다. 경로 (a) 감량으로 150 달성 - 주 타깃은 시트/바디(약 56 kg)와 휠(약 21 kg). 경로 (b) 사이징 질량을 225 로 올려 derive() 전 파생량 재산출(기어 모듈 상승·질량 증가의 되먹임 확인 필요). 사용자 결정 항목이며 임의로 헌법을 바꾸지 않았다.

### `req~frame-strength~1` — 프레임 척추의 최대 굽힘응력은 알루미늄 항복강도 대비 안전계수 2.0 이상을 확보 shall. 검증은 유한요소해와 Euler-Bernoulli 손계산의 오차 2% 이내 대조로 수행한다.

- **성공기준**: FEA vs Euler-Bernoulli 오차 <= 2%, 척추·T슬롯 단면 SF >= 2.0, 하중 입력이 현행 설계질량과 일치
- **왜 필요한가**: 프레임은 차량 전체 하중을 받는 유일한 금속 구조다. 그리고 이 항목은 프로젝트에서 몇 안 되는 **독립 oracle**(derive() 를 쓰지 않는 경로)이다 - 상용 솔버(CalculiX)와 손계산이 서로를 검증하므로 자기일관성 검사가 아니다.
- **현재**: **결과 아티팩트가 없다.** 해석 스크립트 2종은 실재하고 실행 가능하나, 본 매트릭스 생성 시점에 프레임 FEA 의 결과 파일이 outputs 에 남아 있지 않다(`car/outputs/fea/` 의 Mesh.* 는 2026-07-31 기어 FEA 스윕 산출물이다). 게다가 프레임 하중 상수는 설계질량이 337 kg 에서 150 kg 으로 재산출되며 한 차례 갱신됐으므로 이전 세션의 수치를 그대로 인용하면 스테일이다. 경로: fea_frame_full.py 를 현행 하중으로 1회 재실행하고 결과 로그를 `car/outputs/` 에 남긴 뒤 이 REQ 의 evidence 에 그 파일을 추가하고 status 를 뒤집는다. freecadcmd 함정(__main__ 미작동·Quantity 단위·vonMises 속성명·샤프 필렛 메쉬 폭발)은 fea_frame.py 헤더에 문서화돼 있으니 재실행 전에 반드시 읽을 것.

### `req~range~1` — 차량은 1회 충전으로 40 km 를 주행 shall.

- **성공기준**: range_km_actual >= 40 km
- **왜 필요한가**: 저속 근거리 용도의 사용성 하한. 구버전은 목표 항속에서 배터리 용량을 역산했으나 R2 실물 팩과 어긋났다 - 이제 실물 팩이 1차이고 항속은 결과로 보고한다.
- **현재**: **미충족.** 실팩 1개(48 V 30 Ah = 1.55 kWh)로 나오는 항속은 설계소비 70 Wh/km 기준 18 km 다(목표의 45%). 옵션 (a) n_packs = 2 또는 3 으로 병렬 확장 - battery(v, n_packs) 가 이미 파라미터화돼 있고 팩당 8 kg 이 질량예산에 더해진다(req~design-mass~1 과 상충), (b) 목표 항속을 20 km 급으로 하향 재정의, (c) 설계소비 70 Wh/km 의 보수마진을 실측으로 걷어냄 - X7 질량결합 진단은 현실소비 34 Wh/km 로 실질 37 km 를 시사하나 이는 진단값이지 설계값이 아니다. 사용자 결정 항목.

### `req~trellis-mass~1` — 익소카 노출 트러스의 승하차 설계하중 등급은 트러스 질량과 함께 사용자가 결정해야 shall.

- **성공기준**: 등급별 트러스 질량표가 산출되고, 채택 등급과 그때의 순증 질량(트러스 - 삭제 패널)이 차량 질량표에 반영된다.
- **왜 필요한가**: EXO-1 이 채택한 연직 1.5 kN 등급은 PLA 트러스에 매우 비싸다. 등급을 낮추면 질량이 선형에 가깝게 떨어지지만(1500N 55.3 / 1200N 46.7 / 1000N 40.6 / 700N 32.1 kg, 해석 상한 기준) 그것은 안전 여유를 파는 거래이므로 설계자가 임의로 정할 사안이 아니다. req~design-mass~1(150 kg) 과 정면으로 충돌한다.
- **현재**: **사용자 결정 대기.** 현재 등급 1500N 기준 CAD 실측 트러스 42.2 kg, 익소카 전환으로 삭제되는 패널(실 4.86 + 대시 1.65 + 리어 8.90) 15.4 kg -> 순증 약 +26.8 kg. 150 kg 목표와의 갭은 vehicle.py 가 매 실행 실측으로 출력한다(여기에 고정 숫자를 적으면 그 자체가 스테일 원본이 된다). 등급 완화가 사실상 유일한 감량 레버이며, 등급 결정은 EXO-2b 재설계(req~exo-package~1)의 입력이기도 하다.

### `req~exo-package~1` — 익소카 노출 트러스는 승객 셀·서스펜션·조향·파워트레인 점유공간을 침범하지 않아야 shall 하고, 도어가 없으므로 승하차 개구를 확보해야 shall.

- **성공기준**: build_vehicle(exo=True) 의 차량 레벨 cross-subassembly 간섭 = 0 mm3, 그리고 사이드 트러스 승하차 베이의 내접 통과경 >= 300 mm.
- **왜 필요한가**: EXO-1 의 이격 검사 대상은 축크로스/척추/배터리/새들/휠 5종뿐이었다. 시트·서스펜션·랙·칼럼·모터는 검사되지 않았고, 트러스를 차량에 얹은 EXO-2 에서 전부 드러났다. 2차 구조물이라도 점유공간을 침범하면 차가 성립하지 않는다.
- **현재**: **미충족 - 탑재 보류(frame3d.EXO_DEFAULT=False).** 실측 간섭 3,216,744 mm3 / 88 쌍. 근본원인: C1 시트 패키징 2,806,751 (40쌍, 하부 평면 z=330 y=470 이 시트 y 125~597 안) / C2 전륜 서스펜션 329,274 / C4 파워트레인 55,953 (모터) / C3 조향계 21,088 / C6 페달박스 3,677. 패널 관통은 carve_body 도구에 트러스를 넣어 해소했다(설계 충돌 아님). 승하차 개구는 베이 삼각형 최대 내접 통과경 67 mm(최소 43) - 사람이 통과할 수 없다. 해결책은 발 브래킷 수정이 아니라 비례 재설계다: (1) 하부 평면을 시트 바깥(y>=630)으로, (2) 사이드포드 폭 재배분(현 y_pod=150 은 트랙 반폭 625 안에서 재조정 필요), (3) 승하차 베이 1개는 X-브레이스를 단일 대각으로 낮춰 개구 확보, (4) 전축 스테이션 x=900 은 타워 발·페달박스·랙 브래킷이 이미 3중 점유 - 발 위치 재선정. EXO-2b 로 배정. [2026-08-07 타이어 폭 65 반영 재측정 — exo=True 재빌드 실측] 총 간섭 **3,216,719 mm3 / 87 쌍**(종전 3,216,744 / 88 에서 1 쌍 25 mm3 감소). 즉 타이어 교체로는 안 풀린다. 트러스-휠 이격은 폭 축소로 개선됐다: 전륜 **6.3 -> 41.6 mm**, 후륜 53.1 -> 85.6 mm (최근접 부재는 둘 다 사이드포드 pod, trellis3d.clearance_report 위반 0). 그러나 C1 시트 패키징(2,806,751 mm3)과 승하차 개구(내접 통과경 67 mm)는 타이어와 무관한 **비례 문제**라 그대로다. 추가 실측: 트러스를 켜면 조향 록각 상한이 21 d…

### `req~steer-sweep~1` — 전륜은 조향 락투락 전 구간에서 고정 구조물과 15 mm 이상 이격되어야 shall.

- **성공기준**: 랙 ±rack_travel(65 mm) 전 구간에서 전륜 회전 포락 vs 전 고정부 최소이격 >= 15 mm.
- **왜 필요한가**: 차량 레벨 간섭검사는 중립 자세 하나만 본다. 전륜은 킹핀축 둘레로 돌고 스크럽 반경이 80 mm(킹핀 y=545 vs 휠 중심 y=625)라 록 근처에서 타이어 뒤안쪽 모서리가 크게 안쪽으로 휘둘린다. 이 회전 포락은 지금까지 한 번도 검사된 적이 없다.
- **현재**: **미충족 - 트러스와 무관한 선행 결함.** [2026-08-07 재측정: 타이어 실형상 교체 반영] 랙 스토퍼 ±65 는 안쪽 바퀴 44.0 deg 를 만드는데, 그 자세에서 타이어가 전축 크로스(AL4080, y<=500, x 880~920, z 185~265)와 이격 0.0 mm 다. 기하가 요구 15 mm 를 유지하는 록각 상한은 **21 deg** - 종전 기록 9 deg 에서 완화됐고 원인은 설계 변경이 아니라 **타이어 폭 150 -> 65**(TPU 에어리스 V스포크) 다: 회전 포락의 축방향 반폭이 75 -> 32.5 로 줄어 크로스 Y 반폭 500 과의 간섭 개시각이 늦춰졌다. 같은 이유로 중립 자세 최소이격도 92.5 mm 다. 21 deg 경계에서 최근접인 것은 **front_axle/PLA_tower_ytie**(쇼크타워 Y타이) 이고, 44 deg 자세에서 0.0 mm 가 되는 것은 전축 크로스 AL4080 이다 - 고칠 대상이 둘이라는 뜻이다. **여전히 미충족**(44.0 > 21) - 스토퍼가 허용하는 조향각을 물리적으로 다 쓸 수 없다. 정직한 대가 수치: 록각을 21 deg 로 묶으면 회전반경이 4.20 m -> **7.02 m**(전륜 외측 기준, steering_kin 실해) 로 커진다 - 이격과 회전반경의 교환이므로 설계자 임의 결정 사안이 아니다. 익소카 트러스를 켜면 상한이 **7 deg** 로 더 내려간다(7 deg 경계 최근접 = 사이드포드 pod, 44 deg 자세에서는 전방 러그 lug_n0/lug_n34 가 -36.1 mm 로 관통) -> req~exo-package~1 재설계의 입력. 선택지: (a) 랙 스토퍼를 기하 한계까지 줄이고 회전반경 재산출(vehicle.steering 의 4.2 m 명시값 재검), (b) 스크럽 반경…

## 6. 위험 수용 (risk-accepted)

아래는 **요구를 그대로 지키지 못했음을 알고 근거를 남긴 채 진행하는** 항목이다. 통과가 아니다.

### `req~module-policy~1` — 모듈 선정은 프린트 정책(비표준 모듈 허용, 고정 그리드 올림)을 따 shall.

- **성공기준**: MODULE_POLICY == 'print', round_module 이 STD_MODULES 가 아니라 MODULE_STEP 그리드로 올림
- **수용 근거·완화책**: **헌법 문언과의 편차:** 결정5 는 '0.25 스텝'이라 적었으나 구현 기본값은 MODULE_STEP = 0.5 이다. 0.5 그리드라야 결정3/4 가 동시에 못박은 확정 치수(m5.5 / m7.5 / m6.5)가 그대로 재현된다 - 0.25 그리드는 차동에서 m6.25(D150/100)를 주어 결정4 와 충돌한다. 두 헌법 조항이 서로 충돌하므로 확정 치수 보존을 우선했고, module_step=0.25 로 언제든 전환 가능하게 파라미터로 남겼다. 어느 그리드에서도 응력은 통과한다. 사용자 확인 항목.

### `req~pla-allowable~1` — 과도·간헐 하중(기어 이빨·충격)에 대한 PLA 허용굽힘응력은 17.0 MPa 이하로 shall (평행축 헤링본 메시 한정 19.55 MPa).

- **성공기준**: pla_allowable(duty='continuous') 가 (17.0, 9.35) 을 반환하고 sigma_lim == 19.55
- **수용 근거·완화책**: **실측 시편 없음.** base 85 MPa 도 duty 0.20 도 문헌 라벨이며 우리 프린터·필라멘트로 만든 ASTM D790 시편으로 확인된 적이 없다. NASA-STD-7009B Input Pedigree 가 낮은 항목이고 이것이 Validation 레벨 1 의 직접 원인이다. 레벨 2 로 올리는 최소 경로: PLA 인장/굽힘 시편 실측(D638/D790). 그 전까지 위험 수용으로 진행한다.

### `req~pla-thermal~1` — 하중경로상의 PLA 부품은 사용 중 표면온도를 PLA 유리전이온도(57 도) 미만으로 유지 shall.

- **성공기준**: 정상 사용 중 하중경로 PLA 부품 표면온도 < 57 도
- **수용 근거·완화책**: **두 개의 미해석 열원이 남아 있다.** (1) 여름철 실내주차 차실온도는 외기보다 10~20 도 높아 50~60 도에 접근·초과한다 - PLA Tg 55~60 도와 정면충돌하며 차실 온도해석은 하지 않았다. (2) 기어 자기발열: 손실 = (1-eta) x 전달동력 을 방열면적·대류로 푸는 열평형 모델이 없다. 문헌 실측은 프린트 기어가 파손보다 용융으로 죽는다고 보고한다. 완화책 3가지를 비용순으로 남긴다 - (a) 90 도 2 h 어닐링(크리프 저항 최대, 거의 무료), (b) 직사광 부위 도장/UV 클리어, (c) 하중경로 부재만 PETG/ASA 로 예외(헌법 결정1 과 충돌 - 사용자 결정 필요). 헌법이 전 PLA 를 확정했으므로 변경 제안이 아니라 한계 고지로 남긴다.

### `req~ground-clearance~2` — 프레임·마운트·배터리·차체·조향·전축의 최저점은 지상고 120 mm 이상으로 shall. 파워트레인 최종단 대기어는 카트급 지상고(25~40 mm)로 별도 분류하고 스키드 가드를 권고한다.

- **성공기준**: chassis / battery / body / steering / front_axle 최저 z >= 120 mm. 파워트레인 최저 z 는 축높이 225 - 최종단 팁반경 191.2 = 33.9 mm 로 수치 명기.
- **수용 근거·완화책**: 실측: chassis 125.0 / battery 206.0 / body 155.0 / steering 186.0 / front_axle 128.5 mm 는 전부 120 이상. 파워트레인만 33.9 mm 다. **재분류는 자율 판단이며 사용자 확인 항목이다.** 33.9 mm 를 120 으로 올리려면 감속비를 3단으로 쪼개 최종단 모듈/잇수를 줄이거나 축을 오프셋해야 하는데, 후자는 반축 동축 구조를 버리는 재설계다. 완화책: 스키드 가드(희생판) 부착 + 과속방지턱·비포장 회피를 사용 조건으로 명시. (참고: 파워트레인 최저점 줄은 test_geom3d 후반부에서 나오므로 스위트가 완주해야 '결과(실측)' 칸이 채워진다.)

## 7. 부록 — 요구사항별 근거(Rationale)와 출처

| ID | 근거 | 출처 |
|---|---|---|
| `req~design-mass~1` | 헌법 결정2. 전 PLA/TPU 구성의 상한이자 트랙션 캡·프레임 하중·서스펜션 사이징의 유일한 질량 입력이다. | owner(AUTONOMOUS_QUEUE 결정2) |
| `req~traction-cap~1` | 타이어가 더 전달하지 못하는 물리 천장에는 안전율을 곱하지 않는다 - 곱하면 존재하지 않는 하중을 설계하게 된다. 캡 초과분은 슬립으로 빠져나간다. | owner(결정2) / driveline_pla.derive |
| `req~top-speed~1` | 저속 근거리 용도. 실모터 3000 rpm 정격과 휠 D450 에서 필요한 감속비를 고정한다. | owner |
| `req~all-polymer~1` | 헌법 결정1(전부 PLA/TPU 복원, 금속 프린트 부품 제로). 알루미늄은 프레임 압출재에만 남는다. | owner(결정1) |
| `req~braking-arch~2` | rev1(회생 단독)은 R2 안전개정으로 폐기됐다. Kelly KLS-N 매뉴얼이 'regen is not a safe function' 을 명시하고, 실산출 회생 감속도는 0.166 g(정지거리 38 m), 만충 시 0 이다. PLA 마찰 로터는 Tg 57 도 물리한계로 상용제동에 쓸 수 없다. | owner(결정1) + R2 안전개정 |
| `req~backup-brake~1` | R2 안전개정. 회생이 죽는 조건(만충·컨트롤러 고장·저속)에서 차를 세울 유일한 수단이다. 듀티가 비상·주차 전용이라 열부하는 미미하고, 로터·캘리퍼는 베어링·볼트와 같은 COTS 예외로 둔다(프린트 금속이 아니다). | owner(R2 안전개정) |
| `req~reducer-arch~2` | rev1 은 17T/47T i7.6436 이었다. R2 실모터(BLDC-D130BLD3000, 정격 3000 rpm) 확정으로 필요 감속비가 6.36 으로 내려가 잇수를 재선정했다. 17 과 43 은 서로소라 마모가 전 이빨에 분산된다. 헤링본은 축추력이 상쇄되고 실측 파괴토크 최강 치형이다. | owner(결정3) + R2 개정 |
| `req~stage-module~3` | rev1(m5.5/m7.5)은 i7.64 기준, rev2(m6.0/m8.0)는 R2 감속비 6.398 기준이었다. rev3 은 fea_gear 실측 스윕이 KF 1.7 -> KF_EXT 2.09 를 요구해 한 그리드씩 올린 값이다(sigma는 m^-3 로 떨어지므로 모듈 상향이 유일한 복구 경로). | derive / fea_gear 실측 스윕(2026-07-31) |
| `req~diff-arch~1` | 헌법 결정4. 프린트 가능한 최소 부품수로 좌우 회전차를 흡수한다. | owner(결정4) |
| `req~bevel-no-herringbone~1` | 베벨은 헤링본이 아니다. 구버전은 평행축용 보너스를 베벨에 곱해 차동 모듈을 과소 산출했다 - 결정4 에서 버그 제거로 확정했다. | owner(결정4) |
| `req~hub-bearing~1` | 헌법 결정4. 반축 지름과 허브 보어의 인터페이스를 고정한다. 얇은 단면 시리즈라 하우징 외경을 키우지 않는다. | owner(결정4) |
| `req~module-policy~1` | 헌법 결정5. 호빙 커터 카탈로그 제약은 FDM 에 무의미하므로 표준모듈 반올림 낭비(예: 6.22 -> 8)를 하지 않는다. | owner(결정5) |
| `req~backlash~1` | 헌법 결정6. FDM 치수공차·열팽창·표면 거칠기를 흡수해 락업을 막는다. 슬라이서 옵션이 아니라 CAD 치두께 감소로 넣어야 재현된다. | owner(결정6) |
| `req~root-fillet~2` | rev1 은 0.38 x m 이었다(문헌 권장대역 0.3~0.4 x m 의 중앙). 2026-07-31 fea_gear 스윕에서 0.38 x m 의 실측 Kt 가 허용을 넘어 인쇄 가능한 최대 필렛으로 올렸다. 기하 상한은 0.58 x m(인접 필렛 2개가 뿌리 랜드를 다 먹는 지점)이고 0.50 x m 은 1.3 mm 랜드를 남긴다. | FEA(fea_gear 스윕) / SPEC_SHEET |
| `req~kf-ext~1` | 코드 기본 KF = 1.7 은 구 유성 sun(z24) 풀필렛 FEA 에서 나온 값이다. 2026-07-31 fea_gear 스윕이 지배기어(2단 피니언 17T)에서 Kt = 1.81(von Mises) ~ 2.09(최대주응력)를 실측했다. gear_face 의 루트가 트로코이드가 아닌 반경직선 근사라 치근이 얇으므로 실측 상한을 채택한다. | FEA(FreeCAD + CalculiX, fea_gear 스윕) |
| `req~gear-stress~1` | 프린트 기어의 1차 파괴모드는 이뿌리 굽힘이다. 한 메시는 단일 공통 모듈이고 최약(잇수 최소) 기어가 사이징을 지배한다. | derive / fea_gear |
| `req~pla-allowable~1` | base 85 MPa(문헌 굽힘 70~110 밴드) x 채움 1.0 x 방향 flat 1.0 x 층 0.2 mm x 25 도 x duty continuous 0.20 = 17.0 MPa. 헤링본은 접촉선 중첩으로 1.15 를 곱한다. | COEFFICIENTS.md / driveline_pla.pla_allowable |
| `req~pla-sustained~1` | R1 리서치 채택. PLA 는 시험한 7종 중 크리프가 최악이고 문헌은 지속하중을 항복의 약 1/4 로 낮추라고 시사한다. 17.0 MPa 을 프레임·서스펜션 암·시트빔 같은 상시하중 부재에 쓰면 3~4배 비보수적이다. 하중유형별 허용치 이원화가 그 처방이다. | research/BEST_PRACTICES.md B-2 (R1 채택) |
| `req~tpu-sustained~1` | TPU 95A 의 지속압축 지배모드는 크리프 파단이 아니라 압축 세트(영구변형)다. 따라서 PLA 의 5.0 MPa 을 그대로 쓰면 안 된다. 문헌 관리기준인 지속 압축변형률 15% 를 할선계수 E_sec 8.0 MPa 로 응력 환산해 1.20 MPa 을 지속허용으로 쓴다. | research/BEST_PRACTICES.md B-5 (R1 채택) / suspension3d |
| `req~pla-thermal~1` | Tg 를 넘으면 강성이 급락해 모든 사이징이 무효가 된다. 마찰 제동을 삭제한 근거이기도 하다. | owner(결정1) / COEFFICIENTS.md |
| `req~motor-cots~1` | R2 COTS 확정. 가정 모터(32 N.m @ 3600 rpm)를 실구매 가능한 48 V 3 kW 모터로 교체하고 감속비·모듈을 그 실스펙으로 재산출했다. 1~2 kW 급은 40 km/h + 15% 등판 동시요구(>= 2.93 kW)에서 물리적으로 탈락함을 증명했다. | owner(R2) / research/COTS_SELECTION.md 5.1 (제조사 도면 판독) |
| `req~pinion-hub-adapter~1` | R2 발견. PLA 에 키홈을 직접 파면 키 지압이 23 MPa 로 허용 17 MPa 을 넘는다. 어댑터는 베어링·볼트와 같은 COTS 예외로 둔다. | owner(R2) / research/COTS_SELECTION.md 5.2 |
| `req~no-interference~1` | D7(크로스레일 - 반축 관통) 실사고. 부품 소유자가 다르면 지정 쌍만 보는 검사에는 사각지대가 생긴다 - 전 리프 조합을 bbox 로 예선하고 boolean 으로 실측한다. | interference.py / assembly.vehicle_interference_report |
| `req~bed-fit~1` | '바로 프린트' 패키지의 최소 조건. 베드를 넘는 부품은 STL 이 있어도 못 뽑는다. | gearbox_spur3d.BED / parts_export |
| `req~oversize-split~1` | 최종 산출물이 STEP 어셈블리가 아니라 '바로 프린트 -> 조립 -> 구동' 제조 패키지로 격상됐다. 초과 부품은 STL 만으로는 납품이 아니다. | owner(최종 목표 격상) / parts_export |
| `req~sector-split~1` | 2단 대기어 팁경이 베드를 넘는다. 치근을 자르면 이빨이 죽으므로 절단면은 반드시 이빨 사이 공간의 중심이어야 하고, 랩 조인트는 치근 반경보다 안쪽에 있어야 치형을 보존한다. | gearbox_spur3d / parts_export |
| `req~ground-clearance~2` | rev1 은 전 서브시스템에 120 mm 를 요구했다. 120 mm 는 일반도로 승용 라벨인데 본 차량은 최고 40 km/h 포장면 전용 카트급이고 실제 카트 지상고는 25~40 mm 다. 최종단 대기어는 출력축 = 반축과 동축이라 축높이에 고정되며 배치(포즈)로는 올릴 수 없다 - 감속기 기하(단수/모듈)의 문제다. | owner 재분류 근거 = AUTONOMOUS_QUEUE W2-INT 로그 / frame3d.GROUND_CLEAR_MIN |
| `req~frame-strength~1` | 프레임은 차량 전체 하중을 받는 유일한 금속 구조다. 그리고 이 항목은 프로젝트에서 몇 안 되는 **독립 oracle**(derive() 를 쓰지 않는 경로)이다 - 상용 솔버(CalculiX)와 손계산이 서로를 검증하므로 자기일관성 검사가 아니다. | fea_frame / fea_frame_full |
| `req~joint-sf~1` | 조인트는 단일 고장점이라 부재보다 높은 SF 를 요구한다. T슬롯 프레임에서 '슬롯 평행' 하중은 마찰뿐이므로 1차 하중경로로 쓸 수 없다 - SF 숫자가 커도 미끄러지면 위치를 잃는다. | joints.py (VDI2230 계열 손계산 + 용량경로 비교) |
| `req~bump-steer~1` | 범프스티어는 조향암 높이(타이로드 내측 z)의 실제 게이트다. 노면 입력이 조향으로 되먹임되면 저속에서도 직진 안정성을 잃는다. | steering_kin.bump_steer |
| `req~steering-ackermann~2` | rev1 은 평균 75% 이상이었다. 저속 차량에서 100% 초과(과애커먼)는 외측 타이어를 끌고, 30% 미만은 내측을 끈다 - 상한과 하한이 모두 있는 밴드 요구가 옳다. | steering_kin |
| `req~range~1` | 저속 근거리 용도의 사용성 하한. 구버전은 목표 항속에서 배터리 용량을 역산했으나 R2 실물 팩과 어긋났다 - 이제 실물 팩이 1차이고 항속은 결과로 보고한다. | owner |
| `req~print-conditions~1` | 치면 접촉하중이 층 평면 안에서 전달되어야 가장 약한 방향(층간 분리)에 걸리지 않는다. 이 방향 조건이 곧 pla_allowable 의 k_orient = 1.0(flat) 가정의 전제이므로, 방향을 바꾸면 허용응력이 0.60 배로 떨어져 전 기어 사이징이 무효가 된다. | PRINT_PLAN(parts_export) / driveline_pla.pla_allowable |
| `req~single-source~1` | D8(차동 m5 하드코딩), B1(유도 3중복), B6(질량 폼팩터 이중정의)가 전부 이 규칙의 위반이었다. 테스트도 설계값을 재선언하지 않고 derive() 를 불러 검증해야 한다. | OPUS_GUIDELINES B1 / E |
| `req~regen-manifest~1` | 납품 사이트에 구버전 렌더가 섞여 들어갔다. 원인은 재생성이 '사람이 기억해야 하는 체크리스트'였기 때문이다. 산출물의 유일한 생성 경로를 만들고 해시로 강제하면 사이트가 조용히 옛 그림을 보여주는 경로가 사라진다. | G5 regen.py / research/BEST_PRACTICES.md A1+A4 |
| `req~regulatory-envelope~1` | 향후 등록 경로를 막지 않기 위한 상한. 현 설계는 전 항목에 큰 여유가 있다. | 자동차관리법 시행규칙 별표1 |
| `req~trellis-mass~1` | EXO-1 이 채택한 연직 1.5 kN 등급은 PLA 트러스에 매우 비싸다. 등급을 낮추면 질량이 선형에 가깝게 떨어지지만(1500N 55.3 / 1200N 46.7 / 1000N 40.6 / 700N 32.1 kg, 해석 상한 기준) 그것은 안전 여유를 파는 거래이므로 설계자가 임의로 정할 사안이 아니다. req~design-mass~1(150 kg) 과 정면으로 충돌한다. | owner(AUTONOMOUS_QUEUE EXO-1 완료 결정카드 2026-08-02) |
| `req~exo-package~1` | EXO-1 의 이격 검사 대상은 축크로스/척추/배터리/새들/휠 5종뿐이었다. 시트·서스펜션·랙·칼럼·모터는 검사되지 않았고, 트러스를 차량에 얹은 EXO-2 에서 전부 드러났다. 2차 구조물이라도 점유공간을 침범하면 차가 성립하지 않는다. | derived(EXO-2 통합 실측 2026-08-03) |
| `req~steer-sweep~1` | 차량 레벨 간섭검사는 중립 자세 하나만 본다. 전륜은 킹핀축 둘레로 돌고 스크럽 반경이 80 mm(킹핀 y=545 vs 휠 중심 y=625)라 록 근처에서 타이어 뒤안쪽 모서리가 크게 안쪽으로 휘둘린다. 이 회전 포락은 지금까지 한 번도 검사된 적이 없다. | derived(EXO-2 조향 포락 실측 2026-08-03; 타이어 폭 65 반영 재측정 2026-08-07) |

---

재생성: `PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/validation.py` (게이트로 쓸 때는 `--strict`). 원본은 `car/requirements.json` — 에이전트는 status / evidence / notes / result_probe 만 수정한다. statement / verify_method / success_criteria / id 변경은 사용자 승인 항목이다. 항목 삭제 금지 - 폐기는 status 로 표현한다.

치수는 `SPEC_SHEET.md`, 부품·원가는 `BOM.md`, 프린트 공정은 `PRINT_PLAN.md`, 조립은 `ASSEMBLY.md`, 계수 출처·신뢰라벨은 `COEFFICIENTS.md`.
