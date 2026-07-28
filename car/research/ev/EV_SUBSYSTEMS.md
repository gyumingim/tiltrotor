# DIY 전기 마이크로카 — 서브시스템 설계 조사 (공식·수치·출처)

**작성** 2026-07-28. Sonnet 서브에이전트 6개 병렬. 차량 기준 L3.0×W1.5m, 알루미늄 8080 프레임,
저속 ~40km/h, 후륜구동. **총중량은 바텀업 산출**(아래 §7). 모든 계수 라벨, 실측 나오면 교체.

> 실차 앵커: 르노 트위지 450kg(2.34×1.19), 시트로엥 Ami 471~485kg(2.41×1.39). 양산 강철차 기준.

---

## 1. 파워트레인 (모터·컨트롤러·감속)

**도로부하식**: `F = Crr·m·g·cosθ + ½ρ(CdA)v² + m·g·sinθ + m·a·λ`, `P_elec = F·v/η`
계수: Crr 0.012, CdA 0.70 m²(박스형 DIY), λ 1.05, η 0.88.

| 조건 | P_elec |
|---|---|
| 40km/h 평지 순항 | **1.2 kW** |
| 15% 등판 40km/h | 8.0 kW |
| 15% 등판 15km/h 크롤 | 2.8 kW |
| 0→40 10초 피크 | 6.7 kW |

→ **연속 2.5~3kW, 피크 6~8kW.** 실차 대조: 비로4·스쿼드2×2·사일런스S04 6kW.
바퀴 472rpm@40km/h → 감속 ~7.85:1. 모터토크=바퀴토크/비.
- 모터: **QS205 3kW 허브(직결, 최간단)** 또는 Golden Motor HPM5000B(13/45N·m)+8:1
- 컨트롤러: **72V** 권장(전류 절반), Kelly KLS/Sabvoton SVMC72150/VESC ~150A
출처: [ecomodder road-load](https://ecomodder.com/wiki/Road_Load_Equation), [x-engineer EV energy](https://x-engineer.org/automotive-engineering/vehicle/electric-vehicles/ev-design-energy-consumption/), [QS205](http://www.qs-motor.com/product/3000w-spoke-hub-motor-for-electric-motorcycle/), [Kelly KLS](https://kellycontroller.com/controllers/brushless/)

## 2. 구동계 (기어·차동·샤프트·베어링)

**토크 사슬**: 트랙션한계 F=μ·W_rear, T=F·r. 모터한계 T=T_motor·i·η. 설계토크=min×Ks(1.5).
- 트랙션 337 N·m / 모터한계 217 N·m / 연속 37 N·m (강철 기준 조사값)
- **Lewis**: `σ=F_t/(b·m·Y·Kv)`, F_t=2T/(m·N), Kv=6/(6+v)
- **샤프트 비틀림**: `d=(16T/(π·τ))^⅓`. 강철 1045 τ_allow 84 MPa(키홈) → 반축 25.4mm(1인치)
- **베어링 L10**: `C=P(L/1e6)^(1/p)` → 6kN이면 충분(과설계 주의)
- **DIY 권장**: 차동은 **사서**(고카트 150ft-lb 유닛 or ATV 리어디프), CV축은 ATV 중고. 스퍼단만 자작.
- ⚠️ **PLA 버전**: 우리 도구(driveline_pla.py) — 차량토크엔 링기어 Ø656mm급, 최종단 PLA 물리적 불가.
출처: [Shigley Ch7 샤프트](https://www.secs.oakland.edu/~latcha/me486/BN10/Chap07_10e.pdf), [Lewis](https://www.engineersedge.com/gears/gear-tooth-strength.htm), [고카트 차동](https://www.diygokarts.com/go-kart/axle-differential.html), [ASME 샤프트](https://www.engineersedge.com/mechanics_machines/asme_shaft_design_13712.htm)

## 3. 브레이크

**공식**: `a=v²/2d`, `F=ma`, 하중이동 `ΔW=(h_cg/L)·F`, 바퀴토크 `T=F_wheel·r`,
클램프력 `F_clamp=T/(2·μ_pad·R_eff)`, 라인압 `P=F_clamp/A_piston`, 페달력 `P·A_mc/페달비`.
- 0.7g/9m 설계(최악 0.8g/480kg): **앞 293·뒤 131 N·m/바퀴**(하중이동으로 앞이 2배)
- 서비스계수 1.25 → 앞 366·뒤 164 N·m. **4륜 디스크 필수.**
- 앞 디스크 Ø220(클램프 5200N), 뒤 Ø180. MC 14mm·페달비5 → 페달력 ~199N(20kgf)
- 디스크>드럼(자기배력 계산 위험), 유압>케이블(65bar 못냄). 회생은 뒤축만·보너스(피크 안침)
- DIY: 고카트/ATV 유압 디스크킷, 밸런스바 페달박스
출처: [Firgelli 캘리퍼토크](https://www.firgelliauto.com/blogs/mechanisms/caliper-brake), [하중이동](https://calculator.academy/weight-transfer-calculator/), [페달비/MC](https://www.onallcylinders.com/2014/08/07/pedal-pushers-figure-pedal-ratio-master-cylinder-bore-size/)

## 4. 조향

**애커먼**: `cot δ_o − cot δ_i = w/L`, 회전반경 `R=L/sin δ_o`, 스티어링암각 `γ=atan((w/2)/L)`.
- L_wb 2.1m, 트랙 1.25m, δ_avg 35° → 안쪽 41.5°/바깥 30.1°, **회전반경 4.19m**
- 스티어링비 8:1 → 1.6바퀴 lock-to-lock. 무동력 OK.
- KPI 7~8°, 캐스터 5~8°, 캠버 0°, 토우 살짝 인.
- DIY: 고카트 랙&피니언킷(340~440mm) — 단 <200kg급이라 UTV급으로 업 or 타이로드 M10~12
출처: [RAW 애커먼](https://raw.org/book/kinematics/ackerman-steering/), [조향비](https://www.eng-tips.com/threads/typical-steering-ratios.147689/)

## 5. 섀시(알루미늄 프로파일) + 서스펜션

**프로파일 실측(kg/m, I cm⁴)**: 40×40 **2.36**(I 13.8), 40×80 **4.14**(I 97.7), 80×80 **6.36**(I 172), 45×45 2.00(Rexroth 경량).
**처짐**: `δ=FL³/(48EI)`, 응력 `σ=Mc/I`, E_al 69 GPa.
- 플로어 사이드레일 40×80, 2.2m span, 1962N → δ 6.5mm(L/340), σ 44MPa, **SF 5.5** — 빔은 충분.
- **진짜 약점 = 볼트 조인트**(T-슬롯 체결 7.2kN/개, 모멘트 약함). 서스·모터·시트벨트 노드엔 **거셋/강철 인서트 필수**. 갈바닉 부식 절연.
- **프레임 중량 산출**: 43.7m(레일6m 40×80 + 나머지 37.7m 40×40) → 압출 **114kg** + 체결 15~25% → **130~145kg**. 45×45로 secondary 바꾸면 ~115~125kg.
- 서스펜션: 40km/h면 리지드 가능하나 **볼트 프레임 보호 위해 최소 트래블(50~75mm) 권장**. 트레일링암+오토바이쇽. `k=m_corner·(2πf)²`, f 1.2Hz → ~33 lb/in 휠레이트.
출처: [8020 40-8080](https://8020.net/40-8080.html), [Bosch Rexroth 기술데이터](https://airlinemedia.airlinehyd.com/Literature/Manufacturer_Catalogs/Bosch%20Rexroth/AluminumFraming_Sec19_Tech_Data.pdf), [T슬롯 강도](https://anglelock.com/blog/t-slot-aluminum-strength-vs-welding), [Penske 라이드주파수](https://www.penskeshocks.com/blog/natural-frequency-ride-frequency-cpm-in-race-suspension)

## 6. 배터리 + HV 전기

**팩에너지**: `kWh = range·소비/1000 / DoD`. 소비 70Wh/km(트위지 63 실측), DoD 0.8 → **3.5kWh**.
- 구성: NMC 20S12P(240셀, 72V) or LiFePO4 24S1P(EVE LF50K). 연속46A/피크124A@72V.
- **팩 중량**: NMC **~22~24kg**(161Wh/kg 팩), LFP 현대 대형각형 **~30~32kg**(115Wh/kg), 구형LFP 42~56kg.
- BMS: **≥100A**(Daly 20S/24S 72V 100A, JK-BD6A24S10P). 컨택터 EV200+프리차지(R=150Ω,τ=RC).
- 퓨즈 **ANL 100~150A**(AIC 6000A, MEGA 금지). 6AWG 메인. 충전 Delta-Q 72V/12A(4.5h). 12V DC-DC 240W.
- **안전**: >60V HV취급, 절연저항 ≥100Ω/V. **첫 DIY는 LiFePO4 권장**(열폭주 안전·수명, +8~10kg 감수).
출처: [트위지 소비](https://www.auto-data.net/en/renault-twizy-ze-6.1-kwh-17hp-43848), [Daly BMS](https://www.amazon.com/DALY-LiFePo4-Programmable-Bluetooth-Module/dp/B09794G33N), [ANL 퓨즈](https://www.lithiumpro.co.uk/the-essential-guide-to-lithium-battery-fuses-sizing-types-and-safety), [프리차지](https://www.sensata.com/sites/default/files/a/sensata-how-to-design-precharge-circuits-evs-whitepaper.pdf)

## 7. 바텀업 중량 (레퍼런스 빌드 근거)

레퍼런스: OSVehicle Tabby 섀시 105kg(강철), Wikispeed 590kg(압출Al+카본), Ami 485kg(부품표).
**T슬롯 40×40 1.75~2.36 kg/m, 허브모터 8~10kg, LFP팩 30~32kg.**

| 부품 | kg | 근거 |
|---|---|---|
| Al 프레임(8080/4040 혼합) | 130~145 | §5 길이×kg/m + 체결 |
| 배터리 3.5kWh | 22~32 | §6 |
| 모터+컨트롤러 | 15~20 | 허브 8~10 |
| 휠×4 | 12~32 | 프린트 3 / 실타이어 8 |
| 서스펜션·조향·브레이크 | 30~50 | 부품 소싱 |
| 시트·바디·배선 | 40~60 | |
| **공차 합** | **~250~340kg** | L6e 425kg 상한 내 |
| + 운전자 | 70 | |

**아키텍처 권장**(레퍼런스): 배터리 플로어 매립(낮은 CG, 1.5m 좁은 트랙 전복대비), 2인 side-by-side,
볼트 압출프레임(Wikispeed/고카트 선례). **저속이라 듀얼 허브모터(전자차동)가 자작 최소** — 단 사용자는 기계식 차동 자작 원함.
**교훈**: BMS 필수(무시하면 화재), 배터리용량 과대추정 주의, 좁은트랙 전복주의, 문서화 규율.
출처: [Tabby](https://en.wikipedia.org/wiki/OSVehicle_Tabby), [Wikispeed](https://wiki.opensourceecology.org/wiki/Wikispeed_SGT01), [Ami 스펙](https://store.citroen.co.uk/files/static/a3a021cf/CTB13271_Ami_Technical_Specs.pdf), [L6e/L7e](https://en.wikipedia.org/wiki/Quadricycle_(EU_vehicle_classification))

---

## 미해결/결정대기
- **구동계 재료**: 전부 PLA면 최종단 Ø656mm 링기어(불가) → 최종단 금속 하이브리드 vs 모터토크↓ vs 허브모터. 사용자 결정 대기.
- 총중량은 부품 확정되며 §7 표로 수렴.
