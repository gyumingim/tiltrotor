# 공식 프로베넌스 감사 — "임의로 짠 것 / 구식 공식" 검증

**요청**: "공식 안쓰고 임의로 그냥 짠 부분이나, 구식 공식 쓴 부분 있는지 검증."

이 문서는 도구의 **모든 물리 모듈(40+ 파일)**을 두 번의 독립 감사(A: 공력·구조·공탄성 / B:
비행역학·추진·시스템·V&V)로 훑어, ① **구식/폐기 공식**, ② **근거 없이 임의로 짠 공식**,
③ **근거 없이 선택된 상수(picked constant)**를 가려낸 결과다. 각 항목에 **근거·민감도·영향·조치**를 붙였다.

> **핵심 결론**: **구식 공식은 0개**(모든 고전 방법이 현행 정통 — Theodorsen·p-k·Houbolt-Reed·
> Southwell·Coleman-Feingold·Tsai-Wu·CLT·Pratt-Walker·MIL-STD-1797A는 오래됐지만 **폐기 아님**).
> **임시(ad-hoc) 공식 2개 + 선택 상수 2개를 근거 있는 공식/기하로 교체**했고, **감사가 지목한
> 최우선 항목 1개는 직접 물리 유도로 검증한 결과 오탐(false positive)** 이었다. 남은 선택 상수는
> 물리를 날조하지 않고 **정직 라벨 + 민감도 밴드**로 투명화했다(§3).

---

## 1. 임시 공식 → 근거 있는 공식으로 교체 (FIXED)

| 위치 | 예전 (임의/임시) | 교체 (근거) | 근거 |
|---|---|---|---|
| `jsbsim_fdm._derivatives` `Cmq` | `-2·CLa·(0.5+2·sm)` (날조된 상관식, 날개 양력기울기에 묶음) | `Cmq = -2·η_t·a_t·V_H·(l_t/c̄)` — **툴이 사이징한 꼬리 기하**에서 | Nelson *Flight Stability* 2nd ed. eq. 2.55 (피치댐핑은 꼬리체적량) |
| `jsbsim_fdm._derivatives` `Cmde` | `-0.5` (허공에서 뽑은 값) | `Cmde = -η_t·a_t·V_H·τ_e·δ_max` — 꼬리 승강타 파워 | Nelson eq. 2.30 / fig. 2.21 (τ_e≈0.5 @ c_e/c~0.3) |
| `control_schedule._scaled` `z_sp` | `z_sp = z0/V` (**ζ_sp ∝ 1/V**로 주장) | `z_sp = z0` (**속도무관**) | Frozen-derivative 결과: `2ζω=-(M_q+Z_α/u0+M_αdot)`, 모든 항이 ω_sp처럼 ~V로 스케일 ⟹ ζ=const (Nelson §4.4, Etkin&Reid §6.3) |
| `conversion_corridor` CLmax 손실 | `k=0.20` 블랭킷 상수 | `k = f_immersed · 0.5` — **날개의 실제 로터후류 침수분율(기하)** × 침수단면 손실 | 기하: 디스크/날개 overlap 적분(`propulsion.wing_immersed_fraction`, download factor와 동일 기계). 이 쿼드 config는 f=0.059라 k=0.030 (0.20은 과함) |
| `survivability` 복구높이 | `1.5 · Vstall²/2g` 블랭킷 마크업 | `(1+1/LD)·(1.3·Vstall)²/2g` — **인용 복구속도 + 설계 자신의 L/D** | V_ref=1.3·Vstall (FAR/CS-23 stall margin) + 1차 항력할증 1/LD_max. 14.8→17.8 m, 이제 설계 공력에 반응 |

**숫자 변화(레퍼런스 설계)**: Cmq −8.06→−5.49→(다운워시지연 결합) **−7.45**, Cmde −0.50→−0.20 (꼬리 기하 근거,
해석적 단주기 ζ=0.51). CLmax손실 k=0.20→**0.030**(기하). 복구높이 14.8→**17.8 m**(인용 V_ref+실 L/D).
control_schedule: 예전엔 dive에서 bare ζ가 0.28로 크레이터 → "dive에서 under-damp, 스케줄 필수"라
결론냈는데, **이건 순전히 ζ∝1/V 인공물**이었다. 올바른 const-ζ로는 **고정 크루즈 게인이 전
envelope에서 Level 1 유지**(stall ζ=0.93→dive ζ=0.42, 둘 다 L1 밴드 [0.30,2.0] 안). 즉
**게인스케줄의 진짜 이득은 "레벨 구제"가 아니라 "목표 ζ=0.70 유지(감쇠 조정)"** — 모듈이 이제
`scheduling_improves_level`(여기선 False)과 `scheduling_tightens_damping`(True)을 **각각 정직하게 계산**한다.

## 2. 감사 최우선 지목 항목 → 직접 검증 → **오탐 (false positive)**

**`whirl_flutter._proprotor_hub_derivatives`의 `K = ½ρc·a0·V²`** 를 감사 A는 "국소 동압이니
`½ρW²`(W=√((Ωr)²+V²))여야 한다 — 모든 훨플러터 숫자에 영향"이라며 최우선으로 지목했다
(delta3의 M_θ가 W²를 쓰는 것과 대비).

**직접 물리 유도로 검증한 결과 V²가 맞다:**
- 샤프트 틸트 θ는 **페더링(feather)이 아니다.** 자유류의 면내성분 `Vθ`가 접선속도를 변조: `δU_T = Vθ·cosΨ`.
- 받음각 변화: `Δα = -Δφ = (U_P/W²)·δU_T = (V²/W²)·θ·cosΨ` — **틸트→AoA 이득에 V²/W² 인자**가 붙는다.
- 양력 섭동: `ΔL = ½ρW²c·a0·Δα = ½ρW²c·a0·(V²/W²)θ = ½ρc·a0·V²·θ` — **W²가 상쇄되고 V²만 남는다.**
- 이는 프롭로터가 **"핀"처럼 자유류 동압 ½ρV²로 측력**을 낸다는 물리(Ribner NACA Rep. 820,
  propeller-in-yaw)와 일치. W²(팁속도 동압)를 쓰면 측력이 비물리적으로 수십 배 커진다.

**실증**: W²로 바꿔 돌려보니 레퍼런스 설계가 38.9→1.0 m/s로 즉시 발산, XV-15 코어 검증도
144kt→inf로 붕괴 → W²가 틀렸다는 확증. **V² 유지**하되, 코드/문서에 **W²로 재-지목되지 않도록
상쇄 유도를 명시**했다. delta3의 W²는 δ₃가 **직접 페더링**(Δα=Δθ)이라 옳고 — 둘은 물리적으로
다른 미분계수다.

> **교훈**: 감사(사람/에이전트)의 지목도 물리로 재검증해야 한다. "인정된 공식이 있는데 손으로 짰다"는
> 지목이 실제로는 두 개의 서로 다른 미분계수(틸트 vs 페더링)를 혼동한 것이었다.

## 3. 선택 상수 원장 — 정직 라벨 + 민감도 (물리 날조 없이 투명화)

이 값들은 **개념설계 스크린용 선택 상수**다. 새 공식을 심으면 §2처럼 틀릴 위험이 있어, **근거·민감도·영향**을
명시하고 필요한 곳은 **민감도 밴드**를 출력하게 했다(값이 헤드라인을 조용히 좌우하지 못하게).

| 상수 | 값 | 근거 상태 | 영향 / 조치 |
|---|---|---|---|
| `whirl_flutter.BLADE_MASS_FRACTION` | 0.30 | **🔴 결함 확인 (2026-08-28, 미수정)** | 그룹 질량이 *로터* 질량(디스크면적 법칙)이던 시절 "블레이드가 그룹의 30%"로 보정됐는데, 그 자리를 **모터 회귀**가 대체하면서 분모의 의미가 바뀌었다. 결과: 블레이드 질량이 기하 계산 **5.27g** 대비 **29.93g (5.7배)**. 외부 대조 — APC 12×6E(같은 크기)는 허브 포함 2엽 전체가 19~22g. 이 질량을 `whirl_flutter`·`whirl_flutter_flap`·`blade_structure`가 읽고, `optimize`가 플랩 훨플러터 마진을 무겁게 벌점한다. **해법은 다른 분율이 아니라 방향 반전**: 블레이드 질량을 기하+밀도에서 계산하고 그룹 질량이 그것을 받게 한다 |
| `optimize.ROBUST_HOVER_THRUST_HEADROOM` | 0.15 | **⚠️ 재보정 필요 (2026-08-28)** | 근거는 "섭동 표본 ~29%가 창 밖"이라는 몬테카를로인데, 그 보정은 `hover_thrust_margin`을 **고정 +25° 콜렉티브에서 읽던 시절**의 값에 대해 이뤄졌다. 이제 곡선의 실제 최대값을 쓰므로 같은 설계의 마진이 커졌고, 문턱이 헐거워졌다. 현재 실측 마진은 R=0.14에서 0.01~0.04, **R=0.15에서 0.174** — 문턱 0.15와 거의 맞닿은 칼날이라 로버스트 최적화가 R=0.16으로 밀린다. **조치**: 몬테카를로 보정을 새 측정량으로 재실행 |
| ~~`prop_forward` 코드 정규화 상수 `1.27`, `(1+λ)/(1+λ/2)`~~ | — | **✅ 제거 (2026-08-28)** | 상수 자체가 사라졌다. 세 코드 형상을 요청 솔리디티로 **수치 정규화**(`at_solidity`)하니 손으로 맞춘 상수가 필요 없다. 게다가 그 상수들은 [0,1]에서 적분돼 **루트 컷아웃을 빼먹고** 있었고, 실현 솔리디티가 betz 0.893 / ellipse 0.808 / linear 0.806 ×목표로 **서로 달라** 코드 형상 트레이드가 형상이 아니라 면적을 재고 있었다. 이건 "선택 상수"가 결함을 숨긴 실제 사례다 |
| ~~`prop_forward` `in_literature_band` 0.40~0.70~~ | (0.40, 0.70) | **✅ 인용 확보 + 실측점 정박 (2026-08-28)** | `CRUISE_RPM_RATIO_BAND`로 명명하고, 밴드 중앙 근처의 **실제 비행 설계점** `CRUISE_RPM_RATIO_FLOWN = 0.625`(호버 3200 → 순항 2000 rpm)로 정박. IIT Kanpur 가변피치 쿼드 바이플레인 VTOL, BEMT 실험검증 + 축소 시제기 비행(arXiv:1801.02938, 문헌 §62.1). **아키텍처 사실**임을 테스트로 잠금 — 고정피치는 이 밴드에 도달할 수 없다(늦추면 윈드밀링) |
| `prop_forward.MIN_RPM_FRACTION` | 0.35 | **⚠️ 여전히 선언값 (미해결)** | 가변피치 최적이 **이 구속에 붙는다**(0.400). 이를 결정할 미모델 물리 2가지: 모터/ESC 효율 vs rpm, 콜렉티브 기구 4벌의 질량. 코드가 `bound_driven`으로 자진 보고한다. 문헌 실측점 0.625가 **이 구속보다 높으므로** 가변피치 이득은 현재 낙관 편향 — 정량화 진행 중 |
| `weights` 콜렉티브 기구 질량 | **부재** | **⚠️ 미해결 공백 (2026-08-28 재확인)** | 아키텍처 손익분기가 개당 **96g**인데 모델에 항목이 없다. 문헌 조사로도 못 메웠다: 동급 VP 쿼드는 전부 **모터 1기 + 전동장치** 구성이라(가변피치와 로터별 rpm 제어가 대체재이기 때문) 질량 데이터가 우리 4모터 구성에 전이되지 않는다(문헌 §62.5, §62.7) |
| `aeroelastic_tailoring` η | 0.5 | ψ=D16/√(D11·D66)는 **CLT 근거**; GJ_eff=GJ(1+ηψ)의 η만 선택 | **민감도 밴드 출력**: 발산이득 10.5%(η=0.3)~23.1%(η=0.7). 부호·추세는 η무관. 단면-분해 coupled EI-GJ-K 빔(Weisshaar 1981)이 η를 확정 |
| `whirl_flutter` overhang `a` | 0.6c+0.5R = 172mm | 선택; XV-15 앵커. **✅ 민감도 측정 완료 (2026-08-28) — 지배하지 않음** | 구조 위상이 달라 더 클 수 있다: XV-15는 파일런이 날개끝(탄성축=날개)이지만 우리는 로터가 날개에서 앞뒤로 뻗은 **붐 위**라 붐 뿌리 피벗이면 a ~ 붐 반길이 262mm(1.5배). 지렛대를 100~360mm(3.6배)로 흔든 결과 V_whirl 76.0→54.0 m/s로 **요구치를 항상 1.68~2.36배 통과**. 값은 ±50% 불확실하나 **결론 불변** → 두 번째 추정치로 바꾸지 않고 선택 상수로 유지하되 민감도를 코드에 기록 |
| ~~`conversion_corridor` CLMAX_TILT_LOSS 0.20~~ | → **k=f_immersed·0.5** | **✅ 근거화 완료** (§1) | 기하 침수분율로 교체. per-immersed 손실 0.5만 인용상수로 남음 |
| `acoustics` K_BB | 1e-7 | V⁶ 다이폴 **스케일링은 근거**(Curle/Lighthill); 절대레벨만 보정 | **의도적 유지**: SKM/BPM 경험상수를 정확히 재현 못 하면 "disclosed 보정"을 "권위 있어 보이는 틀린 공식"으로 바꾸는 꼴(§2 W² 교훈) → 정직 라벨 유지가 더 신뢰성 높음. 대체하려면 SKM(USAAVLABS TR 66-4) 원문 상수 필요 |
| `survivability` CUSHION_REALIZABLE_FRACTION | **아키텍처에서 유도** | **✅ 선택 해제 (2026-08-28)** | 도구가 이제 `variable_pitch`를 아므로 골라 쓸 필요가 없다: **고정피치 → 0.0**(콜렉티브 없이는 로터 KE를 플레어로 못 바꾼다), **가변피치 → 0.10**(여전히 선택, 밴드 0..0.15). 영향이 안전 수치에 직결: HV 무릎이 f=0에서 1.274m, f=0.10에서 1.473m — 고정피치 기체에 0.10을 지고 있던 것은 **아키텍처가 못 주는 생존 높이를 16% 더 주장**한 것이었다 |
| ~~`survivability` RECOVERY_DIVE_MARGIN 1.5~~ | → **V_ref=1.3·Vs + 1/LD** | **✅ 근거화 완료** (§1) | FAR/CS-23 복구속도 + 설계 L/D 항력할증으로 교체 |
| `survivability` MIN_GLIDE_LD | 4.0 | 선택 분류 컷오프 | 경계값으로 표기 |
| `blade_structure`/`ground_resonance` SOUTHWELL_K_LAG | 0.2 | 선택; 에지와이즈 원심강성은 **실제로 작음** | 결론 stiff-inplane이라 강건 |
| `whirl_flutter` NACELLE_STRUCT_FRACTION | 1.2 | 선택(차수) | 훨링 관성 설정 |
| ~~`mesh`/FDM `FDM_STRENGTH_KNOCKDOWN` 0.55~~ | 0.55 | **✅ 인용 확보 (2026-08-28)** | 측정 밴드 안. FDM PLA는 인쇄면 내에서 사출성형의 **70~90%**, Z(층간) 방향은 **40~75%**. 면내 래스터각 영향은 작다(0/45/90° → 55.5/53.5/51.8 MPa, ~7% 폭). 세워 뽑으면 눕힌 것보다 **36% 약함**. 0.55는 층간 밴드 안이고 `pbox`가 이미 ±0.10~0.15로 전파(0.40~0.70)해 실측 밴드와 겹친다. **남은 한계**: 적용될 계수는 **부품별 인쇄 방향**에 달렸다 — 눕혀 면내 하중이면 ~0.8, 세워 층간 하중이면 ~0.5. 스칼라 하나로는 눕힌 부품엔 보수적, 세운 부품엔 낙관적. 진짜 해법은 다른 스칼라가 아니라 **부품별 인쇄방향 입력** |

## 4. 완전 근거 확인 모듈 (조치 불필요)

- **비행/조종성**: `handling_qualities`(현행 **MIL-STD-1797A/8785C Cat B** 정확 전사), `gust`(Pratt-Walker,
  **CS-23.341 현행**), `flight_envelope`(V-n, FAR 66/50/25 gust), `loadcases`(극한계수 1.5), `flightdynamics`
  (short-period/phugoid Lanchester/roll/dutch-roll/spiral, 실 AVL 미분계수 — Nelson/Etkin), `control_design`
  (pole placement Kautsky-Nichols, MIL Level-1 밴드 재사용).
- **공력/추진**: `aero`(NeuralFoil/XFOIL/VLM), `bemt`(Leishman 호버 BEMT + Prandtl 팁손실),
  `propulsion`(운동량이론 + FM κ=1.15), `mission`(Raymer form factor, 난류 Cf), `performance`
  (Traub 2011 전기 endurance/range, Raymer payload-range).
- **구조/공탄성**: `fem`/`fem_shell`(CLT/Tsai-Wu, 좌굴 *BUCKLE), `flutter_modal`(Theodorsen p-k),
  `whirl_flutter_flap`·`whirl_delta3` 코어(Houbolt-Reed/Ribner + δ₃ **W² 정당**), `ground_resonance`
  (Coleman-Feingold), `aeroelastic_tailoring` ψ(CLT), `fsi_twoway`.
- **시스템/V&V**: `reliability`(β=Φ⁻¹, Ditlevsen), `uq`(Sobol/Saltelli SALib), `electrical`(AWG ampacity),
  `weights`(닫힘형 단면적분), `thermal`(Incropera Hilpert Nu), `acoustics` Gutin/Bessel 톤 성분.

## 5. NASA-STD-7009B 신뢰성에의 함의

이 감사는 **입력 혈통(인자 3)**과 **결과 불확실성(인자 4)**을 직접 강화한다: 모든 선택 상수가 이제
**출처추적 가능하게 라벨**되고, 헤드라인 숫자(테일러링 발산이득 등)에 **민감도 밴드**가 붙어 임의값이
결과를 조용히 좌우하지 못한다. §2의 오탐 사례는 **독립 검증(인자 1)**의 실제 작동 예다.

관련: `docs/VV_CREDIBILITY.md`(신뢰성 평가), `docs/VALIDATION_XV15.md`(실기 검증),
`src/tiltrotor/trade_study.py`(민감도).
