# 2020년대 문헌 수집 — 틸트로터 도구 갱신용

**작성** 2026-08-07. 웹 검색 24회 / 약 20개 도메인 / **수집 90편 이상**.

## 0. 이 문서를 만든 이유

기존 인용을 실측한 결과 **두 가지 편향**이 드러났다.

| | 기존 적용 문헌 | 이번 수집 |
|---|---|---|
| 최신 연도 | **2018년에 정지** (Ivler VFS 2022 단 1건 예외) | 2026년 19편 · 2025년 34편 |
| 국가 | **미국 ~80%** (NASA/NACA 14종, MIL-STD, ADS-33) | 중국 18 · 미국 18 · 영국 8 · 이탈리아 5 |
| 검증 데이터 | XV-15 / JVX = **1980년대 실측** | NASA TTR(2018~2024), Archer Maker 풍동, 난징 틸트각 실측 |

고전 정식(Theodorsen 1935 · Houbolt-Reed 1962 · Pitt-Peters 1981 · Coleman-Feingold)은
`docs/PROVENANCE_AUDIT.md`가 "구식 0개"로 판정했고 그 판정은 유효하다 — **교체 대상이 아니다.**
진짜 격차는 아래 네 곳이다.

1. **전환(conversion) 구간 물리 부재** — 호버·순항 2점만 평가. 틸트로터의 본질이 비어 있다.
2. **소음이 Gutin(1936) 단독** — 2025 문헌이 이를 명시적으로 "저충실도"로 분류한다.
3. **검증 데이터 40년 노후** — 현대 프롭로터 실측이 NTRS에 무료로 있다.
4. **프롭-날개 양력증가 미모델** — 다운로드(손실)만 보고 슬립스트림 이득을 안 본다.

## 1. 인용 신뢰 등급 (엄수)

이 리포는 과거 **실재하지 않는 논문 번호가 코드에 들어온 사고**가 있었다. 등급을 반드시 붙인다.

- `[검색확인]` — 검색엔진이 반환한 URL. **본문 미확인.** 이 문서 전 항목의 기본값이다.
- `[전문확인]` — 실제로 열어 읽음.
- `[산술]` — 원문 수치에서 계산해 유도한 값. 원문값처럼 쓰면 안 된다.
- `[판단]` — 우리 판단. 인용 아님.

**코드에 인용을 넣기 전 반드시 `[전문확인]`으로 승격시켜라.**

---

## 2. 전환 구간 (최우선 — 최대 공백)

| 문헌 | 연도 | 국가 | URL |
|---|---|---|---|
| Corridor-constrained incremental TD3 for nacelle tilt scheduling in quad-tiltrotor | 2026 | 중국 | https://www.frontierspartnerships.org/journals/aerospace-research-communications/articles/10.3389/arc.2026.17000/full |
| Interaction effects on the conversion corridor of tiltrotor aircraft (**무료 PDF**) | 2021 | 영국 | https://www.cambridge.org/core/services/aop-cambridge-core/content/view/7DFD55CF238552B699CD447AE1C622DC/S0001924021000336a.pdf/interaction_effects_on_the_conversion_corridor_of_tiltrotor_aircraft.pdf |
| Transition planning and control for tilt-wing VTOL: hardware to flight validation | 2025 | 튀르키예 | https://www.sciencedirect.com/science/article/abs/pii/S1270963825013288 |
| Control allocation design for equal control sensitivity of tiltrotor | 2025 | 중국 | https://www.sciencedirect.com/science/article/abs/pii/S1270963825002056 |
| Dynamic response optimization of tiltrotor based on multibody dynamics model | 2025 | 중국 | https://www.sciencedirect.com/science/article/abs/pii/S0307904X25006493 |
| Numerical simulation of transition aerodynamics of cross-shaped quad-tiltrotor (**오픈**) | 2024 | 중국 | https://www.nature.com/articles/s41598-024-68927-1 |
| Fast control allocation algorithm for tilt-rotor VTOL (**arXiv**) | 2025 | — | https://arxiv.org/pdf/2502.16995 |
| Pigeon-inspired transition trajectory optimization for tilt-rotor UAVs | 2025 | 중국 | http://dx.doi.org/10.3390/drones9060432 |
| Dynamic thrust of propeller in oblique flows in continuous conversion mode | 2025 | 중국 | https://link.springer.com/article/10.1186/s42774-025-00212-9 |
| Numerical Analysis of Multirotor Aerodynamic Interactions in Forward and Transition Flight | 2025 | — | https://arc.aiaa.org/doi/10.2514/1.C038518 |
| Review on aerodynamic modeling and analysis of tiltrotors in various flight modes (**리뷰**) | 2026 | 중국 | https://www.sciencedirect.com/science/article/pii/S1000936126002189 |
| Tilting rotor prediction: reformulated VPM + LES + ML airfoil model | 2026 | 중국 | https://pubs.aip.org/aip/adv/article/16/5/055011/3389420/Tilting-rotor-aerodynamic-performance-prediction |
| Evaluation of mid-fidelity approach for tiltrotor stability derivatives in cruise | 2025 | 이탈리아 | https://www.sciencedirect.com/science/article/pii/S1270963825004559 |
| Optimisation of proprotors for tilt-wing eVTOL aircraft | 2023 | 영국 | https://www.sciencedirect.com/science/article/pii/S1270963823007319 |

**정량 앵커** `[검색확인]`: 나셀각 중~저에서 로터 후류가 **날개 양력 +14%**, 고각에서 **양력 −15% / 항력 −20%**.
전진비행 시 후방 프로펠러 **추력 −24% / 동력 −20%**, 틸트 30°·60°에서도 **추력 −11%**.
코리도 하한 = 날개 실속·피치자세, 상한 = 소요동력·블레이드 플래핑.
rVPM은 **큰 틸트각에서 정확도 저하** → Truong 딥스톨 해석식으로 보정하는 하이브리드가 2026년 해법.

## 3. 검증 데이터 (가장 실용적 — 대부분 무료)

| 문헌 | 연도 | URL |
|---|---|---|
| **Tiltrotor Test Rig Wind-Tunnel Test Data Catalog** | 2024 | https://ui.adsabs.harvard.edu/abs/2024ntrs.rept08170C/abstract |
| Wind Tunnel Performance Tests of a Full-Scale Proprotor on the TTR (**PDF**) | 2021 | https://ntrs.nasa.gov/api/citations/20210021871/downloads/Acree%20TM-20210021871_FINAL.pdf |
| **NASA/TM-20240002116 Fundamental Proprotor Design Considerations** (**PDF**) | 2024 | https://ntrs.nasa.gov/api/citations/20240002116/downloads/Fundamental_Proprotor_Design_Considerations_v2.pdf?attachment=true |
| Investigation of Tilt-Proprotor Loads Correlation: Wind Tunnel vs Comprehensive Modeling | 2025 | https://www.mdpi.com/2226-4310/12/6/452 |
| Experimental aerodynamic interaction, non-parallel tandem dual-rotor (난징항공항천대) | 2025 | https://doi.org/10.3390/drones9050374 |
| An aerodynamic characterization of tilt-rotor aircraft wings based on wind tunnel tests | 2025 | https://pubs.aip.org/aip/pof/article/37/8/087101/3357333/An-aerodynamic-characterization-of-tilt-rotor |
| Experimental investigation of VRS in an eVTOL propeller (Archer Maker 1:4 + PIV) | 2025 | https://www.sciencedirect.com/science/article/pii/S1270963825005462 |
| Reynolds Number Effects on Small-Scale Propellers (Selig/UIUC, **PDF**) | 2014 | https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2014-AIAA-2014-2151.pdf |

**TTR = 26ft 현대 프롭로터(AW609 개조), 축류 273kt까지, 나셀각 30~100° 전환모드 포함** `[검색확인]`.
`validation/`을 1980년대에서 2020년대로 옮길 유일한 무료 경로.

## 4. 소음 (Gutin 1936 → 사다리 위로)

| 문헌 | 연도 | URL |
|---|---|---|
| **Numerical Predictions of Low-Re Propeller Aeroacoustics: Methods at Different Fidelity Levels** (**오픈**) | 2025 | https://doi.org/10.3390/aerospace12020154 |
| Efficient prediction of propeller noise in non-axial uniform inflow conditions | 2024 | https://www.sciencedirect.com/science/article/pii/S1270963824009891 |
| Quasi-compact model for accurate noise prediction of complex rotor configurations | 2025 | https://www.sciencedirect.com/science/article/pii/S0003682X25004001 |
| Low-Fidelity Methodology for Rotor Tonal Noise During Angular Velocity Transients | 2025 | https://arc.aiaa.org/doi/10.2514/1.J066745 |
| Tonal noise prediction using steady RANS + FWH (F1A vs F1C) | 2026 | https://journals.sagepub.com/doi/10.1177/1475472X251407666 |
| Computational Study of Open and Ducted Counterrotating UAV Propeller Noise | 2025 | https://arc.aiaa.org/doi/10.2514/1.J065433 |
| On the perception of noise from a notional eVTOL rotor in hover (JASA) | 2026 | https://pubs.aip.org/asa/jasa/article/159/1/727/3378186/On-the-perception-of-noise-from-a-notional |
| Prediction of perceived annoyance caused by an electric drone noise (JASA) | 2024 | https://pubs.aip.org/asa/jasa/article/156/3/1929/3313919/Prediction-of-perceived-annoyance-caused-by-an |
| Human response to eVTOL drone sound (**오픈**) | 2025 | https://www.frontiersin.org/journals/acoustics/articles/10.3389/facou.2025.1624669/full |
| Improved Conceptual Design of eVTOL Considering Rotor-Rotor Interactional Effects (**한국 IJASS**) | 2025 | https://link.springer.com/article/10.1007/s42405-025-00888-9 |
| EASA 드론(<600kg) 소음측정 가이드라인 + VCA 소음 NPA | 2025 | https://www.easa.europa.eu/en/domains/environment/drones-and-vertical-take-and-landing-capable-aircraft-vca |

`[검색확인]`: **FWH(고) / Hanson(중) / Gutin(저)** 3단계로 문헌이 명시 분류.
원거리 소음은 **수직방향=톤 지배, 유동방향=광대역 지배**. 호버가 가장 성가심 높은 운용 모드.
**음질지표(SQM)가 dBA보다 지각을 잘 포착.**

`[적용 2026-08-28]` **위상 동기화 부분 구현**(`rotor_phasing.py`). 문헌의 "첫 BPF −19 dB"가
어디서 오는지 유도로 확인했다: 로터가 수평면에 있으면 **바로 아래에서 경로차가 0**이라 배열인자가
`|Σ exp(j·m·φ_i)|/N`이라는 등비급수가 되고, 위상을 균등히 벌리면 **로터 수의 배수 차수를 뺀 모든
BPF 조화가 정확히 소거**된다(간격·주파수와 무관한 항등식). 4로터면 1·2·3·5·6·7차가 소거되고
**4·8차는 원리상 불가**.

**−19 dB의 정체**: 이상적으로는 완전 소거(−∞)지만 실제 한계는 로터 간 **진폭·위상 부정합**이다.
잔차 배열인자 ~√(ε²+δ²)이고 ε=5%·δ=5°면 0.10 = **−20 dB** — 문헌값이 정확히 이 하드웨어 한계다.
그래서 도구는 이상값이 아니라 **하드웨어 한계값**을 보고한다.

**정직한 대가**: 이 간격(첫 BPF에서 0.52파장)에서 위상 동기화는 음향 에너지를 **없애는 게 아니라
조향**한다. 하반구 최악 방향은 **−2.0 dB**밖에 안 좋아지고, 스펙트럼이 4차로 옮겨간다.
배송기가 사람 위를 지날 때 **바로 아래 관측자**에게는 큰 이득이지만 옆에서는 아니다 —
좋은 방향만 보고하면 안 되므로 둘 다 반환한다. **질량 비용 0**(제어기가 이미 각 로터의 각위치를 안다).

## 5. 프롭-날개 간섭 / 슬립스트림

| 문헌 | 연도 | URL |
|---|---|---|
| Aerodynamic modeling of DEP with coupling between propellers, wing, and flaps | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S1270963825006091 |
| Study on distributed propeller slipstream lift-enhancing characteristics (**오픈**) | 2026 | https://www.frontierspartnerships.org/journals/aerospace-research-communications/articles/10.3389/arc.2026.16179/full |
| Aero-Propulsive-Elastic Coupled Modeling of DEP with Slipstream Interactions (**오픈**) | 2026 | https://doi.org/10.3390/aerospace13070613 |
| Aerodynamic optimization of wings under slipstream effects | 2026 | https://www.sciencedirect.com/science/article/abs/pii/S1270963826003111 |
| Quasi-3D high-lift wing design considering 3D slipstream effects | 2024 | https://www.sciencedirect.com/science/article/pii/S1000936124002528 |
| Numerical Investigation of High-Lift Propeller Positions for DEP | — | https://arc.aiaa.org/doi/10.2514/1.C037248 |

**저충실도 모델과 판정** `[검색확인]`: **Smelt & Davies** = 양력증가 과소평가(대칭익·설치각 0·저추력에서만 타당),
**Jameson** = 전반적으로 정확하나 단일 프로펠러에서 과대평가.
우리 `download_model.py`의 침수분율 기하를 재사용해 붙일 수 있다.

## 6. 공탄성 / 훨플러터

| 문헌 | 연도 | URL |
|---|---|---|
| Exploration of Rotor Blade Twist Effects on Whirl-Flutter Stability Boundaries | 2023 | https://arc.aiaa.org/doi/abs/10.2514/1.C037479 |
| Aeroelastic Optimization of High-Speed Tiltrotor Wings with Extensions and Winglets | 2018 | https://arc.aiaa.org/doi/10.2514/1.C034195 |
| Multi-Fidelity Aerodynamic Optimization of the Wing Extension of a Tiltrotor (**오픈**) | 2025 | https://www.mdpi.com/2076-3417/15/17/9491 |
| Design optimization framework for tiltrotor composite wings considering whirl flutter | 2010 | https://www.sciencedirect.com/science/article/abs/pii/S1359836810000405 |
| Structural design optimization of tiltrotor composite wing to enhance whirl flutter | 2013 | https://www.sciencedirect.com/science/article/abs/pii/S0263822312003856 |
| Comparison of Whirl Flutter Analyses with Gimballed and Hingeless Hub Models (**한국 IJASS**) | 2024 | https://link.springer.com/article/10.1007/s42405-024-00728-2 |
| Unified Modeling of the TiltRotor Aeroelastic Stability Testbed (TRAST) for Whirl Flutter | 2022 | https://arc.aiaa.org/doi/10.2514/1.C036950 |
| Numerical Whirl-Flutter analysis of a tiltrotor semi-span wind tunnel model (ATTILA/CleanSky2) | 2022 | https://link.springer.com/article/10.1007/s13272-022-00605-2 |
| Kolmogorov-Arnold Networks for ROM in Unsteady Aerodynamics and Aeroelasticity (**오픈**) | 2025 | https://doi.org/10.3390/app15115820 |
| Nonlinear Aeroelastic ROM with Optimized Sparse Multi-Input Volterra Kernels | 2025 | https://arc.aiaa.org/doi/10.2514/1.J064780 |

**독립 검증** `[검색확인]`: 굽힘-비틀림 커플링으로 **훨플러터 속도 최대 +21%, 소요동력 페널티 없음**.
우리 `aeroelastic_tailoring.py` 측정치 **+17%**와 같은 대역 → 모듈이 물리적으로 맞다는 외부 확인.
**δ3(피치-플랩 커플링) 증가 시 안정성 감소**, 파일런 강성·감쇠 감소 시 감소 — Gaffey 1969와 정합.
메릴랜드 MTR가 δ3 0~−30° 구간을 실측(2022) → `whirl_delta3.py` 검증 후보.

## 7. 로터 유입류 · BEMT · 블레이드 설계

| 문헌 | 연도 | URL |
|---|---|---|
| State-space dynamic inflow for hovering rotors in fixed/moving ground effect | 2023 | https://www.sciencedirect.com/science/article/pii/S1270963823003115 |
| Space-time accurate finite-state dynamic inflow modeling | 2019 | https://www.sciencedirect.com/science/article/abs/pii/S1270963819308363 |
| Identification of rotor wake inflow finite-state models from mid-fidelity free-wake | 2016 | https://link.springer.com/article/10.1007/s13272-016-0235-y |
| Aerodynamic shape optimisation of a proprotor validated by CFD and experiments (**PDF**) | — | https://www.aerosociety.com/media/3553/4339.pdf |
| Tiltrotor CFD Part II — aerodynamic optimisation of tiltrotor blades | 2017 | https://www.cambridge.org/core/journals/aeronautical-journal/article/abs/tiltrotor-cfd-part-ii-aerodynamic-optimisation-of-tiltrotor-blades/5AD57AFE44A13E8F9887395443D5A8A5 |
| Blade Element Momentum Modeling of Low-Reynolds Electric Propulsion Systems | — | https://arc.aiaa.org/doi/abs/10.2514/1.C033622 |
| Accurate Predictions of Rotor Hover Performance (Glasgow, **PDF**) | — | http://eprints.gla.ac.uk/133234/13/133234.pdf |
| Hover Performance and Uncertainty Quantification of a Light-Twin Helicopter Rotor (**오픈**) | 2025 | https://doi.org/10.3390/eng7070335 |
| Design Optimization of eVTOL Propellers using a Viscous-Extension Discrete Vortex Method (**arXiv**) | 2026 | https://arxiv.org/pdf/2604.16501 |

**설계 규칙** `[검색확인]`: 큰 테이퍼비+낮은 비틀림 = 호버 유리 / 타원 평면형+높은 비틀림 = 순항 유리 /
**팁 아니헤드럴이 종합 성능 향상** / **전환을 고려해 설계한 프롭로터는 코드 분포가 더 작다**
(→ 전환을 안 본 우리 블레이드가 과대일 가능성).

## 8. 로터-로터 간섭 (쿼드 구성 직결)

| 문헌 | 연도 | URL |
|---|---|---|
| Performance Analysis and Flow Mechanism of Close-Range Overlapping Rotor in Hover (**오픈**) | 2025 | https://doi.org/10.3390/drones9040269 |
| Investigation of a Vertically Offset Rear-Rotor Quadrotor Configuration (**오픈**) | 2026 | https://www.mdpi.com/2504-446X/10/2/92 |
| Aerodynamic analysis of rotor-to-rotor interactions in different octocopter configurations | 2024 | https://www.sciencedirect.com/science/article/pii/S1000936124004096 |
| Aerodynamic effects of rotor-rotor interaction on a twin-rotor system in ground effect (JFM) | — | https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/aerodynamic-effects-of-rotorrotor-interaction-on-a-twinrotor-system-in-ground-effect/B57E828030CE5C29E4315DF0F05D96D8 |

`[검색확인]`: **일렬 배치에서 횡간격 ≥ 프로펠러 지름이면 후방 로터 추력손실 4% 이하.**
동축 옥토콥터는 통상 대비 **추력 11.89~14.22% 손실.** 수직 오프셋비 1에서 동력하중 최대.

## 9. 강하 · VRS

| Flow field analysis of VRS through descent experiments with quadcopter (**오픈**) | 2025 | https://www.sciencedirect.com/science/article/pii/S1877750325000055 |
| Characterizing VRS During UAV Landing on a Ground Vehicle Using CFD | 2025 | https://arc.aiaa.org/doi/10.2514/6.2025-1686 |

`[검색확인]`: VRS 성능저하가 **일정한 강하비**에서 회전수와 무관하게 발생.
우리 `flight_envelope.py`에 강하 한계가 없다 — 추가 후보.

## 10. 사이징 · 미션 · 에너지 · 배터리

| 문헌 | 연도 | URL |
|---|---|---|
| A novel sizing methodology for fixed-wing VTOL UAVs considering minimum transition time | 2024 | https://www.sciencedirect.com/science/article/abs/pii/S1270963824009672 |
| An Efficient and Robust Sizing Method for eVTOL Aircraft Configurations (**오픈**) | 2023 | https://www.mdpi.com/2226-4310/10/3/311 |
| Sensitivity Analysis for Design Parameters of Electric Tilt-Rotor Aircraft (**오픈**) | 2024 | https://www.mdpi.com/2226-4310/11/4/322 |
| Simultaneous optimization of design and takeoff trajectory for an eVTOL aircraft | 2024 | https://www.sciencedirect.com/science/article/abs/pii/S1270963824007466 |
| Energy consumption modeling and optimization of an eVTOL: weight, motor, battery dynamics | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S0360544225018717 |
| EA-TD3: Energy-Aware Autonomous Trajectory Planning for eVTOL (**오픈**) | 2026 | https://doi.org/10.3390/drones10050325 |
| Future pathways for eVTOLs: A design optimization perspective (**arXiv**) | 2024 | https://arxiv.org/pdf/2412.18078 |
| Predicting battery degradation for eVTOL: comprehensive review | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S2590116825000840 |
| Review of Hybrid-Electric Propulsion in Aviation (**오픈**) | 2025 | https://www.mdpi.com/2226-4310/12/10/895 |
| Overview of Electric Propulsion Motor Research for eVTOL (**오픈**) | 2025 | https://www.mdpi.com/2673-4591/80/1/46 |

`[검색확인]`: 2024~2026 성숙 팩 **180~250 Wh/kg** (우리 `BATTERY_DENSITY` 주석 180과 정합).
**이륙 전환·상승 구간이 모터·배터리 사이징을 지배.** 설계-궤적 동시 최적화로 총에너지 **−11.44%**.

## 11. 전기 구동계 실측

| Comprehensive material and performance evaluation of small BLDC motors for UAV | 2025 | https://www.sciencedirect.com/science/article/pii/S2772683525000093 |
| Experimental Evaluation of Electric Powertrain System for UAVs | 2026 | https://onlinelibrary.wiley.com/doi/10.1002/eng2.70565 |
| Development of an experimental setup for propeller performance measurements (**PDF**) | 2025 | https://www.e3s-conferences.org/articles/e3sconf/pdf/2025/08/e3sconf_eenviro2024_02013.pdf |

`[검색확인]`: **ESC 최고효율 73.3% @10,000rpm**(양끝에서 저하). 풀스로틀 모터 0.81 / ESC 0.84.
우리 추진 효율 가정을 실측으로 교정할 앵커.

## 12. 구조 · 적층제조 · 피로

| 문헌 | 연도 | URL |
|---|---|---|
| Fatigue Life Assessment of Notched PLA Manufactured Using FDM (**오픈**) | 2026 | https://www.mdpi.com/2073-4360/18/1/1 |
| High-cycle fatigue of PLA-wood FDM parts under bending (**PMC**) | 2024 | https://pmc.ncbi.nlm.nih.gov/articles/PMC11025761/ |
| An Investigation of Tensile, Fatigue, and Fracture Behavior of 3D-Printed Polymers (ASME) | 2025 | https://asmedigitalcollection.asme.org/materialstechnology/article/147/1/011001/1201514/ |
| Lattice infill strategies for topology optimisation for AM | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S1526612525000611 |
| Two-Stage Hybrid Optimization of Topology and Infill Density in Polymer Extrusion AM (**PDF**) | 2025 | https://strathprints.strath.ac.uk/94759/1/Rane-etal-AS-2025-Two-stage-hybrid-optimization-of-topology-and-infill-density-in-polymer-extrusion-additive-manufacturing.pdf |
| GNN-Based Topology Optimization for Self-Supporting Structures in AM (**arXiv**) | 2025 | https://arxiv.org/pdf/2508.19169 |
| Composite Filament Materials for 3D-Printed Drone Parts (**PMC**) | 2025 | https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12155913/ |
| Investigating AM Possibilities for a UAV with Polymeric Materials (**PMC**) | 2024 | https://pmc.ncbi.nlm.nih.gov/articles/PMC11435237/ |
| FEA and experimental whiffletree testing of a small UAV composite wing | 2025 | https://www.sciencedirect.com/science/article/pii/S2588840425000277 |

우리 S-N은 **Ezeh & Susmel 2018** 단독 — 위 2024~2026 노치·빌드방향 연구로 보강 가능.
`[검색확인]`: 층간 결합품질·인필 배향·열노출이 강성·파괴저항·피로수명을 지배.
휘플트리 시험 vs FE 처짐 **122 vs 120mm(오차 1.67%)** — 우리 FEM 검증 목표 참고치.

## 13. 다중충실도 · ML · 시스템식별

| 문헌 | 연도 | URL |
|---|---|---|
| Multi-fidelity Bayesian neural networks for aerodynamic data fusion (CMAME) | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S0045782524009204 |
| Multi-fidelity aerodynamic data fusion by autoencoder transfer learning (**arXiv**) | 2026 | https://arxiv.org/html/2512.13069v2 |
| MAST: Multi-fidelity Augmented Surrogate via Spatial Trust-weighting (**arXiv**) | 2026 | https://arxiv.org/pdf/2602.20974 |
| LGFNet: Local-Global Fusion with Fidelity Gap Delta Learning (**arXiv**) | 2026 | https://arxiv.org/pdf/2603.29303 |
| Deep learning multi-fidelity surrogate for coaxial rotor optimization (**오픈**) | 2025 | https://www.tandfonline.com/doi/full/10.1080/19942060.2025.2528120 |
| CNN-LSTM Multi-Objective Optimization for Low-Re Micro-UAV Airfoils (**오픈**) | 2026 | https://www.mdpi.com/2226-4310/13/1/78 |
| Low-Re airfoil design using deep-learning-based tailored airfoil modes | 2021 | https://www.sciencedirect.com/science/article/abs/pii/S1270963821008191 |
| Aerodynamic performance prediction of 3D aircraft based on point cloud deep learning | 2025 | https://academic.oup.com/jcde/article/12/5/175/8137883 |
| Nonlinear Aero-Propulsive Modeling for Fixed-Wing eVTOL UAV from Flight Test Data | — | https://arc.aiaa.org/doi/10.2514/1.C037964 |
| Nonlinear Model Identification Methodology for Small Fixed-Wing UAV | — | https://arc.aiaa.org/doi/10.2514/1.C035160 |

우리 MFMC는 **Peherstorfer et al. 2016** 기준 — 위 2025~2026 융합기법이 후속 세대다.
`[검색확인]`: 저레이놀즈 익형은 **천이 위치 급변으로 공력계수가 불연속** — 우리가 겪은 전이 벽과 같은 병리.

## 14. 인증 · 핸들링 · 규제

| EASA SC-VTOL + MOC 전집 (MOC-5 2025.7.18 / MOC-4 Iss2 2025.7.11) | 2025 | https://www.easa.europa.eu/en/certification-specifications/vtol-aircraft-2-liftthrust-units |
| UK CAA SC.VTOL Issue 2 협의문 (**PDF**) | 2025 | https://consultations.caa.co.uk/airworthiness-policy-team/consultation-for-special-condition-uk-sc-vtol-issu/supporting_documents/Consultation%20Paper%20UK.SC.VTOL%20Iss%202.pdf |
| Handling Qualities Test Guide for Powered Lift VTOL (DOT, **PDF**) | — | https://rosap.ntl.bts.gov/view/dot/74025/dot_74025_DS1.pdf |
| Toward a UAS Handling Qualities Specification (Ivler, VFS 2022) 원문 (**PDF**) | 2022 | https://www.sjsu.edu/researchfoundation/docs/VFS_2022_Ivler.PDF |
| NASA eVTOL HQ | 2024 | https://ntrs.nasa.gov/citations/20240002362 · https://ntrs.nasa.gov/citations/20240003748 |

`[검색확인]`: Group 4·5 UAS는 ADS-33E 예측기준 직접 적용, **소형 UAS는 Froude 스케일링**.
우리 `handling_qualities.py`가 이미 Ivler 2022를 인용 중 — 원문 PDF가 무료다.

## 15. 즉시 적용 후보 (우선순위)

1. **NASA TTR 데이터 카탈로그(2024)** → `validation/` 갱신. 나셀각 30~100° 전환 실측이 최대 공백 직격. 무료.
2. **Aerospace 2025 소음 충실도 비교** → `acoustics.py`를 Gutin에서 **Hanson**으로 한 칸. 오픈액세스, 사다리를 그려줌.
3. **프롭-날개 슬립스트림(Jameson)** → `download_model.py` 침수분율 기하 재사용해 **양력 증가**까지 계산.
4. **CJA 2026 리뷰 + Sci Rep 2024 쿼드 전환** → 전환 코리도 모듈 신설의 지도.
5. **중충실도해 → 저차모델 동정(2016)** → DUST로 VLM/BEMT 보정. "빠른 개념설계" 전제를 깨지 않는 유일한 정확도 향상 경로.

## 16. 아직 안 판 영역 (정직)

착빙, 착륙장치, 스와시플레이트·조종기구 상세, 구조건전성 모니터링(SHM), 수소·하이브리드 상세,
군집·교통관리(UTM), 풍동 벽간섭 보정 상세, 복합재 제조공정, 재료 데이터베이스,
지상공진 최신(2025 inerter 기반 흡진기 1건만 확인).

---
# 2차 수집 (2026-08-07 후반, 검색 24회 추가 — 누적 48회)

§16 "안 판 영역"을 소진하는 방향으로 24회 더 돌렸다. 아래는 **1차에 없던 것만**.

## 17. 전환 트림 — 1차보다 더 직접적인 것들

| 문헌 | 연도 | URL |
|---|---|---|
| **Minimum-Power Trim of Overactuated Multi-Tiltrotor Aircraft in Transition** (J. Aircraft) | 2024 | https://arc.aiaa.org/doi/10.2514/1.C038007 |
| Optimal Performance Trim Procedure for Multirotor VTOL Vehicles (J. Aircraft) | 2023 | https://arc.aiaa.org/doi/10.2514/1.C037486 |
| Experimental Dynamic Characterization of a Standalone Tilt-Rotor for VTOL UAV Transition Flight | 2025 | https://www.researchgate.net/publication/401496050 |
| Effect of Dynamic Tilting Speed on Flow Field of Distributed Multi-Propeller Tilt-Wing in Transition | 2025 | https://doi.org/10.3390/machines13121130 |
| Subscale Tiltrotor eVTOL Aircraft Dynamic Modeling and Flight Control (**NTRS PDF**) | 2025 | https://ntrs.nasa.gov/api/citations/20250003662/downloads/SimmonsEtAl_RS_FDC_Software_VFS81_v04282025.pdf |
| A Learning-based Control Methodology for Transitioning VTOL UAVs (**arXiv**) | 2025 | https://arxiv.org/pdf/2512.03548 |
| Trim and stability analysis of tiltrotor based on numerical continuation method | 2018 | http://www.jasp.com.cn/hkdlxb/en/article/doi/10.13224/j.cnki.jasp.2018.01.029 |

**최우선 후보**: 최소동력 트림 논문은 **3자유도 종방향 모델 + 경사도 기반 최적화로 전환 코리도 내
등속·상승률별 동력최적 트림점**을 푼다. 우리 `conversion_corridor.py`가 필요로 하는 바로 그 정식이다.

## 18. NASA 참조기체 · 사이징 코드 (전부 무료 — 무게모델 캘리브레이션 직결)

| 문헌 | 연도 | URL |
|---|---|---|
| **NDARC Theory Vol 1** (NASA/TP-20220000355) | 2022 | https://rotorcraft.arc.nasa.gov/Publications/files/Johnson%20TP-20220000355_v1.pdf |
| **NDARC Theory Vol 2** | 2022 | https://rotorcraft.arc.nasa.gov/Publications/files/Johnson%20TP-20220000355_v2.pdf |
| Design of a Multi-Tiltrotor Concept Vehicle for UAM (**NTRS PDF**) | 2023 | https://ntrs.nasa.gov/api/citations/20230007698/downloads/202305-Multi-Tiltrotor-Publication.pdf |
| Design of a **Six**-Tiltrotor Concept Vehicle for UAM (**NTRS PDF**) | 2024 | https://ntrs.nasa.gov/api/citations/20240008060/downloads/1724_Jeong_Final_062524.pdf |
| Design of a Tiltwing Concept Vehicle for UAM (NASA/TM-20210017971, **PDF**) | 2021 | https://ntrs.nasa.gov/api/citations/20210017971/downloads/NASA-TM-20210017971.pdf |
| NASA concept vehicles and engineering of advanced air mobility (**PDF**) | 2021 | https://ntrs.nasa.gov/api/citations/20210026170/downloads/1521_Johnson%20&%20Silva_122721%20.pdf |
| Aerodynamic Limits on Large Civil Tiltrotor Sizing and Efficiency (**PDF**) | — | https://rotorcraft.arc.nasa.gov/Publications/files/AHSAcreeFinal_Tiltrotor_1039_12696.pdf |
| Configuration-Based Airframe Weight Estimation of Lift+Cruise UAV (**한국 IJASS**) | 2025 | https://link.springer.com/article/10.1007/s42405-025-00951-5 |
| Low Fidelity VTOL UAV Design Optimization Using an Open Source Framework (**arXiv**) | 2021 | https://arxiv.org/pdf/2101.05672 |

**NDARC 검증 대상 기체에 XV-15가 포함**돼 있다 `[검색확인]`. 우리 `weights.py`가 "실측 캘리브레이션 미완"으로
남긴 항목을 NDARC 무게모델·RVLT 참조기체와 대조하면 정량 근거가 생긴다. 전부 무료.

## 19. 오픈소스 설계 프레임워크 (우리 도구의 이웃)

| 도구 | 성격 | URL |
|---|---|---|
| **Aviary** (NASA, OpenMDAO 기반, 해석적 gradient) | 항공기 MDO | https://github.com/OpenMDAO/Aviary · https://arc.aiaa.org/doi/10.2514/6.2024-4219 |
| OpenMDAO | MDO 프레임워크 | https://openmdao.org/ |
| SUAVE (Stanford) | 개념설계 | https://suave.stanford.edu |
| OpenConcept | 전기추진 저비용 최적화 | https://pypi.org/project/openconcept/ |
| **DUST + MBDyn (preCICE 결합)** — Politecnico di Milano | 중충실도 공탄성 | https://www.dust.polimi.it/applications/ |

`[검색확인]`: **DUST-MBDyn Campbell 선도가 CAMRAD II·RCAS와 대조 검증됨** — 우리가 이미 DUST를
도입해둔 것이 정당화된다. Aviary는 GASP·FLOPS 사이징식을 계승.

## 20. 소음 — 실측 앵커와 신형 블레이드

| 문헌/자료 | 연도 | URL |
|---|---|---|
| **NASA–Joby 실기 음향 비행시험** (45.2 dBA @ 1640ft, 100kt) | 2021~ | https://verticalmag.com/features/nasa-first-published-evtol-acoustic-test-data-set-stage-future/ |
| **NASA–Pivotal BlackFly 24마이크 어레이 공개 데이터셋** | 2026 | https://www.electricairmobility.news/2026/03/10/nasa-pivotal-acoustic-study-evtol-noise/ |
| Individual Propeller Source Noise from Full-Scale eVTOL Flight Test (J. Aircraft) | — | https://doi.org/10.2514/1.C038487 |
| Multi-fidelity assessment of eVTOL propeller noise in ground-effect | 2026 | https://journals.sagepub.com/doi/10.1177/1475472X261419107 |
| **Acoustic Analysis of Uneven Blade Spacing and Toroidal Geometry** (**arXiv 무료**) | 2025 | https://arxiv.org/pdf/2504.12554 |
| Aeroacoustic response of propellers with unequal blade spacing | 2025 | https://www.sciencedirect.com/science/article/pii/S1270963825008971 |
| Low-Noise Propeller Optimization Via Blade Sweep (**PDF**) | 2025 | https://dael.euracoustics.org/confs/fa2025/data/articles/000537.pdf |
| A new blade tip geometry to improve aerodynamics and acoustics in hover | 2023 | https://www.sciencedirect.com/science/article/abs/pii/S1270963823000949 |
| Experimental investigation of tip anhedral effects on model rotor in hover | 2021 | https://www.sciencedirect.com/science/article/abs/pii/S1270963821001814 |

`[검색확인]`: **부등 블레이드 간격**은 톤을 광대역으로 분산 → **A가중 최대 −2 dBA**.
**팁 아니헤드럴**은 팁와류 강도↓ → SPL 소폭↓ + FoM↑. 최적화된 팁으로 **BVI 소음 −7%, 성능 +7%**.
**지면효과에서 로터 아래 SPL 약 +5 dB.**

## 21. 다운로드 — 우리 모델의 외부 검증

| The XV-15 Tiltrotor Download Reduction (NATO STO, **PDF**) | — | https://publications.sto.nato.int/publications/STO%20Meeting%20Proceedings/RTO-MP-AVT-111/MP-AVT-111-29.pdf |
| Proprotor–wing interaction in the first stages of conversion | 2016 | https://www.sciencedirect.com/science/article/abs/pii/S127096381630462X |
| Analysis of aerodynamic interaction of tilting wing aircraft in helicopter mode | 2024 | http://www.jasp.com.cn/hkdlxb/en/article/doi/10.13224/j.cnki.jasp.20240473 |

`[검색확인]`: **현행 틸트로터 다운로드는 총추력의 약 10%** — 우리 `download_model.py`의 XV-15 앵커
**11.4%**와 정합. 플랩 편향 **75~80°에서 다운로드 최소**(up-inboard 회전), 다만 항력 페널티 동반.
플랩 40% 시위로 **11% → 4.7%**, 소요동력 **−8%**. 우리 clean 0.65 / flap 0.50 CD 가정의 상한 근거.

## 22. 로터 rpm — 미모델 영역

`[검색확인]`: 프롭로터 효율 **0.6079 @3200rpm → 0.7733 @2000rpm = +27%**.
현대 시스템은 순항에서 **호버 최대 rpm의 40~70%**로 운전(구형은 83~100%).
우리 도구는 rpm 고정 — **전환·순항 rpm 스케줄이 통째로 빠져 있다.** 사이징에 직접 영향.

`[적용 2026-08-28]` `prop_forward.py`로 **순항 부분 해소**. 다만 적용해 보니 이 기체의 병목은
문헌이 말한 rpm이 아니라 **순항 원판하중**이었다: 로터가 호버로 사이징돼 순항엔 호버추력의 6.8%만
쓰므로 CT가 정상 프롭의 1/5이고, 전진비를 맞춰도 프로파일 항력이 지배한다. 문헌의 +27%(3200→2000rpm)는
**가변피치**를 전제하며, 고정피치에서는 피치 수준이 호버로 묶여 순항 rpm이 ~88%로 고정된다.
실제로 이 기체에서 효과가 큰 것은 rpm이 아니라 **순항에 몇 개를 돌리느냐**(FRONT2: η 0.494→0.630).

같은 작업에서 **호버 쪽 더 큰 결함**이 드러났다: `bemt.bemt_hover`가 실속 없는 선형 양력곡선이라
UIUC 정지추력 실측 대비 FM을 **평균 +73% 과대평가**하고 있었다(실속 포함 모델로 +6.9%). 문헌이
말하는 "블레이드 설계 규칙"(호버는 저비틀림, 순항은 고비틀림)을 검사하려면 양쪽 모델이 다 맞아야
하는데, 고치기 전에는 모델이 **비틀림을 올리면 호버까지 좋아진다**는 잘못된 답을 냈다.
부수 성과로 기본 블레이드 비틀림이 **어떤 실측 프롭보다도 작았다**는 것(0.3R→팁 10.3° vs 실측
21.1~32.8°)도 드러나 `blade_washout_deg` 25→65로 교정.

**미해소**: 모터/ESC 효율 vs rpm(위 194행 데이터), 전환 구간 rpm 스케줄, 콜렉티브 기구 질량,
로터군 질량의 전력 스케일링(현재 반경만의 함수 — 로터당 피크 800W 요구에 대해 약 2배 가벼움).

## 23. 후실속 익형 모델 · 자유후류

| 문헌 | 연도 | URL |
|---|---|---|
| An analytical model for airfoil characteristics over the entire 360 deg AoA | 2020 | https://pubs.aip.org/aip/jrse/article/12/3/033303/284568/ |
| Wind Turbine Post-Stall Airfoil Performance Characteristics (NREL, PDF) | 2005 | https://docs.nrel.gov/docs/fy05osti/36900.pdf |
| An open database of high-fidelity, multi-Reynolds airfoil polars (WES, 오픈) | 2026 | https://wes.copernicus.org/articles/11/1123/2026/ |
| A deep neural network physics-based ROM for dynamic stall (arXiv) | 2024 | https://arxiv.org/pdf/2401.14728 |
| Higher-Order Free-Wake Method for Propeller-Wing Systems (J. Aircraft) | - | https://arc.aiaa.org/doi/10.2514/1.C034720 |
| Rotor Wake Modelling Using the Vortex-Lattice Method (PDF) | - | https://publications.polymtl.ca/3059/1/208_CarloFerlisi.pdf |

Truong 2-D 동적실속(Hopf 분기) 19th ERF 1993 / 3-D 비정상 22nd ERF 1996 = 2026 rVPM 하이브리드가 인용하는 딥스톨 정식.

`[검색확인]`: 후실속 외삽은 **Viterna-Corrigan / Spera / Montgomerie / Lindenburg / Battisti(2020)**가 경쟁하며
**최선의 단일 방법은 없다**. 최근 시험은 양력=Montgomerie, 항력=Battisti 조합으로 수렴.
딥스톨에서 익형은 **평판처럼 거동**. 우리 NeuralFoil은 실속 근처가 한계 - 전환 큰 받음각엔 외삽 필수.

## 24. 지면효과 (IGE)

| 문헌 | 연도 | URL |
|---|---|---|
| Impact of surface roughness on quasi-steady in-ground effect | 2025 | https://doi.org/10.1177/17568293251350056 |
| Ground Effect on the Thrust Performance of Staggered Rotor System (오픈) | 2024 | https://doi.org/10.3390/drones8040118 |
| An Experimental Investigation of Ground Effect on a **Quad Tilt Rotor** in Hover | - | https://www.researchgate.net/publication/313559088 |
| Experimental Investigation of Rotorcraft Outwash in Ground Effect (NTRS PDF) | 2016 | https://ntrs.nasa.gov/api/citations/20160006428/downloads/20160006428.pdf?attachment=true |

`[검색확인]`: **고전 헬리콥터 IGE 모델은 멀티로터에서 과소평가** - 실측상 추력 증대가 **로터반경 5배 높이까지** 지속
(단일로터 예측은 1~2배). 거친 노면일수록 IGE 추력 증가. 모델 RMSE 0.90%.

## 25. 착빙 (우리 도구 미모델 - 운용 리스크)

| 문헌 | 연도 | URL |
|---|---|---|
| UAV Icing: Performance Impact of Ice Accretion on a Propeller (오픈) | 2025 | https://www.mdpi.com/2504-446X/10/3/166 |
| In-cloud ice accretion and performance degradation in forward flight | 2025 | https://www.sciencedirect.com/science/article/pii/S0165232X2500182X |
| Influence of Atmospheric Ice Accretion on UAV Propellers (AIAA J) | 2025 | https://arc.aiaa.org/doi/10.2514/1.J065708 |
| Ice Accretion on Rotary-Wing UAVs - A Review (오픈) | 2023 | https://www.mdpi.com/2226-4310/10/3/261 |

`[검색확인]`: 착빙 1분 후 추력 **20um에서 -25% / 40um에서 -100% / 60um에서 -120%(항력 발생)**.
**첫 50초가 가장 심각**. UAV는 유인기보다 착빙에 훨씬 취약.

## 26. 프로펠러 유발 진동 · 피로

| 문헌 | 연도 | URL |
|---|---|---|
| Unsteady Propeller Wake Interference on Wing in Tractor Config at Low Re (J. Aircraft) | - | https://arc.aiaa.org/doi/10.2514/1.C037736 |
| Structural Vibration Analysis of UAVs Under Ground Engine Test (PMC) | 2026 | https://pmc.ncbi.nlm.nih.gov/articles/PMC12845824/ |
| Mechanical structure design of UAV propeller blades with aero+structural optimization | 2025 | https://www.researchgate.net/publication/403769248 |
| FAA AC 20-66 Propeller Vibration and Fatigue (PDF) | 2011 | https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC%2020-66.pdf |

`[검색확인]`: **1xP 하중**(경사유입에 의한 회전주파수 조화가진)이 피로를 지배.
날개 1/2차 굽힘 12.3 / 17.5 Hz, 추진계 가진 45 Hz의 부조화 23 Hz 성분 관측 - **공진 회피 확인이 설계 항목**.

## 27. 구성 비교 (틸트로터 vs 리프트+크루즈 vs 틸트윙)

| 문헌 | 연도 | URL |
|---|---|---|
| Electric VTOL design exploration and configurations comparison for UAM (오픈) | 2026 | https://www.frontierspartnerships.org/journals/aerospace-research-communications/articles/10.3389/arc.2026.16513/full |
| Effects of propulsion type on cruise aerodynamics and stability of eVTOL | 2025 | https://link.springer.com/article/10.1007/s42401-025-00421-6 |
| Mission-Focused MDO of Tilt-Rotor eVTOL Propulsion System (J. Aircraft) | 2026 | https://arc.aiaa.org/doi/10.2514/1.C038445 |
| Tilt-Wing eVTOL Takeoff Trajectory Optimization (J. Aircraft) | - | https://arc.aiaa.org/doi/10.2514/1.C035476 |

`[검색확인]`: **틸트로터가 리프트+크루즈보다 MTOW/순항 L-D/미션 에너지 전부 우세**
(순항 중 비작동 리프트계가 없어서). 대가는 **추진계 복잡도와 전환 난이도**.
개방로터는 순항 L/D 유리, 덕트팬은 측풍 안정성 유리.

## 28. AI/ML 인증 · 대리모델 신뢰성

| 문헌 | 연도 | URL |
|---|---|---|
| ML meets aerospace: challenges of certifying airborne AI (Frontiers 오픈) | 2024 | https://www.frontiersin.org/journals/aerospace-engineering/articles/10.3389/fpace.2024.1475139/full |
| MODEL-SI: Multi-fidelity surrogate model of an eVTOL for certification (EASA/Horizon) | 2024 | https://arc.aiaa.org/doi/abs/10.2514/6.2024-1624 |
| Towards Deep Learning Certification in Safety-Critical Applications (arXiv) | 2024 | https://arxiv.org/pdf/2403.14678 |

우리는 **NeuralFoil**(학습 대리모델)을 공력 핵심에 쓴다 - 위 문헌이 그 신뢰성 논증 틀을 제공한다.
`[검색확인]`: EASA는 신경망 설계보증 개념과 Level 1 ML 지침을 발간, MODEL-SI는 **디지털트윈으로
비행시험 비용 절감 가능성**을 평가 중.

## 29. 구조건전성 모니터링

| 문헌 | 연도 | URL |
|---|---|---|
| Real-Time Damage Detection in an Airplane Wing During WT Testing (오픈) | 2025 | https://doi.org/10.3390/s25144423 |
| Advanced Sensors for SHM in Aerospace Composites (Wiley) | 2024 | https://advanced.onlinelibrary.wiley.com/doi/10.1002/adem.202401745 |
| In-flight wireless damage detection in a UAV composite wing (FBG + strain pattern) | - | https://www.sciencedirect.com/science/article/abs/pii/S0888327019307472 |

## 30. 기구 · 단면해석 · 스케일링 · UQ · 한국

| 문헌 | 연도 | URL |
|---|---|---|
| Design Investigation of an Engine-Nacelle Tilting Mechanism on Tiltrotor Aeromechanics | 2024 | https://www.researchgate.net/publication/377793541 |
| Design, Analysis, Testing of a Hybrid VTOL Tilt-Rotor UAV for Increased Endurance (PMC) | 2021 | https://pmc.ncbi.nlm.nih.gov/articles/PMC8468980/ |
| VABS 단면해석(변분점근법) - 로터 블레이드 빔 물성 표준도구 | - | https://analyswift.com/vabs-cross-sectional-analysis-tool-for-composite-beams/ |
| **Whirl flutter in a tiltrotor WT model: mid-fidelity + mechanical friction** (무료 미러) | 2026 | https://re.public.polimi.it/retrieve/cd59d5f3-e132-42e8-95b0-0bfbc9b736c3/DEVIP01-26.pdf |
| 같은 논문 NLR 미러 | 2026 | https://reports.nlr.nl/server/api/core/bitstreams/6b95f260-0b7c-48ff-bab3-d89bc940572f/content |
| Correlation of High-Speed Tiltrotor Stability Predictions with Test Data (J. Aircraft) | 2024 | https://arc.aiaa.org/doi/10.2514/1.C037807 |
| Interval UQ and design optimization of rotor system (Legendre PCE-Kriging) | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S0307904X25007504 |
| UQ of Unsteady Loading Noise of a Hovering Rotor Using PCE | 2025 | https://www.researchgate.net/publication/392268226 |
| Envelop expansion flight test of FCS for **TR-60** tilt-rotor UAV (KARI) | - | https://www.researchgate.net/publication/261340348 |
| Flight test of flying qualities for helicopter mode of **Smart UAV** (KARI) | - | https://www.researchgate.net/publication/254012835 |
| Fatigue Assessment of Electro-mechanical Actuator for IBC (한국 IJASS) | 2025 | https://link.springer.com/article/10.1007/s42405-025-00999-3 |
| 3D printed UAV propellers: performance and sound footprint (TPU/PETG/resin, PMC) | 2025 | https://pmc.ncbi.nlm.nih.gov/articles/PMC12158054/ |
| Effect of popular AM technologies on propeller performance (ICAS 2024, PDF) | 2024 | https://www.icas.org/icas_archive/icas2024/data/papers/icas2024_0896_paper.pdf |
| Design of a Real-Time Test Bench for UAV Servo Actuators | - | https://www.researchgate.net/publication/325962522 |

`[검색확인]`: **KARI가 TR-100(2002~)과 TR-60(200kg, 5시간, 250km/h)을 실제로 비행시험**했고
헬기/전환/항공기 모드 제어성능 시험을 완료했다 - **국내 선례이자 한국어 자료 접근 가능**.
CEAS 2026 훨플러터 논문은 **ATTILA 실험에서 설명되지 않던 감쇠 거동을 중충실도 공력 + 관절 마찰로 재현** -
우리 훨플러터 모듈의 다음 단계 지도. 무료 미러 2곳 확보.
3D 프린트 프로펠러는 상용품과 **공력/음향 성능이 대등**하나 **표면조도가 추력과 소음을 크게 좌우**.

## 31. 2차 수집 후 남은 미탐색 영역

착륙장치 설계, 조류충돌, UTM/교통관리, 복합재 제조공정 상세, 재료 데이터베이스,
풍동 벽간섭 보정 상세(Glauert 보정 언급만 확보), 스와시플레이트 기구 상세.

---
# 3차 수집 (검색 20회 추가 — 누적 68회)

## 32. VLM 자체의 개선 (우리 공력 엔진 직결)

| 문헌 | 연도 | URL |
|---|---|---|
| Improvements in vortex lattice method for supersonic wings: V&V (CEAS) | 2026 | https://link.springer.com/article/10.1007/s13272-026-00982-y |
| Improved VLM for drag prediction using shock cone modelling | 2025 | https://link.springer.com/article/10.1007/s00366-025-02192-2 |
| **Appropriate Lift Slope Model for Nonlinear Vortex Lattice Method** (J. Aircraft) | 2025 | https://doi.org/10.2514/1.C038299 |
| Advancements in VLM for Improved Low-order Supersonic (박사논문 PDF) | 2025 | https://uhra.herts.ac.uk/id/eprint/26212/1/17031189%20JOSHI%20Hemant%20Final%20submission%20October%202025.pdf |
| A non-linear unsteady VLM for aeroelastic analysis (ERF PDF) | - | https://dspace-erf.nlr.nl/server/api/core/bitstreams/75cf2c4b-c26d-483c-ab58-bb9cc49db303/content |
| Viscous extension of the Unsteady Vortex Lattice Method | - | https://www.researchgate.net/publication/338879914 |

`[검색확인]`: **비선형 VLM(양력기울기 모델)·점성확장 UVLM**이 실속 근처 정확도를 올린다.
우리는 AeroSandbox VLM + NeuralFoil 극선 결합 — 같은 계열의 개선이 문헌에 정리돼 있다.

## 33. 코액시얼/반전 로터 BEMT

| Iterative BEMT extended to model coaxial rotor performance in hover | 2025 | https://www.sciencedirect.com/science/article/pii/S1270963825001932 |
| Rotor Performance Predictions for UAM: Single vs. Coaxial Rigid Rotors (오픈) | 2024 | https://doi.org/10.3390/aerospace11030244 |
| A Reformulated-VPM-Based Multi-Objective Design Optimization for Proprotor in Hover and High-Altitude Cruise (오픈) | 2024 | https://doi.org/10.3390/aerospace11110906 |

`[검색확인]`: 하이브리드 BEMT-URANS로 단일로터 추력·토크 **평균 4% 이내**, 코액시얼 **5% 이내** 예측.

## 34. 안전성·신뢰도·인증 (정량 목표치 확보)

| Functional Hazard Assessment for the eVTOL (NASA/TM-20210024234, PDF) | 2022 | https://ntrs.nasa.gov/api/citations/20210024234/downloads/NASA-TM-20210024234.pdf |
| Design Concepts to Meet EASA SC-VTOL-01 Single Failure Criteria (NTRS PDF) | 2022 | https://ntrs.nasa.gov/api/citations/20220005985/downloads/20220422a%20Propulsion_Committee-Single_Failures_06.pdf |
| A comprehensive review of reliability factors in all-electric aviation (CEAS) | 2026 | https://link.springer.com/article/10.1007/s13272-026-00964-0 |
| System dynamics analysis of development risks in emerging eVTOL | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S0957417425039788 |
| Crashworthiness analysis and optimization for eVTOL vehicles (CJA) | 2024 | https://www.sciopen.com/article/10.7527/S1000-6893.2024.31282 |

`[검색확인]`: 추진계 고장률 **10^-4/비행시간 급**, 쿼드콥터 구성이 **7.97x10^-4/hr로 최악**.
EASA SC-VTOL는 **단일고장 무재앙 + 재앙사건 10^-9/hr 미만**을 요구 — 멀티로터가 이를 만족하기 어렵다는 것이
문헌의 공통 지적. **공통원인고장(CCF) 정량화는 미해결**.

## 35. 착륙·해상운용

| Composite Skid Landing Gear Optimal Design for Light VTOL UAV | 2020 | https://www.researchgate.net/publication/344015528 |
| A Review on VTOL Autonomous Landing Strategies on Naval Dynamic Surfaces (PDF) | 2024 | https://eurognc.ceas.org/archive/EuroGNC2024/pdf/CEAS-GNC-2024-048.pdf |
| Visual Servoing MPC for Autonomous Shipboard Rotorcraft Landing in High Sea States (JGCD) | 2025 | https://arc.aiaa.org/doi/10.2514/1.G009512 |
| An Active Flow Control over the Ship Deck for Helicopter Shipboard Operations (오픈) | 2024 | https://doi.org/10.3390/aerospace11020119 |

`[검색확인]`: **착륙 단계가 전 항공사고의 44.4%**, 무인기 사고 중 착륙 관련이 **최대 80%**.
KARI TR-60이 해경 함정(10kt 항주) 이착함 시험을 완료한 것과 직결되는 영역.

## 36. 도시 풍환경

| Towards Safer UAV Operations in UAM: 3D Automated Modelling for CFD-Based Microweather (오픈) | 2025 | https://doi.org/10.3390/drones9110730 |
| High-Resolution Urban Wind Risk Assessment Using UAV-CFD Integrated Modeling (오픈) | 2026 | https://doi.org/10.3390/su18073268 |
| Integrating wind field analysis in UAV path planning (CJA) | 2025 | https://www.sciencedirect.com/science/article/pii/S1000936125002110 |
| Research on Impact of Urban Extreme Wind Fields on UAV Flight Stability (오픈) | 2026 | https://www.mdpi.com/2076-3417/16/1/145 |
| Hazardous flight region prediction for small UAV in urban area using DNN | 2021 | https://www.sciencedirect.com/science/article/abs/pii/S1270963821005708 |

## 37. 소음 설치효과 · 재료 인증 · 기타

| 문헌 | 연도 | URL |
|---|---|---|
| Aeroacoustic Optimization of Installed Propellers (NTRS PDF) | 2024 | https://ntrs.nasa.gov/api/citations/20240004643/downloads/Aeroacoustics_2024_paper-15.pdf |
| Aeroacoustic installation effects in multi-rotorcraft: small drone model | 2022 | https://www.sciencedirect.com/science/article/abs/pii/S1270963822004369 |
| Aerodynamic and aeroacoustic design optimization of UAVs using a surrogate model (JSV) | 2024 | https://www.sciencedirect.com/science/article/pii/S0022460X2400302X |
| Acoustic and aerodynamic installation effect on phase-... (ERF 2025 PDF) | 2025 | https://elib.dlr.de/218434/1/ERF2025_626.pdf |
| Rotor Blade Airfoil Design for High-Altitude Long-Endurance VTOL UAVs (ERF PDF) | - | https://dspace-erf.nlr.nl/server/api/core/bitstreams/293cde0a-eca3-45bb-b6c4-a192b51b798c/content |
| Multi-objective Optimization for Propeller and Motor Size Selection in Electric UAV | 2024 | https://link.springer.com/chapter/10.1007/978-981-97-4010-9_66 |
| Rapid Optimal Matching Design of Heterogeneous Propeller Propulsion (오픈) | 2025 | https://doi.org/10.3390/drones9100718 |
| Impact of the Ceiling Effect on Thrust in Quadcopters (ASCE) | 2026 | https://ascelibrary.org/doi/10.1061/JAEEEZ.ASENG-6567 |
| Materials and Energy-Centric Life Cycle Assessment for Drones: A Review (오픈) | 2025 | https://doi.org/10.3390/jcs9040169 |
| Life-cycle sustainability assessment of eVTOL propulsion pathways | 2026 | https://www.sciencedirect.com/science/article/abs/pii/S0195925526003094 |
| Bird strike damage and analysis of UAV airframe | 2019 | https://www.sciencedirect.com/science/article/pii/S245232161930054X |
| Bird Strike-Induced Damage in Bio-Inspired Corrugated Helicoidal Laminates (AIAA J) | 2025 | https://arc.aiaa.org/doi/10.2514/1.J066182 |
| Design and Control of a Coaxial Dual-rotor Tailsitter Based on **Swashplateless** Mechanism (arXiv) | 2025 | https://arxiv.org/html/2511.04251v1 |
| Cyclic Blade Pitch Control **Without a Swashplate** for Small Helicopters (PDF) | 2018 | https://www.modlabupenn.org/wp-content/uploads/2018/05/paulos_cyclic_blade_pitch_JGCD_2018.pdf |
| Wind tunnel blockage corrections for propellers (DTIC PDF) | - | https://apps.dtic.mil/sti/tr/pdf/AD1005600.pdf |
| An Experimental Evaluation of Wind Tunnel Wall Correction (NASA PDF) | 1996 | https://rotorcraft.arc.nasa.gov/Publications/files/Langer_AHS96.pdf |

`[검색확인]` 요점:
- **설치 산란효과**로 드론 소음이 증폭 또는 차폐된다 — 로터 장착 위치가 음향 설계 변수.
- 풍동 보정: **Glauert는 고정익용이라 로터에 부적합** → **Heyson 보정**이 로터 후류 모델과 호환.
- 재료: FDM 폴리머의 **NCAMP B-basis 설계허용치**가 ULTEM 9085·HexPEKK에 존재
  (우리 PLA는 이런 통계적 허용치가 없다 — 정직 한계로 기록할 항목).
- **스와시플레이트리스**(모터 토크 변조로 사이클릭 생성)가 소형 로터에서 실증 — 기구 단순화 경로.

## 38. 3차 수집 후 남은 미탐색

UTM/교통관리 상세, 복합재 제조공정(RTM·필라멘트 와인딩), 블레이드 침식·보호,
전자기 적합성(EMC)·낙뢰, 제조원가 추정, 페이로드 짐벌 통합.

---
# 4차 수집 (검색 16회 추가 — 누적 84회)

## 39. 소음 — 저충실도로 바로 구현 가능한 것 (최대 수확)

| 문헌 | 연도 | URL |
|---|---|---|
| **Development of New Empirical Rotor Broadband Noise Prediction Models for UAM** (Li & Lee) | 2024 | https://arc.aiaa.org/doi/10.2514/6.2024-2473 |
| **Noise Prediction and Mitigation for UAS and eVTOL Aircraft: A Survey** (Drones, 오픈) | 2025 | https://www.mdpi.com/2504-446X/9/8/577 |
| Prediction and Control of Broadband Noise Associated with AAM - A Review (오픈) | 2024 | https://www.mdpi.com/2076-3417/14/18/8455 |
| A Dual-Approach Framework for eVTOL Climb Noise Mitigation (NASA/TM-20250009012, PDF) | 2025 | https://ntrs.nasa.gov/api/citations/20250009012/downloads/NASA-TM-20250009012%20final.pdf |
| Prediction-Based Auralization of a Multirotor UAM Vehicle (NTRS PDF) | 2021 | https://ntrs.nasa.gov/api/citations/20205010694/downloads/20205010694_ST21_Paper.pdf |
| Comprehensive Rotorcraft Broadband Noise Prediction (박사논문, 오픈) | - | https://escholarship.org/content/qt0pp5r0x4/qt0pp5r0x4_noSplash_98efc3ced97302ce44ec080b006928cb.pdf |
| On-field noise measurements and acoustic characterisation of multi-rotor sUAS | 2023 | https://www.sciencedirect.com/science/article/pii/S1270963823004340 |
| The effects of eVTOL aircraft noise on humans (UK CAA, PDF) | - | https://www.caa.co.uk/publication/download/20247 |
| NASA Aircraft Flyover Simulation 데이터 서버 | - | https://stabserv.larc.nasa.gov/flyover/ |

**핵심** `[검색확인]`: 광대역 소음 표준모델은 **Pegg**와 **BPM(Brooks-Pope-Marcolini)** 두 계열.
Li & Lee(2024)는 **팁 마하수·콜렉티브·비틀림·솔리디티·반경만으로** 후연 광대역 소음을 예측하는
데이터기반 모델을 만들었다(BEMT+XFOIL+UCD-QuietFly로 학습셋 생성 → ANN/선형회귀).
**우리는 이미 BEMT와 NeuralFoil을 갖고 있으므로 같은 입력이 이미 손에 있다** — 즉시 구현 후보 1순위.
주의: BPM의 LBL-VS(층류경계층 와류흘림) 항은 **비트립 블레이드에서 중요하지만 임의 튜닝을 요구**한다.
NASA는 **음향 반구(hemisphere) 선계산 + 대기전파** 방식으로 비행경로 소음을 만든다 — 관측자 모델 표준.

## 40. 프로펠러 성능 데이터베이스 (무료)

| 자료 | URL |
|---|---|
| **UIUC Propeller Data Site** (Vol 1~4, 저Re 소형 프로펠러 실측) | https://m-selig.ae.illinois.edu/props/propDB.html |
| Performance Testing of APC Electric Fixed-Blade UAV Propellers (Vol 4, PDF) | https://m-selig.ae.illinois.edu/pubs/DantskerCaccamoDetersSelig-2022-AIAA-Paper-2022-4020-APCEPropTestsVol4.pdf |
| Propeller Performance Data at Low Reynolds Numbers (Brandt & Selig, PDF) | https://m-selig.ae.illinois.edu/pubs/BrandtSelig-2011-AIAA-2011-1255-LRN-Propellers.pdf |
| **PropFolio** — 현대화된 APC 성능 DB(검색 UI + OpenVSP 3D 기하) | 2026 | https://propfolio.live/ |
| APC 공식 성능 데이터 | https://www.apcprop.com/technical-information/performance-data/ |

## 41. 비축류(경사) 유입 — 전환 구간 정확도의 핵심

| **Assessing the Fidelity of Steady-State MRF Modeling for UAV Propeller in Non-Axial Inflow** (오픈) | 2026 | https://doi.org/10.3390/aerospace13020198 |
| Effect of disk angle-of-attack on aerodynamic performance of small propellers | 2019 | https://www.researchgate.net/publication/334412650 |
| Evaluation of low fidelity and CFD methods for a small propeller | 2020 | https://www.researchgate.net/publication/347903878 |

**정량 경계** `[검색확인]`: 축류·준축류에서 추진효율 오차 **5% 미만**. 비축류에서 **전진비 mu<=0.40이면
추력·동력 오차 10% 이내로 정상 RANS(MRF)가 유효**하나, **mu=0.70의 극단 에지와이즈에서는 붕괴**
(frozen-rotor 가정이 물리적 의미를 잃음). 우리 BEMT의 전환 구간 신뢰범위를 정할 때 참조할 경계.
BEMT 계열은 **에지와이즈 비대칭 하중을 근본적으로 못 잡는다** → 방위각 분할 BEMT(azimuthal BEMT)나
Pitt-Peters 3상태(균일/좌우/전후)로 보완하는 것이 표준 대응.

## 42. 동적 전환 코리도

| Dynamic conversion corridor of tiltrotor under accelerating and decelerating conditions (Acta Aero) | 2025 | https://hkxb.buaa.edu.cn/EN/10.7527/S1000-6893.2025.31377 |
| Interaction effects on the conversion corridor (Manchester 무료 미러) | 2021 | https://research.manchester.ac.uk/files/195430043/interaction_effects_on_the_conversion_corridor_of_tiltrotor_aircraft.pdf |

`[검색확인]`: 코리도 결정 원리는 **하한=날개 실속, 상한=로터 소요동력**(+블레이드 플래핑).
**작은 가속도가 효율에 유리하나, 과한 가속은 소요동력 한계를 넘어 전략 자체를 불가능하게 만든다**
→ 코리도는 정적 영역이 아니라 **가감속에 따라 변하는 동적 영역**이다.
로터-날개 간섭은 **약 50 kt까지는 피치자세에 영향이 작고**, 그 이후 후류가 날개를 덮는다.

## 43. 고장 대응 · 조종성 시뮬레이션

| 문헌 | 연도 | URL |
|---|---|---|
| An Active Fault-Tolerant Online Control Allocation for a Dual-System UAV in Transition Flight (arXiv) | 2025 | https://arxiv.org/pdf/2510.04853 |
| Active fault tolerant control for multirotor UAVs: controllability, design and experiment | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S096706612500259X |
| Nonlinear control of quadrotor under rotor failure for robust trajectory tracking (Sci Rep, 오픈) | 2025 | https://www.nature.com/articles/s41598-025-26264-x |
| Co-design of a multirotor UAV with robust control considering handling qualities and motor failure | 2023 | https://www.sciencedirect.com/science/article/abs/pii/S1270963823006740 |
| Hardware-in-the-Loop Validation of Fault-Tolerant Control for Quadcopter Motor Faults (오픈) | 2025 | https://doi.org/10.3390/fractalfract9110682 |
| Outer-Loop Control Design and HQ Assessment for Coaxial-Compound Helicopter and Tiltrotor (PDF) | 2020 | https://www.sjsu.edu/researchfoundation/docs/VFS_2020_Berger2.pdf |
| An Investigation of Large Tilt-Rotor Hover and Low Speed Handling Qualities (NASA PDF) | 2011 | https://rotorcraft.arc.nasa.gov/Publications/files/AHS2011_LowSpeedHQs_v4.1_Final_3346_874.pdf |
| Pilot-in-the-loop framework for **tiltrotor ship operations** (AW609, VFS 81st) | 2025 | https://proceedings.vtol.org/81/modeling-and-simulation/development-of-a-comprehensive-simulation-framework-with-pilot-in-the-loop-for-tiltrotor-ship-operations-feasibility-assessment. |
| Piloted Simulation Evaluation of Maneuver Optimization Control for a Tiltrotor (VFS 80th) | 2024 | https://proceedings.vtol.org/80/handling-qualities/piloted-simulation-evaluation-of-maneuver-optimization-control-for-a-tiltrotor-aircraft |

`[검색확인]`: 틸트로터 **외루프 제어법칙이 Break Turn·고속 가감속에서 Level 1**을 받았고
**피치자세 포착·정현합 추적에서는 Level 2** — 우리 `control_design.py`가 SAS로 Level 3→1을 만든 것과
같은 계열의 결과. 중복 조종면 배분이 조종사 부하를 줄인다는 점도 일치.

## 44. 대리모델·설계공간 탐색

| Aerodynamic optimization of a coaxial rotor using deep learning multi-fidelity surrogate (오픈) | 2025 | https://www.tandfonline.com/doi/full/10.1080/19942060.2025.2528120 |
| Optimization Design and Propulsion Sizing of Double-Layer Staggered Octocopter (오픈) | 2024 | https://onlinelibrary.wiley.com/doi/10.1155/2024/5562139 |
| Aerodynamic/aeroacoustic variable-fidelity optimization of helicopter rotor via hierarchical Kriging (CJA) | 2019 | https://www.sciencedirect.com/science/article/pii/S1000936119303498 |
| Surrogate-based robust design optimization by Chebyshev-transformed orthogonal grid (SMO) | 2024 | https://link.springer.com/article/10.1007/s00158-024-03839-2 |
| Interpretable and Explainable Surrogate Modeling: state-of-the-art survey (arXiv) | 2026 | https://arxiv.org/pdf/2604.14240 |

## 45. 소음 인증 지표

| Application of Noise Certification Regulations within Conceptual Aircraft Design (오픈) | 2021 | https://www.mdpi.com/2226-4310/8/8/210 |
| FAR Part 36 Noise Standards (eCFR) | - | https://www.ecfr.gov/current/title-14/chapter-I/subchapter-C/part-36 |
| Guidance for Helicopter Community Noise Prediction (ACRP 02-44, PDF) | - | https://onlinepubs.trb.org/onlinepubs/acrp/docs/ACRP02-44_FR.pdf |

`[검색확인]`: 회전익 인증은 **SEL·EPNL·LAmax** 3종을 직선 통과·모의 출발·접근에서 측정.
우리 `acoustics.py`는 dBA 단일점만 낸다 — 인증 지표 체계와의 간극을 정직 항목으로 기록할 것.

## 46. 4차 수집 후 남은 미탐색

UTM/교통관리 상세, 페이로드·짐벌 통합, EMC·낙뢰, 제조원가 추정,
복합재 제조공정(RTM·와인딩) 상세, 블레이드 침식(헬기 자료는 확보, UAV 전용은 희박).

---
# 5차 수집 (검색 8회 추가 — 누적 92회)

## 47. 로터 사이징 정량 앵커 (우리 hover 모델 직접 대조)

| 문헌 | 연도 | URL |
|---|---|---|
| **Parametric Study of eVTOL Rotor Acoustic Design Trades** (OpenVSP + PSU-WOPWOP) | 2021 | https://arc.aiaa.org/doi/10.2514/6.2021-1987 |
| Conceptual Design Trade Studies for Acoustic Predictions (NASA NTRS PDF) | 2024 | https://ntrs.nasa.gov/api/citations/20240000889/downloads/1690_Radotich_Final_Revised_021324.pdf |
| Optimum Hover Conditions for Reduced Noise From a Notional eVTOL Rotor | 2025 | https://arc.aiaa.org/doi/10.2514/6.2025-3136 |
| Estimation of eVTOL Flight Performance Using Rotorcraft Theory (ICAS 2022 PDF) | 2022 | https://www.icas.org/icas_archive/ICAS2022/data/papers/ICAS2022_0408_paper.pdf |
| Independent Effects of Blade Number and Solidity on Cyclorotor Hover (오픈) | 2026 | https://www.mdpi.com/2226-4310/13/9/765 |

**핵심 앵커** `[검색확인]`:
- **호버 FoM: 헬리콥터 0.74~0.77 / 틸트로터 0.78~0.81** (높은 비틀림 + 높은 디스크로딩 덕). 우리 FM 가정 검증용.
- **블레이드 수는 공력이 아니라 진동하중(동역학) 기준으로 정한다**. 호버 성능은 **솔리디티가 지배**, 블레이드 수는 부차적.
- 팁속도별 블레이드 수는 **블레이드 세장비 9~14** 유지로 정해진다.
- 저소음 로터: 테이퍼·비틀림 조합으로 **최대 -7 dB 가능하나 동력하중 -15%**. 디스크로딩 감소만이 소음·성능 양쪽에 이득.
- 2025년 결과: **솔리디티가 높은 쪽이 같은 추력에서 더 조용할 수 있다**(기존 통념과 반대).
- 자동회전 안전 강하율을 위해서는 **디스크로딩 <= 10 lb/ft^2**, 그리고 **콜렉티브 제어 필수**.

## 48. 틸트로터 날개 두께 — 우리 날개 설계의 문헌 기준

`[검색확인]`: **V-22는 t/c 23%의 예외적으로 두꺼운 날개**를 쓴다 — **비틀림 강성**(훨플러터 지배 인자) 때문.
복합재 탄성 테일러링을 쓰면 **같은 무게·안정성으로 23% → 18%까지** 낮출 수 있다.
날개 **플랩방향 굽힘강성과 비틀림 강성이 훨플러터 안정성을 크게 좌우**한다.

| Aeroelastic Tailoring of the NGCTR-TD Composite Wing (오픈) | 2022 | https://doi.org/10.3390/aerospace9070335 |
| Rotor Design for Whirl Flutter: An Examination of Options (NASA PDF) | 1999 | https://rotorcraft.arc.nasa.gov/Publications/files/Acree_AHS99.pdf |
| A Multidisciplinary Mid-fidelity Approach for Tiltrotor Wing Aeroelastic Design (VFS 80th) | 2024 | https://proceedings.vtol.org/80/dynamics/a-multidisciplinary-mid-fidelity-approach-for-tiltrotor-wing-aeroelastic-design-based-on-structural-mesh-morphing |

## 49. 꼬리날개 — 틸트로터는 헬리콥터와 부호가 반대다

`[검색확인]`: 일반 헬리콥터는 꼬리날개가 주로터 **다운워시** 안에서 작동하지만,
**틸트로터는 말린 팁와류가 꼬리날개에 순 업워시(upwash)를 유도**한다 — 부호가 반대.
전진비행에서 날개 후류가 하류로 실려가 **꼬리날개 다운워시가 피칭모멘트에 큰 영향**을 준다.
우리 `oas`/꼬리 사이징이 이 부호를 반영하는지 점검 필요.

## 50. 5차 수집 후 남은 미탐색

페이로드·짐벌 통합, EMC·낙뢰, 제조원가 상세(모델 개념은 확보: EWH/SCE/HRF),
복합재 제조공정(RTM·와인딩) 상세, UAV 전용 블레이드 침식.

---
# 6차 수집 (검색 12회 추가 — 누적 104회)

## 51. NDARC 2025 개정판 · 로터크래프트 설계 리뷰 (무료)

| 문헌 | 연도 | URL |
|---|---|---|
| **NDARC Theory — NASA/TP-20250010468** (2022판보다 최신) | 2025 | https://rotorcraft.arc.nasa.gov/ndarc/media/Files/reportsAndPapers/Johnson%20TP-202510468.pdf |
| **Progress in Rotorcraft Design: 1974-2024** (50년 리뷰) | 2025 | https://www.researchgate.net/publication/385743651 |
| **Recent Studies about Rotorcraft and Advanced Air Mobility** (JSASS, 무료 PDF) | 2025 | https://www.jstage.jst.go.jp/article/tjsass/68/1/68_T-24-23/_pdf |
| A Survey of Recent Developments in Rotorcraft Design Optimization (J. Aircraft) | - | https://arc.aiaa.org/doi/abs/10.2514/1.58 |
| NASA Reference Motor Designs for eVTOL (NTRS PDF) | 2021 | https://ntrs.nasa.gov/api/citations/20210017935/downloads/UAM%20Motor%20Design%207_7_2021%20(1).pdf |
| ADS-27A-SP 로터크래프트 진동 설계표준 (무료 PDF) | - | https://www.avmc.army.mil/Portals/51/Documents/TechData%20PDF/ADS27ASP.pdf |

`[검색확인]`: **모터 중량은 출력보다 토크에 더 강하게 비례**한다. eVTOL 사이징에서 **피크 출력은 덜 중요**
(피크 지속시간이 호버 소요시간보다 짧기 때문) — 연속 정격이 사이징을 지배.
진동 기준(ADS-27A): 샤프트 마운트 **0.5 ips 이하**, 테일로터/기체 접합부 **0.3 ips 이하**.

## 52. 저레이놀즈 로터 — 화성 헬리콥터가 최전선이다

| Mars Helicopter Ingenuity Rotor Geometry (NASA/TM-20240001510, PDF) | 2024 | https://rotorcraft.arc.nasa.gov/Publications/files/1699_Koning_TM_020224.pdf |
| Mars Science Helicopter Rotor Geometry (NASA/TM-20240013701, PDF) | 2024 | https://ntrs.nasa.gov/api/citations/20240013701/downloads/msh-airfoil-rotor-geom-20250203.pdf |
| Conceptual Design of the Next Generation of Mars Rotorcraft (PDF) | - | https://rotorcraft.arc.nasa.gov/Publications/files/MSH_summary_AIAA_ASCEND_final.pdf |
| Aeromechanical Analysis of a Next-Generation Mars Hexacopter Rotor (UMD PDF) | 2022 | https://faculty.eng.umd.edu/sites/faculty.eng.umd.edu/files/CLJD_JA2022.pdf |
| Rotor Design for Mars Helicopters (NASA NAS) | 2025 | https://www.nas.nasa.gov/pubs/ams/2025/03-27-25.html |
| Long-Range Mars Rotorcraft Design Optimization using ML (PDF) | - | https://rotorcraft.arc.nasa.gov/Publications/files/Cornelius_LRMR_f81.pdf |

**왜 우리와 관련 있나** `[검색확인]`: 화성 로터는 **Re 11,000(Ingenuity) ~ 15,000-25,000(MSH)** 에
**팁 마하 0.7~0.9**라는 극단 조합이다. 우리 소형 프롭로터도 저Re 영역이라 **저Re 압축성 익형 연구의
최전선이 여기**다. NASA **ROAMX** 프로젝트가 저Re·압축성 익형과 신형 로터를 전산·실험으로 개발 중이고,
진화알고리즘 **ELISA**로 호버 성능을 최적화한다.
설계 지침: **저Re에서 최고 L/D 익형은 얇다**, 그리고 **얇은 단면은 압축성 발현이 늦다** — 두 요구가 같은 방향.

## 53. 유입 난류 흡입 소음 (우리 소음 모델의 누락 소스)

| Numerical simulations of large-scale turbulence ingestion by a forward flight propeller (JASA) | 2025 | https://pubs.aip.org/asa/jasa/article/158/1/826/3356338/ |
| Experimental study of the turbulence ingestion noise of rotor blades | 2024 | https://www.researchgate.net/publication/379705674 |
| Numerical study of rotor unsteady forces and noise due to grid-generated turbulence (PoF) | 2023 | https://pubs.aip.org/aip/pof/article/35/1/015141/2868183/ |
| Turbulence distortion matters in predicting inflow turbulence noise (WES, 오픈) | 2026 | https://wes.copernicus.org/articles/11/299/2026/ |

`[검색확인]`: **앞전이 톤 소음과 저·중주파 광대역을 지배**, 뒷전은 고주파에서 유의해진다.
**소규모 난류는 진폭변조**, **대규모 난류는 haystacking과 광대역 혹**을 만든다.
eVTOL 소음 분류: 비결정론적 협대역(난류 흡입) + 비결정론적 광대역(블레이드-후류 간섭·자체소음·난류흡입).

## 54. 하이브리드 동력 · 가변속 구동계

| **Deterministic hybrid power system considering failure modes in generic quad tiltrotor** (Aero J) | 2025 | https://www.cambridge.org/core/journals/aeronautical-journal/article/abs/deterministic-hybrid-power-system-considering-various-failure-modes-in-generic-quad-tiltrotor-aircraft/1BEF1D37AB405B55227DACB476A303F1 |
| Optimization of Electrified, Variable Speed Drivetrain Concepts (VFS 80th) | 2024 | https://proceedings.vtol.org/80/aircraft-design/optimization-of-electrified-variable-speed-drivetrain-concepts-for-enhanced-vehicle-performance |
| Sizing and Performance of an Electrically-Augmented Gearbox for EAP (AIAA) | 2024 | https://arc.aiaa.org/doi/10.2514/6.2024-4179 |
| Comparison of Energy Sources for Electric Powertrain in Tilt-Rotor UAM (오픈) | 2025 | https://doi.org/10.3390/engproc2025090069 |
| A battery dataset for eVTOL aircraft (Nature Sci Data, **오픈 데이터셋**) | 2023 | https://www.nature.com/articles/s41597-023-02180-5 |
| Lithium-Ion Battery Modeling for Aerospace (SUAVE PDF) | 2021 | https://suave.stanford.edu/publications/2021_Battery_Degradation_Modeling.pdf |

`[검색확인]`: 쿼드 틸트로터 고장모드는 **OEI(엔진1)·OBI(배터리팩1)·OPI(프롭로터1)** 3종으로 정리된다.
**eVTOL 배터리 듀티는 시작·끝에 고전류, 중간에 중간부하, 휴지 없음** — 22셀 21,392사이클 공개 데이터셋 존재.
가변 로터속도는 전기모터로 **터빈속도와 독립적으로** 구현 가능(우리 rpm 스케줄 미모델 항목과 연결).

## 55. 6차 수집 후 남은 미탐색

페이로드·짐벌 통합, EMC·낙뢰, 복합재 제조공정 상세, UAV 전용 블레이드 침식,
제조원가 상세(EWH/SCE/HRF 개념만 확보).

---
# 7차 수집 (검색 8회 추가 — 누적 112회)

## 56. 위상 동기화 — 소프트웨어만으로 얻는 소음 저감 (쿼드 구성 직결)

| 문헌 | 연도 | URL |
|---|---|---|
| **Aeroacoustic Study of Synchronized Rotors** (오픈) | 2025 | https://doi.org/10.3390/aerospace12020162 |
| Numerical Study on Dual-Rotor Phase Synchronization for Tonal Noise Counteraction (오픈) | 2025 | https://www.frontierspartnerships.org/journals/aerospace-research-communications/articles/10.3389/arc.2025.15262/full |
| **An Experimental Evaluation of an Electronic Rotor Phase Synchronization System** (DOT 무료 PDF) | 2025 | https://rosap.ntl.bts.gov/view/dot/88012/dot_88012_DS1.pdf |
| Experimental study on noise reduction of multi-rotor by phase synchronization (JSV) | 2022 | https://www.sciencedirect.com/science/article/abs/pii/S0022460X22003947 |
| Phase Synchronisation for Tonal Noise Reduction in a Multi-Rotor UAV (Bristol) | - | https://research-information.bris.ac.uk/en/publications/phase-synchronisation-for-tonal-noise-reduction-in-a-multi-rotor-/ |
| Broadband noise modulation of multirotor aircraft (JASA) | 2025 | https://pubs.aip.org/asa/jasa/article/157/2/924/3334479/ |

**정량** `[검색확인]`: 로터 간 방위 위상차를 맞추면 상쇄간섭으로 BPF 소음이 줄어든다.
2엽 **위상차 90°에서 1차 BPF −19 dB**, 5엽 **36°에서 −15 dB**. 다른 연구는 1차 BPF **−24 dB**,
전체 음압 **−6 dB**. 실증(헥사콥터 무향실)에서는 **20° 방위 구간에 −10 dB**, 타 방향 증가는 제한적.
**프로펠러 간격은 위상동기화를 적용하면 영향이 거의 없다.** 최대 성가심은 동위상일 때.
→ **형상 변경 없이 제어만으로 얻는 저감**이라 우리 쿼드 구성에 즉시 검토 가치가 있다.

## 57. 로터 허브 항력 — 우리 항력 빌드업의 큰 누락 가능성

| A review of 60 years of rotor hub drag and wake physics: 1954-2014 | 2016 | https://www.researchgate.net/publication/301678986 |
| An Experimental Investigation of Helicopter Rotor Hub Fairing Drag (NTRS PDF) | 1990 | https://ntrs.nasa.gov/archive/nasa/casi.ntrs.nasa.gov/19900002385.pdf |
| Investigation of drag and wake turbulence of a rotor hub (AST) | 2012 | https://www.sciencedirect.com/science/article/abs/pii/S1270963812001629 |
| Rotor Hub Flows — Penn State Rotary Wing Aero Group | - | https://www.rotoraero.psu.edu/rotor-hub-flows/ |

`[검색확인]`: **로터 허브 조립체가 헬리콥터 기생항력의 최대 30%**, 구성에 따라 **허브+파일런이 최대 40%**.
페어링은 **상면 원호 + 하면 평면**이 최대 저감, 허브-파일런 간극은 상호간섭항력을 키운다.
Clean Sky 2 **FURADO**가 RACER용 풀페어링 로터헤드를 CFD 최적화 중.
`[적용 2026-08-28]` 점검 결과 **나셀·허브·붐·접합부가 전부 없었다** (붐은 질량만 청구, 항력 미청구).
`parasite_drag.py` 신설. 다만 **30%를 그대로 쓰지 않았다** — 에지와이즈 대형 관절허브 측정치라
순항 나셀 0°(축류·스피너 뒤)에 수입하면 과대계상이다. 기하로 쌓고 문헌은 타당성 밴드로만 사용,
그 밴드가 **내 나셀 형상계수 오류를 즉시 잡았다**(동체용 식을 f=2.6에 써서 FF 4.41 → 허브+나셀
60%로 상한 초과 → Raymer 나셀식 `1+0.35/f`로 교정, 5.5%로 정상화).
**결론**: 허브 스피너 페어링이 총 항력면적의 **14%**를 없앤다(프린팅이라 질량 무시가능).

## 58. 저Re 압축성 익형 실험 데이터 (ROAMX)

| **Experimental Results for Mars Rotorcraft Airfoils (NASA/TM-20240004230, PDF)** | 2024 | https://rotorcraft.arc.nasa.gov/Publications/files/NASA-TM-20240004230.pdf |
| Overview and Introduction of the ROAMX Project | 2023 | https://www.researchgate.net/publication/374544392 |
| Optimization of Low Reynolds Number Airfoils for Martian Rotor Using Evolutionary Algorithm | 2020 | https://www.researchgate.net/publication/338399960 |
| Optimized Airfoil Design for Low-Reynolds Flight (NASA 특허 TOP2-333) | - | https://technology.nasa.gov/patent/TOP2-333 |

`[검색확인]`: **roamx-0201 / clf5605 익형을 M=0.60, Re=20,000에서 도호쿠대 화성풍동으로 실측**.
저Re + 고아음속 조합의 **공개 실험 데이터**는 희소하다 — 우리 NeuralFoil 저Re 신뢰도 점검에 쓸 수 있다.

## 59. 블레이드 손상 · 기타

| Performance and Damage Study of Composite Rotor Blades under Impact (PMC 무료) | 2024 | https://pmc.ncbi.nlm.nih.gov/articles/PMC10934056/ |
| Risk severity evaluation of UAM rotor blades towards impact events (AST) | 2025 | https://www.sciencedirect.com/science/article/abs/pii/S1270963825016190 |
| Investigation of the autogyro main rotor blade failure after flight tests | 2025 | https://www.sciencedirect.com/science/article/pii/S1350630725008775 |
| Design and Performance Study of Small Multirotor UAVs with Folding-Wing Range Extender (오픈) | 2025 | https://www.mdpi.com/2504-446X/9/12/877 |
| Aerodynamic Shape Optimization of Wing-Fuselage Intersection for Minimum Interference Drag (오픈) | 2025 | https://doi.org/10.3390/aerospace12050369 |

`[검색확인]`: 복합재 블레이드 충격 손상은 **박리·섬유파단·폼 붕괴** 3종이 주.
접합면 간섭항력은 잘 설계된 기체에서도 **기생항력의 6~10%**를 더하는 것이 개념설계 관례 `[적용 2026-08-28]` `parasite_drag.JUNCTION_FRACTION=0.08`로 반영
(설계가 나쁘면 훨씬 크고, 5~6% 미만은 드물다).

## 60. 포화 판정 (정직)

7차 수집에서 **페이로드·짐벌 통합, 항력 빌드업 일반론, V-n 선도, Sobol 민감도, 탄소튜브 붐**은
**교과서·상업 콘텐츠만 반환** — 해당 영역은 우리가 이미 정통 방법을 쓰고 있어 새 문헌이 없다는 뜻이다.
**아직 얇게라도 나오는 영역**: 전환 공력(중국 주도), 소음(위상동기화·광대역 저충실도), 저Re 익형(화성),
중충실도 공탄성(DUST/MBDyn), 인증(EASA MOC 개정 진행 중).
**사실상 고갈된 영역**: 고전 정식(교체 불필요), 풍동 벽보정, 기본 구조해석, 기본 최적화 알고리즘.

## 61. 소형 UAS BLDC 모터 사이징 — 우리 모터 질량 법칙의 검증·교정 (2026-08-28 추가)

| 문헌 | 연도 | URL |
|---|---|---|
| **Brushless DC Motor Sizing Algorithm for Small UAS Conceptual Designers** (Aerospace 11(8) 649, 오픈액세스) | 2024 | https://www.mdpi.com/2226-4310/11/8/649 |
| Heat Transfer Models and Measurements of Brushless DC Motors for Small UASs (Aerospace 11(5) 401) | 2024 | https://doi.org/10.3390/aerospace11050401 |
| Analytical Design and Performance Estimation Methods for Aircraft PM Synchronous Machines (NASA/TM-20230010737) | 2023 | https://ntrs.nasa.gov/api/citations/20230010737/downloads/TM-20230010737.pdf |
| Performance Testing and Modeling of a BLDC Motor, ESC and Propeller for a Small UAV (AIAA 2018-4584) | 2018 | https://arc.aiaa.org/doi/10.2514/6.2018-4584 |

`[전문확인]` **우리가 유도한 토크식이 논문 식과 정확히 일치한다.**
논문 식(4)(5): `M = 2·tau·U_id`, `U_id ≈ U_SFP = (pi/4)·Ds²·Ls`.
Ls = 0.6·Ds를 넣으면 `M = 0.942·tau·Ds³` — `propulsion.py`에서 독립 유도한 `0.94·tau·d³`와 같다.
NASA/TM도 `B̄Ā`를 "magnetic shear stress"라 부르며 같은 뼈대를 쓴다. **토크 쪽은 검증됨.**

`[전문확인]` **실제 운전 전단응력은 tau = 4.0~10.3 kPa**(논문 Table 3, 실측 모터 2대:
195g@0.167N·m, 120g@0.199N·m). 우리가 가정한 10 kPa은 그 범위의 **가장 공격적인 끝**이다.
배터리 질량까지 포함한 **순질량 변곡점은 tau ≈ 15 kPa** — 그 위로는 모터를 더 줄여도
효율 저하로 늘어나는 배터리가 이득을 먹는다.

`[전문확인]` **질량 회귀(식 14): `m_tot = 10.30 g/cm³ × U_SFP`** — 카탈로그 30개 대비 10% 이내,
전체 알고리즘은 실측 대비 질량 20%·효율 5%·온도 10% 이내. 이를 식(4)와 합치면
**비토크 = 2·tau / 10300**, 즉 tau=10.3 kPa에서 **2.0 N·m/kg**이다(우리 5.7이 아니라).
검산: 모터 2(0.199 N·m @ 10.3 kPa) → 99.5 g 예측 vs 실측 120 g, 20% 이내로 맞는다.

`[판단]` **우리 값 5.7 N·m/kg과의 차이는 두 가지에서 온다.**
(a) 우리는 `rho_eff=3500`을 모터 전체 부피에 적용했는데, 논문 회귀는 **스테이터 풋프린트**(벨·자석·
축·베어링을 제외한 훨씬 작은 부피)에 10,300을 적용한다. 물리적으로 논문 쪽이 옳다.
(b) 더 큰 오류는 **우리가 피크 토크를 연속운전 관계식에 넣고 있다**는 것. 호버(연속) 토크
0.382 N·m로 제대로 넣으면 모터 191 g / 로터군 347 g로, 현재 300 g 대비 **+16%**에 그친다.
피크 0.741 N·m를 그대로 넣으면 370 g가 되어 과대 사이징이다.

`[전문확인]` **논문이 우리 모델의 결함을 이름으로 지목한다**: "specific torque approaches are
unreliable because a motor's specific torque is a variable function of available cooling".
우리 모델은 정확히 그 **상수 비토크** 부류다. 논문 실측: 문헌 회귀가 60g짜리를 31g로,
**93% 과소예측**했고 그 이유는 열을 안 봐서다. 또 "lowering mass increases losses and
temperature, which the literature models ignore" — 우리가 이번 세션에 열 실패를 추적해
모터 질량에 도달한 그 결합을 논문이 이미 정식화해 두었다.

`[미적용]` **다음 작업 명세**:
1. `propulsion.rotor_mass_kg`의 상수 비토크를 논문 식(4)+(14)로 교체:
   `m_motor = 10300 * Q_cont / (2*tau)`, tau는 입력(기본 8~10 kPa, 측정범위 4.0~10.3).
2. **연속(호버) 토크로 사이징하고 피크는 버스트 여유로 검사** — 지금은 피크로 사이징해 과대.
3. `ETA_MOTOR = 0.85` 상수를 tau에 대한 함수로: 논문이 **전단응력↑ → 효율 거의 선형 저하**를
   보고한다. 지금 도구는 모터를 가볍게 고르면서 그 대가를 안 낸다.
4. `thermal.py`의 `R_MOTOR_OHM = 0.10` 가정을 논문의 권선저항 예측(카탈로그 20% 이내)으로.
   Aerospace 11(5) 401이 소형 UAS BLDC 열전달 모델·실측을 따로 다룬다.



## 62. 가변피치 쿼드 VTOL 실기 설계 — 순항 rpm 스케줄과 프로프로터 절충 (2026-08-28 추가)

**출처**: *Systematic design methodology for development and flight testing of a variable
pitch quadrotor biplane VTOL UAV for payload delivery*, arXiv:1801.02938 (IIT Kanpur).
페이로드 6kg, 총중량 18.5kg, 로터 R=0.42m, 2엽. **엔진+베벨기어 전동**(전동기 아님).
BEMT를 실험으로 검증한 뒤 설계했고 축소 시제기로 호버 비행까지 했다.

우리 기체(6.3kg, R≈0.15m, 독립 전동 4기)와 급도 추진 아키텍처도 다르므로 **절대 질량은
옮기지 않는다.** 옮길 수 있는 것은 설계 논리와 무차원 스케줄이다.

### 62.1 순항 rpm 스케줄 — 우리가 "미해결"로 적어둔 공백을 메운다
> "The operating RPM of the proprotors is **reduced from 3200 during hover to 2000 during
> forward flight** to ensure optimal performance during cruise flight."

**순항/호버 rpm 비 = 0.625.** 우리 `prop_forward.MIN_RPM_FRACTION = 0.35`는 스스로
"ASSERTED, not derived"라 표시돼 있고 `in_literature_band`가 0.40~0.70을 검사한다.
0.625는 **그 밴드 안이고 중앙 근처**다 — 밴드가 옳았다는 독립 확인이며, 동시에
**실제로 비행한 설계점**이라는 점에서 밴드보다 강한 증거다.

같은 논문의 결과: **"전진비행 소요전력이 호버 대비 64% 적다"** — 하이브리드 개념의 이득.

### 62.2 이 비가 아키텍처를 직접 가른다
우리 도구 측정(2026-08-28, FRONT2, R=0.15):

| | 순항 rpm 비 | 순항 η |
|---|---|---|
| 고정피치 | **0.956** | 0.593 |
| 가변피치 | 0.400 (구속에 붙음) | 0.731 |
| 문헌(가변피치 실기) | **0.625** | — |

고정피치가 순항에서 rpm을 거의 못 낮추는 것은 모델의 결함이 아니라 **아키텍처의 귀결**이다:
피치가 고정이면 추력은 rpm으로만 바뀌는데, 순항에서 rpm을 낮추면 유입각이 올라가
블레이드가 윈드밀링으로 밀린다 — 그게 우리 설계창의 상한 그 자체다. 0.625는 **가변피치만
접근 가능한 영역**이고, 따라서 이 논문은 §979의 아키텍처 표를 독립적으로 뒷받침한다.

우리 가변피치 해가 0.400에 붙어 있는 것은 `bound_driven`으로 이미 보고된다. 문헌값 0.625는
그 구속을 **문헌에 정박된 값으로 대체**할 수 있게 해준다(측정 진행 중).

### 62.3 프로프로터 절충을 가중치로 명시한다
> "The proprotor design with **24° preset angle and −24° twist** is designed based on
> **70% weightage to forward flight and 30% weightage to hovering** flight conditions."

호버/순항 절충을 **명시적 가중치**로 푸는 방법. 우리 도구는 지금 호버를 구속으로 두고
순항을 결과로 받는데, 이건 70/30 가중 목적함수라는 대안이 있다는 뜻이다. 미채택(기록만).

### 62.4 우리 설계창의 물리를 독립 서술로 확인
> "In hover, ... **generous blade area and higher tip speed is desirable**. In cruise ...
> profile losses need to be reduced, which hints at the use of **smaller blade area and
> lower tip speed** in cruise mode."

우리 고정피치 설계창(호버 실속 하한 ↔ 윈드밀링 상한)이 인코딩하는 긴장과 **같은 문장**이다.
2026-08-28 솔리디티 수정이 창을 통째로 아래로 옮긴 것도 이 서술과 맞는다(블레이드 면적이
늘면 호버 하한이 내려가고 순항 상한도 같이 내려간다).

### 62.5 질량은 옮기지 않는다 (정직)
Table V: 로터 어셈블리 **0.396kg × 4**, 날개 1.985×2, 엔진+기어박스 2.477, 프레임 3.326,
페이로드 6, 연료 1.15 → 18.5kg. 로터 어셈블리에 **모터가 없다**(중앙 엔진 구동). 우리
로터 그룹은 모터가 55%이므로 이 수치는 우리 손익분기(가변피치 기구 개당 **96g**) 판정에
**쓸 수 없다.** 기하 스케일링(R²~R³)으로 18~50g가 나오지만 그건 측정이 아니라 외삽이므로
결정 근거로 삼지 않는다. **콜렉티브 기구 질량은 여전히 미해결 공백이다.**

### 62.6 곁가지 — 스와시플레이트리스 (미채택)
동급 문헌에 "swashplateless mechanism ... **entirely passive**, 별도 서보 없이 스와시플레이트의
사이클릭 기능을 구현"이 나온다. 다만 이건 **사이클릭**(자세)이고 우리가 필요한 것은
**콜렉티브**(호버/순항 피치 레벨)이므로 우리 설계창 문제를 직접 풀지 않는다.
PVPP(§ STATUS 아키텍처 항목)와 혼동하지 말 것.

### 62.7 문헌의 전동 가변피치 쿼드는 "모터 1기 + 전동장치"다 (우리 모델과 다른 아키텍처)

동급 전동 VP 쿼드 시제기: **기체 1000g + 날개 160g(1m×2) + 배터리 250g = 총 1400g**,
"로터별 콜렉티브를 **개별 서보**로 제어", 그리고 "**단일 브러시리스 모터와 전동장치**로
로터를 구동". 별개 시제기로 240g급도 있다.
(*Experimental Evaluation of a Quadrotor Biplane with Variable Pitch Rotors*;
*Design, Development, and Closed-loop Flight-Testing of a **Single Power Plant** Variable
Pitch Quadrotor UAV*; *Towards Long-endurance Flight: ... Variable-pitch **Gasoline-engine**
Quadrotor*.)

**왜 하나같이 모터 1기인가**: 가변피치와 로터별 rpm 제어는 **대체재**다. 피치로 추력을
바꿀 수 있으면 rpm을 흔들 필요가 없고, 그래서 정속 구동원 하나로 충분해진다 — 오히려
그게 VP를 채택하는 *이유*다(큰 모터 1기의 효율, rpm을 빨리 못 바꾸는 가솔린 엔진 사용 가능,
로터 관성에 묶이지 않는 제어 대역폭).

**우리 모델은 다른 것을 모델하고 있다**: `variable_pitch=True`는 모터 4기를 그대로 두고
피치 자유도를 **추가**한다. 우리 동기가 제어가 아니라 **설계창 확장**(호버 피치 ↔ 순항 피치)
이므로 그 조합 자체는 방어 가능하다 — 틸트로터에서 콜렉티브는 제어가 아니라 스케줄용이다.
그러나 **문헌에 그 조합을 만든 사례가 없다**는 것은 기록해야 할 위험이다:
- 채택 시 우리는 선례 없는 구성을 만드는 것이고, 문헌의 VP 질량 데이터는 전부
  "모터 1기 + 전동장치" 기체에서 나온 것이라 **더더욱 우리 손익분기에 못 쓴다.**
- 대안으로 문헌 구성(모터 1기 + 전동장치 + 콜렉티브 4벌)을 따라가면 모터 질량은 줄지만
  전동축·베벨기어·단일고장점이 들어온다. 우리 `weights`는 둘 다 모델하지 않는다.

**결론(변동 없음)**: 콜렉티브 기구 질량은 여전히 미해결이고, 가변피치 수치는 상한이다.
이번 조사로 바뀐 것은 **그 상한이 왜 상한인지의 이유가 하나 늘었다**는 점이다 — 질량뿐
아니라 **아키텍처 선례**도 없다.


## 63. 실속 후 극선 — 우리 `+0.10`을 대체할 표준 모델 (2026-08-28 추가)

**왜 지금 중요한가**: 2026-08-28에 확정한 결과 — 트림 상태 FM에서는 이상(Betz) 블레이드가
이기지만 **추력 천장에서 진다(33.1N vs 42.2N, −21%)** — 는 실속 모델에 직접 걸려 있다.
그런데 우리 `Section.coeffs`의 실속 처리는 인용 없는 두 줄이다: **Cl을 cl_max=1.15에
평평하게 고정**하고 **Cd에 +0.10을 일괄 가산**.

### 63.1 표준 대체물: Viterna–Corrigan
풍력·회전익 BEM 코드에서 사실상 표준. 실속각을 넘어 90°까지 평판 이론으로 외삽한다.

```
Cl = A1·sin2α + A2·cos²α/sinα          A1 = Cd_max/2 ,  B1 = Cd_max
Cd = B1·sin²α  + B2·cosα               Cd_max = 1.11 + 0.018·AR
A2 = (Cl_s − Cd_max·sinα_s·cosα_s)·sinα_s/cos²α_s
B2 = (Cd_s − Cd_max·sin²α_s)/cosα_s
```
출처: L.A. Viterna & Janetzke 1982; L. Viterna & Corrigan 1982. AR은 "9~10이면 대부분에
쓸 수 있고 선택이 결과를 크게 바꾸지 않는다" → **Cd_max ≈ 1.28**.

### 63.2 우리 모델이 틀린 방향 (실측 대조, `SECTION` 기본값 기준)
실속각 α_s = 8.96°, Cl_s = 1.150, Cd_s = 0.0464.

| α | Cl 우리 | Cd 우리 | Cl Viterna | Cd Viterna | 양력 과대 |
|---|---|---|---|---|---|
| 10° | 1.150 | 0.146 | 1.069 | 0.054 | 1.08× |
| 15° | 1.150 | 0.146 | 0.869 | 0.101 | **1.32×** |
| 25° | 1.150 | 0.146 | 0.786 | 0.243 | **1.46×** |
| 40° | 1.150 | 0.146 | 0.770 | 0.541 | **1.49×** |
| 90° | 1.150 | 0.146 | 0.000 | 1.281 | (무의미) |

두 가지 오류가 같이 있다: **실속 후 양력을 1.08~1.5배 과대평가**하고(90°에서도 1.15를
유지한다 — 물리적으로 0이어야 한다), **깊은 실속의 항력을 과소평가**한다(40°에서 0.146 vs
0.541). 얕은 실속에선 반대로 항력이 과대다(10°에서 0.146 vs 0.054).

### 63.3 이 오류가 우리 결론에 미치는 방향 (중요)
실속한 블레이드의 양력을 과대평가한다는 것은 곧 **실속한 블레이드의 추력을 과대평가**한다는
뜻이고, 따라서 **더 많이 실속하는 블레이드를 편들어 준다**. 그게 Betz 블레이드다
(1/x 뿌리가 국소 양력계수가 가장 높아 먼저 떨어진다).

**따라서 우리가 보고한 Betz 추력 천장 벌점 −21%는 보수적이다.** Viterna로 바꾸면 더
나빠지지 실팔리지 않는다. 결론(FM은 Betz 승, 추력마진은 Betz 패)은 방향이 바뀌지 않는다.

같은 이유로 `hover_thrust_margin`도 전 형상에서 낙관 편향이다 — 추력 피크 콜렉티브가
ellipse 23.3° / linear 20.4°라 안쪽 스테이션이 우리 모델이 가장 틀리는 깊은 실속 영역에
들어간다. **미조치(다음 작업)**: Viterna 도입 후 설계창·추력마진 재측정.

### 63.4 접합 — 블렌딩은 필요 없다 (앞선 기술을 정정)
이 절은 처음에 "α_stall 근방을 블렌딩해야 한다"고 적었다. **틀렸다.** A₂와 B₂의 정의가
바로 그 접합을 강제한다:

- Cl: A₁sin2α_s + A₂cos²α_s/sinα_s = Cd_max·sinα_s·cosα_s + (Cl_s − Cd_max·sinα_s·cosα_s) = **Cl_s**
- Cd: B₁sin²α_s + B₂cosα_s = Cd_max·sin²α_s + (Cd_s − Cd_max·sin²α_s) = **Cd_s**

수치 확인(우리 `SECTION` 기본값, α_s = 8.96°): 양쪽 차이가 **1e-16** 수준이다.
즉 Viterna는 실속점에서 **구성상 C0 연속**이고 그대로 이어 붙이면 된다.

문헌이 다는 단서("α_stall에서 Cl/Cd가 평판 이론과 맞아야 한다")는 **연속성**이 아니라
외삽 **형상의 타당성**에 관한 것이다 — 우리 Cd_s = 0.046은 저Re 프로펠러 단면값이라
평판보다 훨씬 매끄러우므로, 실속 직후 구간의 기울기는 그만큼 신뢰도가 낮다.
그건 밴드로 다뤄야지 블렌딩으로 다룰 문제가 아니다.


## 64. 콜렉티브 기구 질량 — 미해결 공백을 경계짓는 실물 데이터 (2026-08-28 추가)

프로젝트에서 가장 오래 열려 있던 공백이자, 로터 피치 아키텍처 결정을 막고 있던 **단 하나의
숫자**다. 논문은 이 공백을 못 메웠다(§62.5, §62.7 — 동급 VP 쿼드가 전부 "모터 1기 +
전동장치" 구성이라 4모터 구성에 전이되지 않는다). **기성 부품 카탈로그가 메운다.**

### 64.1 기준 부품
**450급 RC 헬리콥터 완성 메인 로터 헤드 어셈블리 = 150~180g.** 구성에 블레이드 그립,
베어링, 댐퍼 고무, 링키지 로드, 볼 링크, 메인 샤프트, **스와시플레이트**가 모두 들어간다
(플라이바리스 450 헤드 0.15kg, 4엽 450 헤드 0.18kg). 450급은 **325mm 메인 블레이드**를
쓰므로 로터 반경이 약 **0.36m**다.

### 64.2 왜 이것이 우리 예산을 넉넉하게 통과시키는가
우리 설계는 R = **0.15m**, 즉 기준 부품의 **0.42배 반경**(기준이 우리의 2.4배)이다.
그리고 기준 부품은 **사이클릭 + 콜렉티브** 전 기능 헤드인데 우리가 필요한 것은
**콜렉티브뿐**이다(틸트로터에서 자세 제어는 로터별 rpm이 맡는다 — §62.7).

| | 반경 | 기능 | 질량 |
|---|---|---|---|
| 450급 기성 헤드 | 0.36m (**2.4배**) | 사이클릭 + 콜렉티브 | **150~180g** |
| 우리 필요분 | 0.15m | 콜렉티브만 | **예산 188g/개** |

즉 **더 크고 기능이 더 많은 기성품이 이미 예산 안에 들어온다.** 서보(마이크로급 10~25g)를
더해도 160~205g로 예산 근처이고, 반경이 0.42배이므로 실제 설계품은 이보다 한참 가벼울
여지가 크다(허브 질량은 대략 R²~R³로 준다 — 기하 스케일링만으로 26~49g).

### 64.3 결론 (정직한 범위)
**질량으로는 가변피치가 통과한다.** 이전에 "개당 96g은 빠듯하다"고 적었던 판단은 두 번
뒤집혔다 — 예산 자체가 추력천장 수정으로 96g → **188g**이 되었고(STATUS 아키텍처 항목),
동시에 2.4배 큰 기성 부품이 그 예산 안에 있음이 확인됐다.

**남는 것은 질량이 아니라 다른 것들이다**:
- **선례 위험(§62.7)**: 모터 4기 + 콜렉티브 4벌 조합을 만든 사례가 문헌에 없다.
- **신뢰도**: 기구 4벌은 고장 모드 4개다. 우리 `reliability`는 이걸 아직 안 센다.
  고정피치가 사는 것은 질량이 아니라 **부품 없음**이다.
- **모델 부재**: `weights`에 여전히 항목이 없다. 위 숫자들은 **예산과 경계**이지 우리
  모델이 계산한 값이 아니다.

따라서 상태는 "**질량 장벽 해소, 신뢰도·선례 미해결**"이다. 이전의 "질량 미해결"이 아니다.


### 64.4 정정 — "반경과 기능"으로 비교한 것은 틀렸다. **하중**으로 비교해야 한다
§64.2는 기준 부품이 우리보다 **크고 기능이 많으니** 예산을 통과한다고 적었다. 그 비교에는
로터 헤드를 실제로 사이징하는 것 — **블레이드당 원심력** — 이 빠져 있었다.

CF = m_blade · Ω² · r_cg 로 다시 재면:

| | 반경 | 회전수 | 블레이드 질량 | **CF/블레이드** |
|---|---|---|---|---|
| Blade 130 X (135mm 블레이드, 기체 전체 107g) | 0.163m | ~3500rpm | ~1.5g | **18N** |
| 450급 (325mm 블레이드, 기체 ~700g) | 0.355m | ~2500rpm | ~12g | **161N** |
| **우리 (기하 블레이드 질량 5.27g)** | 0.150m | **7003rpm** | 5.27g | **234N** |
| ~~우리 (모델의 현행 29.93g — 결함)~~ | 0.150m | 7003rpm | 29.93g | ~~1328N~~ |

**결론은 블레이드 질량 결함(STATUS 항목)에 달려 있다**:
- 현행 모델값 29.93g을 쓰면 CF가 1328N — 450급의 **8.3배**이고, 두 기성품이 우리 하중을
  감싸지 못하므로 **대응물이 없다**.
- 기하에서 계산한 5.27g을 쓰면 CF가 234N — 450급의 **1.45배**이고, 우리 반경이 0.42배라
  모멘트 암이 짧으므로 234N/0.15m 헤드는 161N/0.355m 헤드와 **동급이거나 가볍다.**
  → 150~180g은 다시 타당한 **상한**이고 우리 188g 예산 안이다.

그리고 기하 쪽이 맞다: APC 12×6E(R=0.152m)가 **허브 포함 2엽 전체 19~22g**이므로
블레이드 하나가 30g일 수 없다.

**따라서 §64.3의 "질량 장벽 해소"는 유효하되, 조건부다** — 블레이드 질량을 기하에서
계산하도록 고친 뒤에만 성립한다. 고치기 전 모델을 그대로 믿으면 반대 결론이 나온다.
**130X는 어느 쪽이든 대응물이 아니다**(우리 하중의 1/13, 반경만 같다).


## 65. §63을 철회한다 — 이 스케일에서 Viterna가 틀렸다. 측정이 그렇게 말한다 (2026-08-28)

§63은 우리 `+0.10` 실속후 모델을 Viterna–Corrigan과 나란히 놓고 **"우리 모델이 실속 후 양력을
1.08~1.5배 과대평가한다"**고 적었다. 그 문장은 **Viterna를 참값으로 가정**한 추론이었다.
가정을 검사하지 않았고, 검사해 보니 틀렸다.

### 65.1 같은 실측 데이터로 겨루게 한 결과
블레이드 모델의 나머지를 정박시키는 **바로 그 UIUC 정적(무풍) 스윕 6기**에, 각 프롭의 실측
코드·트위스트로, 40스테이션, 중간 rpm 점에서:

| 실속후 모델 | CT 평균오차 | **CT MAE** | CP MAE |
|---|---|---|---|
| **flat** (Cl을 cl_max에 고정, Cd +0.10) | −4.4% | **6.5%** | **14.9%** |
| viterna (Viterna–Corrigan) | −19.5% | **19.5%** | 32.0% |

**Viterna가 추력에서 세 배 나쁘다.** 재현: `validation/validate_post_stall.py`.

### 65.2 이유는 구현이 아니라 영역(regime)이다
이 프롭들은 정적 조건에서 **스팬의 47~100%가 실속**이다(우리 실속 판정 기준). 즉 실속후
가지가 답을 만든다. 그런데 **Viterna는 90°까지 도달하도록 만들어진 깊은 실속 · 평판 외삽**이다.
cl_max를 갓 넘은 영역에서 **층류박리버블을 가진 저Re 익형은 완만하게 실속하며 cl_max 근처를
훨씬 오래 유지한다.** Viterna는 15°에서 이미 0.87, 25°에서 0.78로 떨어뜨려 추력을 과소평가한다.

### 65.3 무엇이 바뀌나
- **`flat`이 기본값으로 남는다 — 이제는 출처가 없어서가 아니라 데이터가 골라서다.** 오랫동안
  "인용 없는 선택 상수"였던 것이 **실측 근거를 얻었다.**
- **`viterna`는 옵션으로 남긴다.** 진짜 큰 받음각에서는 그쪽이 옳은 형상이고, **비관 쪽 브래킷**으로
  쓸모가 있다.
- **§63의 "우리 모델이 낙관적"이라는 결론을 철회한다.** 따라서 그것에 기대어 적었던
  "Betz 추력 천장 −21%는 보수적이다"도 근거를 잃는다 — 그 −21%는 그냥 flat 모델의 값이고,
  방향을 말할 근거가 없다.
- 마찬가지로 STATUS의 "설계 블레이드가 45% 실속이라 헤드라인이 낙관적 모델 위에 서 있다"도
  **절반만 맞다**: 45% 실속은 사실이고 중요하지만, 그 위에 선 모델은 **이 스케일에서 실측에
  가장 잘 맞는 모델**이다.

### 65.4 남는 정직한 한계
`flat`의 CT MAE 6.5%는 좋지만 **CP MAE는 14.9%**로 여전히 크고 평균이 −12.8%다 —
동력을 계통적으로 과소예측한다. 즉 실속후 **항력** 쪽(`+0.10`)은 양력 쪽만큼 잘 맞지 않는다.
개선 여지는 거기에 있지 Viterna로 갈아타는 데 있지 않다.

**교훈**: 유명한 모델이 곧 맞는 모델은 아니다. 그리고 "출처 없음"이 "틀림"은 아니다 —
이 경우 출처 없던 쪽이 데이터를 이겼고, 그걸 확인하는 데 든 비용은 검증 스크립트 하나였다.
