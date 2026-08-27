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
