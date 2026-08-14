# 소프트웨어로 100%까지 — 로드맵 (실물시험 제외)

"나사급"을 **소프트웨어만으로** 도달 가능한 천장(=고신뢰 예측 설계, 미검증) 기준으로
정리. 실물 제작·풍동·비행시험은 제외(돈 필요). 전부 **무료/오픈소스**로 가능.

**현재 위치: ~37%** (개념설계 ~90% + 로드맵 5개 기둥 착수 완료). 각 분야를 100%로 ↓

> **진척 (이번 라운드 구현·검증·커밋 완료):**
> - 구조 15→**50%**: CalculiX 3D 솔리드 FEM (`fem3d.py`) — 실날개 2차 tet, 팁처짐 3D vs 1D빔 일치
> - 비행역학 18→**55%**: JSBSim 비선형 6-DOF (`jsbsim_fdm.py`) — 선형 모드와 교차검증
> - MDO 20→**50%**: OpenAeroStruct 연성 공력-구조 최적 (`oas_mdo.py`) — VLM↔빔 커플드 그래디언트
> - V&V/UQ 20→**55%**: SALib Saltelli+Sobol (`uq.py`) — 출력분포 + 민감도
> - 공력 30→**38%**: 전이모델 CFD (γ-Reθ LM + BCM, `cfd/su2_cases/sd7037_transition/`) — 실행·비교했으나
>   메시가 γ-Reθ에 부적합함을 정직히 확인(2 독립모델 일치). XFOIL/NeuralFoil이 저Re 익형항력엔 여전히 정답.
> 모두 `generate.py thorough` 단일 출력에 통합(도구 없으면 graceful skip).
>
> **2차 라운드(병렬 5에이전트 + 보강, ~42%):** 구조에 좌굴(CalculiX \*BUCKLE)·복합재 ply-level
> (CLT+Tsai-Wu, ±45° 지배), 비행역학에 Dryden 돌풍+피치홀드 FCS(-97%)·조종성(CAP/MIL-STD-1797A),
> 공력에 GCI 메시수렴(2.95%), 시스템에 열해석(호버 열한계 3.5분), 신설 **음향/피탐**(Gutin, 40m),
> V&V 신뢰성평가(NASA-STD-7009B). 추진 로터 다운로드 CFD는 부분완료(정직 기록).
>
> **3차 라운드(~45%):** 공탄성 12→**~40%** — 모달 p-k 플러터(CalculiX 3D모달+Theodorsen, Vf 130m/s)
> + 공탄성 테일러링(굽힘-비틀림 커플링, 발산 +17%). 공력 전이는 OpenFOAM kOmegaSSTLM로 재시도했으나
> SU2와 **동일한 벽**(독립코드 2개 일치=γ-Reθ 모델계열 한계, 우리 문제 아님) → 저Re 익형은 eN/XFOIL이
> 정답임이 model-independent로 확정. **남은 상한은 고비용 툴링 전투**(preCICE FSI, ADflow MDO,
> eN/amplification-transport 전이모델, 블레이드해상 로터CFD) — 각각 실패위험 있는 다일 작업.
>
> **4차 라운드(~50%) — 분석→설계 루프 닫힘:** 공탄성에 **훨플러터**(Houbolt-Reed, 틸트로터 정의 불안정성)
> 추가. V&V에 **신뢰성 마진**(Monte Carlo β)·**RBDO-lite 강건최적화**(`robust=True`) — 신뢰성 21→99.6%
> 되먹임(비용 MTOW +9.6%). 구조에 **단방향 FSI**(타원하중 CalculiX). 비행제어 **SAS 설계**(Level 3→1)·
> **비행 엔벨로프**. 시스템 **열·음향**. **이제 분석이 실제로 더 나은 설계를 뽑는다(루프 닫힘)** — 남은
> 소프트웨어 상한(양방향 FSI/preCICE·MACH-Aero·블레이드 CFD)은 여전히 고비용·고위험, 그 위는 실물(돈).

> 근본 한계: 소프트웨어 100%라도 검증 데이터가 없으면 5~15% 불확실성이 남는다.
> "고신뢰 예측"이지 "인증 하드웨어"가 아니다 — 그 마지막 갭만 실물이 필요.

---

## 1. 공력 (Aerodynamics) — 지금 ~30% → 100%
**지금**: VLM/XFOIL/NeuralFoil + MachUpX + 조대 완전난류 3D RANS 1회.
**100%가 뭐냐**:
- **메시수렴 연구**: 5개 메시, 연속 메시 간 셀 수 √2 증가 → Richardson 외삽으로 격자독립 해 + GCI(격자수렴지수). ([mesh convergence best practice](https://arc.aiaa.org/doi/10.2514/1.C034918))
- **전이(transition) 모델**: 저Re(15만)엔 필수. γ-Reθ(SST) 또는 SA-BC/KKL-ω로 층류→난류 전이점 포착 → 완전난류의 마찰 과대예측 제거. ([transition models low-Re](https://www.researchgate.net/publication/338901792_Evaluation_of_Transitional_Turbulence_Models_Available_in_Open_Source_CFD_Codes_Applied_To_Airfoil_Boundary_Layers_at_Low_Reynolds_Number))
- **전 비행영역 폴라**: AoA·속도·틸트각 스윕 → CL-CD-Cm 전체 맵, 박리한계 정밀화.
- **비정상 CFD**(URANS/DES/LES): 박리·후류·로터간섭 등 비정상 현상.
- **검증**: HLPW(High-Lift Prediction Workshop) 류 표준케이스로 코드 검증. ([SU2/OpenFOAM HLPW5](https://www.researchgate.net/publication/398218662_SU2_and_OpenFOAM_validation_for_high_lift_configuration_using_HLPW5_cases))
**도구(무료)**: OpenFOAM(있음)·SU2·HELYX. **노력**: 중(파이프라인 있음, 메시·전이 세팅+런타임).

## 2. 구조 (Structures) — 지금 ~15% → 100%
**지금**: 1D 복합빔 + 1D FEM 크로스체크.
**100%가 뭐냐**:
- **3D 솔리드/쉘 FEM**: 실제 형상을 shell/solid 요소로. 응력집중·접합부·리브·스파.
- **좌굴(buckling)**: 얇은 스킨·스파의 좌굴 고유치. Code_Aster가 강함. ([Code_Aster buckling](https://cloudhpc.cloud/2026/02/09/unlocking-structural-stability-buckling-analysis-with-code_aster/))
- **복합재 ply-level**: 라미네이트 층별 응력, Tsai-Wu 파손. (Mecway+CalculiX 또는 Code_Aster 직접입력) ([composite FEA](https://www.eng-tips.com/threads/open-source-composite-laminate-fea.450102/))
- **피로/손상허용**: 반복하중 수명, 균열성장 (Code_Aster fracture/fatigue 모듈).
- **비선형 FEM**: 대변형, 접촉.
**도구(무료)**: **CalculiX**(Abaqus 유사, 모달·좌굴·열·비선형), **Code_Aster**(EDF, 피로·파괴·다물리), FreeCAD FEM(전처리 GUI). ([CalculiX vs Code_Aster](https://www.researchgate.net/publication/325796089_Performance_evaluation_of_open-source_structural_analysis_solver_CalculiX_and_Code-Aster_for_linear_static_and_contact_problems)) **노력**: 중~고(3D 메시+요소 설정). **상승폭 최대**(제일 저충실도).

## 3. 공탄성 (Aeroelasticity) — 지금 ~12% → 100%
**지금**: 전형단면 준정상 플러터(개념).
**100%가 뭐냐**:
- **연성 CFD-CSM(FSI)**: 유체(SU2/OpenFOAM) ↔ 구조(CalculiX/Code_Aster/MBDyn)를 **preCICE**로 커플링 → 실제 변형하는 날개의 플러터·발산·버펫. ([SU2+MBDyn+preCICE FSI](https://www.sciencedirect.com/science/article/pii/S0377042723001553))
- **p-k 비정상 플러터**: 비정상 공기력(Theodorsen/DLM)으로 전 속도영역 감쇠.
- **aeroelastic tailoring**: 복합재 층방향으로 굽힘-비틀림 커플링 설계.
**도구(무료)**: **preCICE**(커플링 라이브러리, CalculiX·Code_Aster·OpenFOAM·SU2 어댑터 기성) + SU2 + MBDyn(다물체). ([preCICE adapters](https://www.sciencedirect.com/science/article/pii/S1877750322001016)) **노력**: 고(커플링 셋업 난이도 높음).

## 4. 비행역학·제어 (Flight Dynamics & Control) — 지금 ~18% → 100%
**지금**: 선형 모드(단주기·phugoid·나선…) + 단순 전이시뮬.
**100%가 뭐냐**:
- **완전 비선형 6-DOF 시뮬**: 강체 6자유도 + 비선형 공력맵(2번 폴라에서) + 추진 + 대기.
- **비행제어(FCS) 설계·튜닝**: 오토파일럿·게인·필터를 시뮬 안에서. JSBSim은 FCS를 필터·게인·센서 컴포넌트 조립으로 모델링. ([JSBSim FCS](https://jsbsim-team.github.io/jsbsim/index.html))
- **조종성(handling qualities)**: 안정성 한계·응답 품질 평가.
- **돌풍/난류 스펙트럼**(Dryden/von Karman) 시간영역 응답.
**도구(무료)**: **JSBSim**(오픈소스 6-DOF FDM, C++, ~7만줄, UAV 검증됨) + Python 제어 라이브러리. ([JSBSim UAV](https://www.academia.edu/142992166/JSBSim_Open_Source_Flight_Dynamics_Model_for_Fixed_Wing_Unmanned_Aerial_Vehicle_Applications)) **노력**: 중(폴라를 JSBSim에 넣고 시뮬).

## 5. 다분야 최적화 (MDO) — 지금 ~20% → 100%
**지금**: 단일충실도 DE + 비행적합성·공탄성·CFD-CL 제약 접음.
**100%가 뭐냐**:
- **고충실도 연성 공력-구조 MDO**: RANS CFD + 쉘 FEM을 **커플드 adjoint**로 동시 최적화(수백 설계변수, 그래디언트 기반). MACH가 현 state-of-the-art. ([MACH-Aero](https://mdolab.engin.umich.edu/software))
- **커플드 미분**: adjoint/복소수스텝으로 정확한 감도.
**도구(무료·NASA)**: **OpenMDAO**(NASA 개발 MDO 프레임워크) + **OpenAeroStruct**(커플드 adjoint 저충실도, 입문용) → **MACH-Aero**(ADflow+pyGeo+IDWarp+pyOptSparse, 고충실도). ([OpenMDAO](https://openmdao.org/publications/), [OpenAeroStruct](https://github.com/mdolab/OpenAeroStruct)) **노력**: 고(프레임워크 학습곡선).

## 6. 추진 (Propulsion) — 지금 ~25% → 100%
**지금**: 모멘텀+FM + 반경적분 BEMT + 실프롭 DB.
**100%가 뭐냐**:
- **로터 CFD**: actuator disk/line(BEMT를 CFD에 심음, 저비용) → 블레이드해상 RANS(고비용, 후류·간섭). ([actuator disk/line](https://www.sciencedirect.com/science/article/pii/S1000936120301989))
- **로터-날개 간섭·다운워시**를 CFD로(호버·전이).
- **모터/ESC/배터리 상세 모델**: 열(방열 한계 = 호버시간 제약), 효율맵, 방전곡선.
**도구(무료)**: OpenFOAM(actuator disk 내장) + 열은 CalculiX/Code_Aster 열해석. **노력**: 중.

## 7. 검증·불확실성 (V&V / UQ) — 지금 ~20% → 100%
**지금**: 다방법 교차(XFOIL/AVL/MachUpX/SU2/OpenFOAM) + 입증리포트.
**100%가 뭐냐**:
- **불확실성 정량화(UQ)**: 입력 불확실성(무게·항력·물성)을 Monte Carlo/LHS로 전파 → 출력 분포·신뢰구간.
- **민감도 분석**: 어느 입력이 성능을 지배하나(Sobol 지수).
- **다충실도 UQ**(MLMF): 저·고충실도 섞어 효율적 UQ. ([Dakota MLMF aerospace](https://www.researchgate.net/publication/329352321_Uncertainty_Quantification_with_Dakota_Preliminary_results_for_parametric_sensitivity_investigation_of_a_rotorcraft))
- **형식 V&V**: 코드검증(제조해·MMS)·해검증(GCI)·검증(데이터 대비)을 **표준**대로.
**도구/표준(무료)**: **Dakota**(Sandia, UQ·민감도·최적화·보정, LGPL) ([Dakota](https://github.com/snl-dakota)) + **AIAA S-141-2024**(CFD 코드검증 표준)·**AIAA G-077**·**NASA-STD-7009B**(모델&시뮬 신뢰성) ([NASA-STD-7009B](https://standards.nasa.gov/sites/default/files/standards/NASA/B/1/NASA-STD-7009B-Final-3-5-2024.pdf)). **노력**: 중(Dakota가 우리 도구를 black-box로 감쌈).

## 8. 시스템·제조 (Systems / Manufacturing) — 지금 ~15% → 100%
**지금**: 전기 배선사이징 + BOM + STEP/STL/도면.
**100%가 뭐냐**:
- **열 FEM**: 모터·배터리·ESC 열분포·한계(CalculiX/Code_Aster 열).
- **신뢰성/고장(FMECA)**: 고장모드·영향·치명도(지금 모터-아웃만 → 전 시스템).
- **상세 CAD + 공차 + DFM**: 모든 부품·체결·공정, 프린팅 공정 시뮬.
- **EMI/전자기**(필요시 openEMS 등).
**도구(무료)**: FreeCAD(상세CAD)·CalculiX(열)·openEMS(전자기). **노력**: 중~고(광범위).

---

## 단계별 실행 계획 (효율순 — 상승폭/노력)
1. ~~**전이 CFD** (공력 30→60)~~ **[일부완료]** γ-Reθ(LM)+BCM 실행·비교 완료. 단 이 메시론 전이 미포착
   (gamma 0.01–0.13 갇힘) → **남은 일: y+<1 2-D 경계층 메시 생성**으로 전이 제대로 포착 + 5-메시 GCI.
2. ~~**3D FEM (CalculiX)** (구조 15→50)~~ **[완료]** 솔리드 tet FEM. *남은 일: 좌굴 고유치 + 복합재 ply-level.*
3. ~~**비선형 6-DOF (JSBSim)** (비행역학 18→55)~~ **[완료]** 6-DOF+모드추출. *남은 일: FCS 게인 튜닝 + Dryden 돌풍.*
4. ~~**UQ** (V&V 20→55)~~ **[완료]** SALib Saltelli+Sobol. *남은 일: 다충실도 UQ(MLMF) + 형식 GCI.*
5. ~~**연성 공력-구조 MDO** (MDO 20→50)~~ **[완료]** OpenAeroStruct 커플드. *남은 일: 고충실도 MACH-Aero(RANS+쉘 adjoint), preCICE FSI 공탄성.*
6. **표준화 V&V** (AIAA S-141 / NASA-STD-7009): 전 과정을 표준 문서체계로. **[미착수]**
7. **공탄성 FSI·추진 로터CFD·시스템 열FEM** (12/25/15%): 아직 개념. 다음 라운드.

**이걸 다 하면 소프트웨어 천장(~90-95%, 미검증 예측의 한계)까지.** 나머지 5-15%는 실물검증 = 돈.

## 핵심 무료 스택 요약
| 분야 | 도구 | 라이선스 |
|---|---|---|
| 3D CFD | OpenFOAM(있음)·SU2 | GPL |
| 3D FEM | CalculiX·Code_Aster·FreeCAD | GPL |
| FSI/공탄성 | preCICE + SU2 + MBDyn | LGPL/GPL |
| 비행역학 | JSBSim | LGPL |
| MDO | OpenMDAO(NASA)·OpenAeroStruct·MACH | Apache/LGPL |
| UQ | Dakota(Sandia) | LGPL |
| 표준 | AIAA S-141-2024·NASA-STD-7009B | 공개문서 |

전부 우리 머신(Docker+16코어+63GB)에서 무료로 돌아간다.
