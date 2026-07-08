# 유사 프로젝트 조사 — "다른 사람들은 어떻게 하나?"

질문: 완벽한 외형에 CFD가 몇 달씩 걸린다면, 남들은 어떻게 하나?
답(결론 먼저): **거의 아무도 개념설계에 전기체 CFD 최적화를 안 쓴다.**
표준은 **저충실도(VLM+XFOIL+BEMT+빔이론)로 설계·최적화 → CFD는 소수 검증**.
당신 도구(AeroSandbox VLM+NeuralFoil + differential_evolution + 빔 구조)는 **이 주류 방법 그대로**다.

---

## 1. 당신과 거의 동일한 프로젝트 (핵심)

### ⭐ Tsmorz/UAV-Code — 사실상 판박이
- **틸트로터 드론, 25kg 미만, 45m/s 이하** 예비설계 최적화 (당신 조건과 동일)
- 순수 파이썬. **CFD/VLM/XFOIL 안 씀** — 경험식 + 운동량이론 + 사전계산 에어포일 데이터
- 구조: **오일러 굽힘 빔 이론**(당신 `structures.py`와 동일 접근), FAA 하중한계 검사
- 최적화: 스팬·날개면적·스파치수 탐색으로 **체공시간 최대화**, 2D 실현영역 플롯 출력
- (실제 소스 확인함) → 링크: https://github.com/Tsmorz/UAV-Code

### VahanaOpenSource/vtol_sizing (HYDRA)
- **에어버스 A³ Vahana** eVTOL 프로젝트가 오픈소스화한 **VTOL 개념설계 사이징** 툴
- Python + Fortran, "Hybrid Design and Rotorcraft Analysis". 대기업도 개념단계는 저충실도 사이징
- https://github.com/VahanaOpenSource/vtol_sizing

### SizingLab/FAST-UAV
- **다분야 최적 드론 설계** 오픈소스 프레임워크 (OpenMDAO/FAST-OAD 기반)
- 고정익·멀티콥터·**VTOL** 구성 전환 지원, 사이징 최적화
- https://github.com/SizingLab/FAST-UAV

### 취미/메이커 계열
- **StephenCarlson/MiniHawk-VTOL** — 3D 프린팅 트라이콥터+고정익 하이브리드 (당신의 PLA 프린팅 각도와 유사)
- **GeneralVader/Tilt_Rotor_VTOL_UAV** — 틸트로터 SolidWorks 모델
- **byu-magicc/vtolsim** — 틸트로터 eVTOL 비행 시뮬레이터(동역학, Beard&McLain 교재 기반)
- GitHub `vtol`·`evtol` 토픽에 다수 존재

---

## 2. 저충실도 설계·최적화 프레임워크 (남들이 쓰는 엔진)

| 도구 | 방법 | 특징 | 링크 |
|---|---|---|---|
| **OpenAeroStruct** (U. Michigan MDO Lab) | **VLM + 3D 빔 FEM** 연성 | "랩탑에서 날개를 **수 분**에 최적화" — 당신 접근과 동일 철학 | github.com/mdolab/OpenAeroStruct |
| **AeroSandbox** (MIT) | VLM+NeuralFoil, 자동미분 | **당신이 쓰는 엔진** | github.com/peterdsharpe/AeroSandbox |
| **SUAVE** (Stanford) | 다중충실도 개념설계 MDO | UAV·비재래식·대체동력 | suave.stanford.edu |
| **Aviary** (NASA) | OpenMDAO 기반 MDAO | 항공기 다분야 최적화 | ntrs.nasa.gov |
| **OpenVSP + VSPAERO** (NASA) | 파라메트릭 형상 + 패널/VLM | 형상↔해석 연동 | openvsp.org |

**공통점**: 전부 **포텐셜류(VLM/패널) + 경험식 + 빔 구조**. CFD는 루프에 안 넣음.
(출처: [OpenAeroStruct README](https://github.com/mdolab/OpenAeroStruct), [저충실 날개 aerostructural 최적화](https://www.researchgate.net/publication/327654423))

---

## 3. 로터/프로펠러는 이렇게 (CFD 대신 BEMT)

- **BEMT(블레이드 요소 운동량 이론)**: 프로프로터 사이징 표준. 블레이드 테이퍼·비틀림·반경·팁속도를
  호버/전진비행에서 해석 — **CFD 없이**. 틸트로터 논문들이 이걸로 함
- eVTOL 프로펠러: **점성보정 이산와류법(viscous DVM)** 등 중간충실도
(출처: [Hybrid VTOL 설계 방법론](https://medcraveonline.com/AAOAJ/AAOAJ-02-00047.pdf),
[VTOL 틸트로터/틸트윙 리뷰, Wiley 2022](https://onlinelibrary.wiley.com/doi/10.1155/2022/1803638))

---

## 4. 산업계(eVTOL)도 마찬가지 — "저충실 설계 + 대체모델 + 선택적 CFD"

- **최신 eVTOL 설계 전략**: OpenVSP 파라메트릭 모델 + **Kriging 대체모델(surrogate) + 개량 차분진화(DE)** 최적화
  + SUAVE 프로펠러 역설계 → **당신의 differential_evolution 방식과 동일 계열**
- CFD는 "초기 설계를 이끌기엔 너무 무겁다"고 명시 → **정제·검증 단계에만**
- Joby 등은 자체 CFD 보유하나 개념단계 아닌 **정밀화**에 사용
(출처: [eVTOL 파라메트릭 설계·최적화 전략, Frontiers 2025](https://www.frontierspartnerships.org/journals/aerospace-research-communications/articles/10.3389/arc.2025.14986/full))

---

## 5. 취미/대학팀(DBF 등) 워크플로우 — XFLR5 중심

가장 흔한 실전 파이프라인:
1. **제약 다이어그램**으로 날개하중·추력하중·AR 결정
2. **XFLR5**(=XFOIL 2D + VLM/패널 3D)로 에어포일 선정·양항비·**CG/안정성**
3. 부품별 무게 합산으로 중량 추정
4. 제작 후 **풍동시험/비행시험**으로 검증 (저Re UAV는 풍동모델이 유효)
- XFLR5는 "저Re UAV 설계의 가장 핵심 계산기"로 불림
(출처: [XFLR5 UAV 예비설계·안정성](https://www.researchgate.net/publication/376858102),
[QuadPlane 풍동시험, arXiv 2301.12316](https://arxiv.org/pdf/2301.12316))

---

## 6. 학술 사례 (당신 프로젝트와 직접 비교)

- **"Low Fidelity VTOL UAV Design Optimization using an Open Source Framework"**
  (arXiv 2101.05672) — **당신 프로젝트와 거의 동일 목표**: 전동 VTOL+고정익 전환기를
  전부 오픈소스로 개념설계 최적화. OpenVSP 통합 ([논문](https://arxiv.org/pdf/2101.05672))
- **METU 석사논문**: VTOL 틸트윙 설계·해석 ([PDF](https://etd.lib.metu.edu.tr/upload/12625557/index.pdf))
- **변피치 쿼드로터 바이플레인 VTOL** 체계적 설계·비행시험 방법론 (arXiv 1801.02938)
- **CFD 자동화**를 원하면: "Automated Framework for Streamlined CFD-Based Design and
  Optimization of Fixed-Wing UAV Wings" (MDPI Algorithms 2025) — 다만 **날개 한정·자동화된 CFD**,
  전기체 필렛 최적화가 아님 ([논문](https://www.mdpi.com/1999-4893/18/4/186))

---

## 7. 공통 방법론 — 4계층 (모두가 이 순서로 함)

```
① 설계·최적화   : 저충실도 (VLM + XFOIL/BEMT + 빔 FEM + 경험식)   ← 랩탑 수분~수초
② 최적화 가속   : 대체모델(Kriging/ML=NeuralFoil) + DE/adjoint
③ 검증(선택)    : CFD를 확정 형상에 소수 회 (전체 최적화 아님)
④ 최종 진실     : 풍동 + 비행시험
```

**핵심**: ①②가 설계의 90%를 결정. CFD(③)는 "이미 정한 형상 확인" 용도. **필렛 CFD 최적화(전기체)는
개념설계 단계에서 아무도 안 함** — 대기업도 정밀화 단계·HPC에서만.

---

## 8. 당신 프로젝트의 위치 (검증됨)

| 남들이 쓰는 것 | 당신 도구 |
|---|---|
| VLM (OpenAeroStruct, XFLR5) | ✅ AeroSandbox VLM |
| 2D 점성 (XFOIL) | ✅ NeuralFoil + 실제 XFOIL 검증 |
| 전역 최적화 (DE/Kriging) | ✅ differential_evolution |
| 빔 구조 (Tsmorz, OpenAeroStruct) | ✅ structures.py 빔모델 |
| 안정성/CG (XFLR5) | ✅ 꼬리 사이징 + AVL 정적여유 |
| 3D 모델·프린팅 | ✅ build123d STEP/STL |
| 선택적 CFD 검증 | ⚠️ XFOIL/AVL까지 (RANS는 스코프 밖) |

**결론**: 당신은 이미 **업계·학계·취미계 표준 방법 그대로** 하고 있다. "몇 달 CFD"는
남들도 안 하는 길이고, 당신 도구가 채택한 저충실도+검증 접근이 **정답에 해당**한다.
CFD가 정말 필요한 순간(정밀화·특정 간섭 문제)에만 클라우드/HPC로 소수 회 돌리면 된다.
