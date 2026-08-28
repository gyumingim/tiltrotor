# 🚁 Tiltrotor Designer

틸트로터 **개념설계 자동화 도구**. 틸트 구성·날개 개수·미션·목표 우선순위를 입력하면
최적 날개 형상과 기체 크기를 찾고, **3D 솔리드(STEP/STL)·치수 도면·구조/안정성·BOM·ArduPilot 파라미터**까지
한 번에 뽑아줍니다.

공력은 [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) VLM + NeuralFoil(= XFOIL 대체),
고충실도 검증은 실제 XFOIL·AVL 바이너리를 사용합니다.

---

## 설치

```bash
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt   # Windows
# (선택) 고충실도 검증용 XFOIL/AVL 바이너리:
.venv/Scripts/python.exe tools/download_solvers.py
```

## 실행

### ① 원커맨드 산출 (웹 불필요, 권장)
```bash
.venv/Scripts/python.exe generate.py [fast|normal|thorough]
```
최적화부터 산출물까지 `outputs/`에 한 번에 생성 — 트리거 클릭 불필요:
`tiltrotor.step` · `tiltrotor.stl` · `design_full.pdf` · `part_drawings.pdf` · `BOM.csv` ·
`ardupilot.param` · **`substantiation.pdf`**(요구컴플라이언스+MS표+검증상태 V&V, GO/NO-GO) ·
`analysis_report.pdf`(전이·돌풍 차트) · `SUMMARY.txt`(전 분석 요약) ·
`viewer.html`(오프라인 3D 뷰어) · `pareto.csv`(thorough).
더블클릭 → `outputs/viewer.html`이 브라우저에서 3D로 열립니다(회전/줌/이동, 완전 오프라인).

### ② 웹 대시보드 (대화형)
```bash
.venv/Scripts/python.exe -m streamlit run app/dashboard.py
```
브라우저에서 조건 입력 → **🚀 최적화 실행** → 결과·도면·다운로드.

---

## 기능

| 영역 | 내용 |
|---|---|
| **최적화** | differential_evolution로 스팬·AR·테이퍼·후퇴·비틀림·로터·에어포일 탐색 (다목적 가중합) + **비행적합성 페널티**(구조SF·CG·호버여유·전류·천이 코리도)를 목적함수에 접어 최적=비행가능 |
| **다목적** | **파레토 프론트**(pareto.py) — 호버전력·순항전력·MTOW 비지배집합, 각 점이 비행가능 설계 |
| **미션** | 호버·**천이(transition)**·순항·**상승**·배터리 예비 전 구간 |
| **천이(정밀)** | **비선형 전이 시뮬**(simulate_transition) — 틸트각 vs 시간 궤적 적분(가속 지령→틸트/추력 물리유도), 전이시간·에너지·추력한계 |
| **사이징** | **제약 다이어그램**(W/S vs P/W) — 설계 출발점 |
| **공력** | VLM + NeuralFoil(항력마진 보정), 항력 극선 |
| **에어포일 형상opt** | **adjoint**(CasADi 역모드)+NeuralFoil로 Kulfan(CST) 형상을 설계 CL·Re서 CD 최소화(크로스체크) |
| **추진** | 모멘텀+FM 호버, **반경적분 BEMT**(bemt.py: Prandtl 팁손실, 이상 Betz vs 선형 블레이드, 실프롭 DB) |
| **3D 공력 V&V** | **MachUpX 비선형 양력선**(machupx_analysis.py)으로 VLM과 날개 L/D 브래킷 — 2번째 독립 3D 방법 |
| **실측 CFD** | **SU2 RANS 로컬 구동**(cfd/): 2D 에어포일(NACA0012 <1% 검증)·축대칭 동체. 3D는 SimScale 경로(oml.stl 준비). drag_margin 캘리브레이션 |
| **구조** | 스파 빔모델(굽힘·**비틀림**·안전율·처짐) + **FEM 크로스체크**(fem.py) + **하중케이스 MS표**(loadcases.py: +3.5g·돌풍·-1.5g 극한여유) |
| **공탄성** | **발산속도·플러터**(전형단면 p-법)·**고유진동수**(aeroelasticity.py) — 군용 필수, FAR23.629 클리어 |
| **돌풍** | **Pratt 이산돌풍**(FAR-23)+**1-cosine 시간응답**(gust.py) — 하중배수·견디는 최대돌풍 |
| **고장/이중화** | **단일 모터-아웃 생존성**(failure_modes.py: 호버 N-1·OEI 순항·복구경로) |
| **안정성** | 꼬리 자동 사이징(목표 정적여유) + **동적 안정성**(AVL: 피치/요/롤/나선/phugoid) |
| **전기** | **배선 사이징**(electrical.py: 전류→AWG·커넥터·ESC·퓨즈) |
| **배치** | 동체·붐·로터·꼬리 위치(패키징·CG 규칙) |
| **3D/도면** | build123d 솔리드 → **STEP/STL** + **오프라인 3D 뷰어**(viewer.html), 4시트 치수 PDF(날개·GA·3면도·구조/BOM) |
| **BOM** | 부품표 + 모터 **KV/프롭** 매칭 |
| **실기 연결** | **ArduPilot .param** 스타터 파일 |
| **검증/CFD** | 실제 XFOIL·AVL 고충실도 재검증 + **CFD 브리지**(cfd.py: STL로 SimScale/OpenFOAM 실행 레시피 + drag_margin 캘리브레이션) |

## 구조

```
generate.py          원커맨드 산출 (웹 불필요) → outputs/
build_viewer.py      STL → 오프라인 WebGL2 3D 뷰어(viewer.html)
src/tiltrotor/
  config, geometry, aero, propulsion, weights   # 물리 모델
  mission          호버·천이·순항·상승·예비 통합 평가
  sizing           제약 다이어그램
  layout           배치(동체·붐·로터·꼬리·CG)
  structures       빔모델(굽힘·비틀림)
  fem              FEM 크로스체크(테이퍼 EI Euler-Bernoulli)
  optimize         differential_evolution (+비행적합성 페널티)
  optimize_adjoint 순항항력 adjoint 크로스체크
  optimize_airfoil 에어포일 형상 최적화(Kulfan+NeuralFoil, adjoint)
  pareto           다목적 파레토 프론트
  flight           비행적합성(호버·전류·조종면·전이코리도·비선형 전이시뮬)
  flightdynamics   6-DOF 관성텐서 + 비행모드
  bemt             반경적분 BEMT + 실프롭 DB
  gust             돌풍 응답(Pratt + 1-cosine 시간응답)
  aeroelasticity   발산·플러터·고유진동 (군용 공탄성 클리어)
  loadcases        하중케이스 엔벨로프 + 극한 안전여유(MS) 표
  failure_modes    단일 모터-아웃 생존성 (호버 N-1·OEI)
  electrical       배선 사이징(전류→AWG·커넥터·ESC·퓨즈)
  machupx_analysis MachUpX 비선형 양력선 3D 크로스체크
  substantiation   V&V 설계입증 리포트(요구·MS·검증상태 → GO/NO-GO)
  cfd              CFD 브리지(레시피 + drag_margin 캘리브레이션)
  solid            build123d 3D 솔리드 → STEP/STL
  export           치수 PDF(4시트)
  bom              부품표 + 모터/프롭 매칭
  ardupilot        ArduPilot 파라미터
  verify           실제 XFOIL/AVL 재검증 + 동적 안정성
cfd/                 SU2 실측 RANS 로컬 구동(메시생성·러너·결과)
app/dashboard.py     Streamlit 웹 UI
validation/          실제 데이터 대조 (validate.py)
docs/                로드맵·CFD 조사·유사프로젝트·개선점·검증
tests/test_smoke.py  코어 회귀 테스트 + 분야별 test_*.py 24종
```

---

## 신뢰 범위 (중요 — [docs/VALIDATION.md](docs/VALIDATION.md))

검증 결과 기준으로:

- ✅ **공력**: 실제 XFOIL 대비 **<3%**, 박막이론과 CLα 0.5% 일치 — **신뢰 가능**
- ✅ **3D L/D**: 발표 CFD 대비 ~9% — 양호
- ✅ **안정성**: 실제 AVL 기반
- ⚠️ **무게·전력 절대값**: **보수적(과대) 경향** (개념설계 전형). 실제 기체 무게를 재서
  사이드바 **무게 보정계수**로 맞추면 정확도가 크게 올라갑니다.

**상대 비교·트렌드·형상·안정성은 믿고**, 무게·항속 절대값은 보수적으로 해석하세요.

## 범위 밖 (설계 판단)

- **필렛/접합부 공력 최적화** = 3D RANS CFD → STL로 SimScale/OpenFOAM 실행 레시피 제공(`cfd/README.md`),
  결과를 `cfd.calibrate_drag_margin`으로 되먹여 앵커링. 필렛 자체 형상opt는 여전히 3D CFD 영역
- **구조 3D FEM** = 빔모델 + 1D FEM 크로스체크(`fem.py`) + **CalculiX 3D 솔리드 FEM(`fem3d.py`, Docker)**
- **향후 과제**: 고충실도 MACH-Aero(RANS+쉘 adjoint)·preCICE FSI 공탄성, 좌굴/복합재 FEM, 표준화 V&V

## 고충실도 검증 계층 (`generate.py thorough [robust]`, 도구 있으면 자동 실행)

개념설계를 넘어 소프트웨어 천장(고신뢰 예측, 미검증)으로 끌어올리는 다분야 고충실도 —
전부 무료/오픈소스, 도구 없으면 graceful skip. `robust`를 붙이면 RBDO 강건설계를 산출.

| 분야 | 모듈 | 방법 / 검증 |
|---|---|---|
| **공력** | `cfd/openfoam`, `cfd/su2_cases` | 3D RANS(OpenFOAM) 전기체 폴라 — 분리한계 CL 0.75 검증; 전이 CFD(SU2/OpenFOAM γ-Reθ, model-family 한계 규명); GCI 격자수렴 2.95% |
| **구조** | `fem3d.py`·`fem_shell.py`·`composite.py` | CalculiX 3D FEM(솔리드+얇은벽 쉘, 쉘=1.83배 유연)·좌굴·복합재 ply(CLT+Tsai-Wu) |
| **공탄성** | `flutter_modal.py`·`whirl_assessment.py`·`whirl_delta3.py` | 모달 p-k 플러터·테일러링·**프롭로터 훨플러터**(블레이드 실ν+δ₃, 틸트로터 정의 불안정성) |
| **비행역학·제어** | `jsbsim_fdm.py`·`handling_qualities.py`·`control_schedule.py` | 6-DOF(JSBSim)·돌풍+FCS·조종성(MIL-STD-1797)·게인스케줄 SAS(전엔벨로프 Level 1) |
| **MDO** | `oas_mdo.py`·`optimize.py robust` | 연성 공력-구조(OpenAeroStruct)·RBDO 강건최적. **신뢰성 수치는 2026-08-29에 정정됐다** — 여기 적혀 있던 '21→99.6%'는 제약 집합이 자라기 전(V-n 영역·순항 CL 분리·7 kg 규제 상한이 모두 빠져 있던 때)의 값이다. 현재 실측은 결정론 설계 P_sys 0.021~0.055, 강건 설계 0.27~0.64이고 **지배 제약은 V-n 영역**이다. 최신 숫자와 그 표본오차는 `STATUS.md`와 `docs/VV_CREDIBILITY.md` |
| **추진·블레이드** | `bemt.py`·`blade_structure.py`·`cfd/openfoam/rotor` | BEMT·블레이드 동역학(flap/lag/torsion·CF장력)·로터 다운로드 CFD |
| **V&V/UQ** | `uq.py`·`reliability.py`·`dossier.py` | Sobol UQ·신뢰성 β·NASA-STD-7009B 신뢰성척도·9페이지 설계 dossier |
| **작동·안전·시스템** | `conversion_corridor.py`·`survivability.py`·`thermal.py`·`acoustics.py`·`flight_envelope.py` | 전환 코리도·파워손실 생존성·열해석·음향/피탐·V-n 엔벨로프·페이로드-항속 |

상세 로드맵·진척: `docs/ROADMAP_TO_SOFTWARE_100.md`, `STATUS.md`. V&V 신뢰성: `docs/VV_CREDIBILITY.md`. **실기 검증(XV-15/V-22 문헌값 대조, 호버FM 2-3%·훨플러터 방법 검증)**: `docs/VALIDATION_XV15.md`.

## 테스트

```bash
.venv/Scripts/python.exe tests/test_smoke.py     # 코어 (Docker/도구 없는 고충실도는 skip)
# 분야별: tests/test_*.py 24종 (composite·whirl·flutter·corridor·survivability 등)
.venv/Scripts/python.exe validation/validate.py  # 실데이터 대조
```
