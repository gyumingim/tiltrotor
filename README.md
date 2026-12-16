# tiltrotor

서로 다른 두 설계 프로젝트가 한 저장소에 있다.

| 폴더 | 무엇 | 먼저 읽을 문서 |
|---|---|---|
| [`tiltrotor/`](tiltrotor/) | **틸트로터 개념설계 도구.** 미션(적재·속도·체공)을 넣으면 날개 형상과 기체 크기를 찾고 STEP/STL·도면·BOM·ArduPilot 파라미터를 만든다 | [tiltrotor/README.md](tiltrotor/README.md) → [tiltrotor/STATUS.md](tiltrotor/STATUS.md) |
| [`car/`](car/) | **DIY 전기 마이크로카 설계 도구.** 모터 토크 같은 입력에서 구동계·프레임·조향·배터리를 계산하고 3D(STEP)를 만든다 | [car/HANDOFF.md](car/HANDOFF.md) |

둘 다 계산·해석 단계다. **실물로 검증하지 않았다.**

## 설치 (공통)

개발 환경은 Windows 11 + Python 3.13. `requirements.txt` 는 루트에 하나만 있다.

```bash
git clone https://github.com/gyumingim/tiltrotor.git
cd tiltrotor
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt     # Linux/macOS 는 .venv/bin/python
```

한국어 Windows 콘솔(cp949)에서는 유니코드 출력 때문에 죽을 수 있다. 먼저 `PYTHONIOENCODING=utf-8` 을 설정한다.

선택 도구 (없으면 해당 단계만 건너뜀):

- XFOIL/AVL 실행 파일: `tiltrotor/` 에서 `python tools/download_solvers.py`
- 3D FEM: Docker 이미지 `calculix/ccx`
- CFD: SU2, OpenFOAM (`tiltrotor/cfd/`)

## 실행: 틸트로터

```bash
cd tiltrotor
../.venv/Scripts/python.exe generate.py fast        # fast | normal | thorough
../.venv/Scripts/python.exe -m streamlit run app/dashboard.py
```

- `generate.py` 결과는 `tiltrotor/outputs/` 에 생긴다 (git 에는 없음): `tiltrotor.step/.stl`, `design_full.pdf`, `BOM.csv`, `ardupilot.param`, `SUMMARY.txt`, `viewer.html`.
- `thorough` 는 플러터·FEM·열·음향 같은 고충실도 검사까지 돈다.
- 검사: `tiltrotor/tests/test_*.py`

## 실행: 전기 마이크로카

저장소 루트에서 실행한다.

```bash
PY=.venv/Scripts/python.exe
$PY car/src/ev/pdg/gate.py                   # 설계 그래프 검사 (약 1 초)
$PY car/tests/test_ev.py                     # 단위·공식
$PY car/tests/test_geom3d.py                 # 3D 기하 (약 5 분)
$PY car/src/ev/validation.py --strict        # 요구사항 검사
$PY car/src/ev/assembly.py                   # 차량 간섭
$PY car/src/ev/regen.py --fast               # 산출물 전체 다시 만들기
```

## 구조

```
tiltrotor/
  generate.py            한 번에 산출
  app/dashboard.py       웹 화면 (Streamlit)
  src/tiltrotor/         물리 모델 (공력·추진·무게·미션·최적화·구조·공탄성)
  cfd/                   SU2 / OpenFOAM 케이스와 결과 정리
  validation/            실제 데이터와 대조
  docs/                  로드맵·검증·조사 문서
car/
  src/ev/                차량 계산 + 3D 생성 모듈
  src/ev/pdg/            설계 값 의존 그래프와 검사 게이트
  research/              근거 조사
  outputs/               산출물
  BOM.md PRINT_PLAN.md ASSEMBLY.md SPEC_SHEET.md
HARNESS.md               작업 규칙 (정직성·검증)
```

## 현재 상태와 이어서 할 일

**틸트로터**: 개념설계 도구는 동작한다. 공력은 XFOIL 대비 오차가 작지만, **무게·전력 절대값은 크게 나오는 경향**이 있어 실측 무게로 보정해야 한다. 남은 일은 [tiltrotor/docs/ROADMAP_TO_SOFTWARE_100.md](tiltrotor/docs/ROADMAP_TO_SOFTWARE_100.md) 와 [HARDWARE_TEST_PLAN.md](tiltrotor/docs/HARDWARE_TEST_PLAN.md).

**전기 마이크로카** (2026-08-07 기준, 자세한 내용은 HANDOFF):

1. `fea_frame.py`, `fea_frame_full.py` 의 항복강도를 145 → 110 MPa 로 바꿨는데 **FEA 를 다시 돌리지 않았고 110 의 출처도 확인되지 않았다.** 여기부터 끝내야 한다.
2. 총질량 213.4 kg 으로 목표 150 kg 을 못 맞췄다.
3. 정해야 할 값 3개: 외부 트러스 하중 등급, 배터리 팩 수(1팩 18 km / 2팩 35 km), 조향각과 회전반경.

> 프린트한 기어·차동·반축은 연속 도로 주행에 맞지 않는다. 사람을 태우기 전에 반드시 실물 하중 시험을 할 것.
