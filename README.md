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

```bash
.venv/Scripts/python.exe -m streamlit run app/dashboard.py
```
브라우저에서 조건 입력 → **🚀 최적화 실행** → 결과·도면·다운로드.

---

## 기능

| 영역 | 내용 |
|---|---|
| **최적화** | differential_evolution로 스팬·AR·테이퍼·후퇴·비틀림·로터·에어포일 탐색 (다목적 가중합) |
| **미션** | 호버·**천이(transition)**·순항·**상승**·배터리 예비 전 구간 |
| **사이징** | **제약 다이어그램**(W/S vs P/W) — 설계 출발점 |
| **공력** | VLM + NeuralFoil(항력마진 보정), 항력 극선 |
| **추진** | **BEMT** 기반 Figure of Merit, 호버/순항 전력 |
| **구조** | 스파 빔모델 — 굽힘·**비틀림**·안전율·처짐 |
| **안정성** | 꼬리 자동 사이징(목표 정적여유) + **동적 안정성**(AVL: 피치/요/롤/나선/phugoid) |
| **배치** | 동체·붐·로터·꼬리 위치(패키징·CG 규칙) |
| **3D/도면** | build123d 솔리드 → **STEP/STL**, 4시트 치수 PDF(날개·GA·3면도·구조/BOM) |
| **BOM** | 부품표 + 모터 **KV/프롭** 매칭 |
| **실기 연결** | **ArduPilot .param** 스타터 파일 |
| **검증** | 실제 XFOIL·AVL 고충실도 재검증 |

## 구조

```
src/tiltrotor/
  config, geometry, aero, propulsion, weights   # 물리 모델
  mission        호버·천이·순항·상승·예비 통합 평가
  sizing         제약 다이어그램
  layout         배치(동체·붐·로터·꼬리·CG)
  structures     빔모델(굽힘·비틀림)
  optimize       differential_evolution
  solid          build123d 3D 솔리드 → STEP/STL
  export         치수 PDF(4시트)
  bom            부품표 + 모터/프롭 매칭
  ardupilot      ArduPilot 파라미터
  verify         실제 XFOIL/AVL 재검증 + 동적 안정성
app/dashboard.py     Streamlit 웹 UI
validation/          실제 데이터 대조 (validate.py)
docs/                로드맵·CFD 조사·유사프로젝트·개선점·검증
tests/test_smoke.py  회귀 테스트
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

- **필렛/접합부 공력 최적화** = 3D RANS CFD → 별도 프로젝트([docs/CFD_SHAPE_OPTIMIZATION.md](docs/CFD_SHAPE_OPTIMIZATION.md))
- **구조 3D FEM** = 지금은 빔모델(1차 사이징). 정밀화는 CalculiX/FreeCAD FEM
- **향후 과제**: 연성 공력-구조 최적화, 완전 BEMT 블레이드 설계, 플라잉윙 config, 무게모델 실측 캘리브레이션

## 테스트

```bash
.venv/Scripts/python.exe tests/test_smoke.py     # 13종
.venv/Scripts/python.exe validation/validate.py  # 실데이터 대조
```
