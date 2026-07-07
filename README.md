# 🚁 Tiltrotor Designer

틸트로터 **개념설계 최적화기**. 틸트 구성·날개 개수·미션·목표 우선순위를 입력하면
최적 날개 형상(에어포일·평면형상)과 기체 크기를 찾아줍니다.

공력 해석은 [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox)의
VLM(= AVL과 동일한 와류격자법) + NeuralFoil(= XFOIL 학습 대체모델) 엔진을 사용합니다.

## 설치

```bash
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt   # Windows
# source .venv/bin/activate && pip install -r requirements.txt  # macOS/Linux
```

## 실행

```bash
.venv/Scripts/python.exe -m streamlit run app/dashboard.py
```

브라우저에서 열리는 대시보드 왼쪽에 조건을 넣고 **최적화 실행**을 누르세요.

## 구조

```
src/tiltrotor/
  config.py       고정 입력(DesignInputs) / 설계변수(DesignVars) 정의
  geometry.py     설계변수 → AeroSandbox Airplane (사다리꼴 날개)
  aero.py         AeroBuildup 순항 항력 극선
  propulsion.py   운동량이론 호버 전력 · 순항 추진 전력
  weights.py      MTOW 빌드업 (배터리 = 미션 에너지)
  mission.py      호버+순항 통합 평가, MTOW 고정점 수렴, 틸트 구성 반영
  optimize.py     differential_evolution 다목적 최적화
app/dashboard.py  Streamlit 웹 대시보드
```

## 주의

개념설계 수준의 **저충실도 추정치**입니다. 절대값보다 구성 간 상대 비교에 신뢰를 두세요.
최종 후보는 AVL/XFOIL 고정밀 재검증(예정) 권장. 자세한 진행 상황은 [STATUS.md](STATUS.md) 참고.
