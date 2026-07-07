# STATUS

## 전체 목표
틸트로터 개념설계 자동화 도구. 사용자가 조건(틸트 구성·날개 개수·미션·목표 우선순위)을
입력하면 **최적 날개 형상과 기체 크기**를 찾아주는, 엔지니어가 아니어도 쓰기 쉬운 웹 도구.

## 세부 목표
- 입력(고정): 틸트 구성(4틸트 / 앞2틸트), 날개 개수(1·2), 미션(적재·순항속도·고도·체공·호버시간),
  최적화 목표 우선순위(호버전력·순항전력·중량), 탐색 범위
- 출력(최적화): 에어포일, 스팬, 가로세로비, 테이퍼, 뒤젖힘, 비틀림, 로터 반지름, 기체 중량·전력

## 사용 기술 (근거)
- **AeroSandbox 4.2.10** — 공력 엔진. `VortexLatticeMethod`/`AeroBuildup`(= AVL와 동일한 VLM),
  `NeuralFoil`(= XFOIL 학습 대체모델), AVL/XFOIL 직접 래퍼도 내장.
  → "AVL+XFOIL을 합친다"를 새 배관 없이 검증된 라이브러리로 달성. (github.com/peterdsharpe/AeroSandbox)
- **scipy differential_evolution** — 그래디언트 불필요 전역 최적화 (6개 연속변수 + 에어포일 외부루프)
- **Streamlit + Plotly** — 웹 대시보드 (엔진과 언어 통일 → 최소 개발)
- 호버: 운동량이론 + Figure of Merit (Leishman 표준식). 순항: 무게 트림 극선 보간.

## 했던 일 (완료)
- [x] 계획 승인 및 4개 핵심 결정 확정 (규모=파라미터, 목표=다목적, 백엔드=AVL/XFOIL, UI=웹)
- [x] 환경 구축(.venv, Python 3.13) + AeroSandbox 설치·스모크테스트(VLM/NeuralFoil 동작 확인)
- [x] `config.py` — 고정입력/설계변수 dataclass 분리
- [x] `geometry.py` — 설계변수 → AeroSandbox Airplane (사다리꼴 날개, 단엽/탠덤). 손계산 검증
- [x] `aero.py` — AeroBuildup 순항 극선, 무게 트림 CD 보간
- [x] `propulsion.py` — 운동량이론 호버 전력, 순항 추진 전력, 로터 질량
- [x] `weights.py` — MTOW 빌드업(배터리=미션에너지 기반), 동체 질량 폐루프
- [x] `mission.py` — 호버+순항 통합, MTOW 고정점 반복(극선 1회 캐시로 40배 가속), 틸트구성 반영
- [x] `optimize.py` — 다목적 가중합 최적화, 에어포일 4종 탐색
- [x] `app/dashboard.py` — Streamlit UI (입력폼·성능지표·평면형상·극선). 헤드리스 부팅 HTTP 200 확인
- [x] `export.py` — Fusion용 치수 PDF(mm, 평면형상+에어포일+수치표) + 에어포일 .dat 출력
- [x] 재료 기반 프린팅 날개 질량 모델(PLA·벽수·라인폭·자이로이드 채움), 대시보드 다운로드 버튼

## 하고 있는 일
- 사용자 피드백 반영 중 (필렛/상세설계 범위 명확화)

## 할 일 (다음)
- [ ] **AVL/XFOIL 바이너리 고정밀 재검증** (`verify.py`) — 현재는 VLM+NeuralFoil 저충실도.
      AVL·XFOIL 실행파일 설치 후 최종 후보 1개 교차검증. (AeroSandbox 래퍼 존재, 바이너리만 필요)
- [ ] **OpenVSP 3D 형상 내보내기** — 최종 형상을 OpenVSP 모델/STEP로 출력 (시각화·CAD 연계)
- [ ] 천이(transition) 구간 모델 정교화 (현재 호버·순항 2점만 평가)
- [ ] 안정성(정적 여유, CG) 제약 추가
- [ ] 계수 캘리브레이션 (실제 기체 데이터로 중량·FM·항력계수 보정)

## 문제점 및 해결방안
- **[해결] 최적화 2분 타임아웃** — evaluate의 무게수렴 루프가 반복마다 AeroBuildup 호출(최대 40회).
  극선은 무게와 무관 → evaluate당 1회만 계산하도록 수정. 0.6s→0.015s/eval (40배). fast≈89s.
- **[미해결/추정] 규모 미정에 따른 정규화 상수** — `optimize.py`의 NOM 상수(500W·150W·5kg)는
  소형 UAV 기준. 대형 설계 시 가중치 체감이 왜곡될 수 있음. 향후 첫 실현가능 설계로 자동정규화 검토.
- **[반영] 날개 질량 모델 변경** — 기존 areal density(2.5 kg/m²) → PLA 프린팅 셸+자이로이드 추정.
  영향: `weights.wing_mass_kg`/`mtow_kg`에 material 인자 추가, `mission.evaluate`가 `inp.material` 전달.
  검증 예시(S=0.152m²): 셸0.31+채움0.07=0.38kg로 기존과 유사(소형 저시위라 우연히 근접), 대형/후시위서 발산.
- **[범위] 필렛·리브·스파·마운트 = 상세설계 영역** — 본 도구는 공력 외형(OML)만 산출. VLM 해상도 밖.
  Fusion에서 로프트 후 사용자가 추가. (날개-동체 접합 필렛은 간섭항력을 줄여 실기체엔 유리)
- **[미해결] 저충실도** — 개념설계 단계 추정치. 절대값보다 상대 비교(구성 간 트레이드오프)에 신뢰.
  AVL/XFOIL 재검증으로 보완 예정.
