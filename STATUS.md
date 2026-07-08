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
- [x] `export.py` — 실무 도면 수준 2시트 PDF + 에어포일 .dat 출력
      · Sheet1(날개): 평면도(Cr·Ct·반스팬 선형치수 + 뒤젖힘 각도치수 + 중심선), 에어포일(시위·최대두께·캠버 치수), 기하표, 표제란
      · Sheet2(배치도): 상면 GA(날개·동체·로터4·붐·CG) + 레이아웃 치수/표
- [x] 재료 기반 프린팅 날개 질량 모델(PLA·벽수·라인폭·자이로이드 채움), 대시보드 다운로드 버튼
- [x] `layout.py` — 패키징·CG 규칙 기반 배치: 동체박스(적재+배터리 부피), 로터 위치(CG 전후 대칭),
      붐 길이(프로프 이격), 본체 크기. 호버 균형 테스트 포함
- [x] 꼬리 자동 사이징(tail-volume 법): 목표 정적여유(SM) 맞춰 수평미익, 표준 계수로 수직미익.
      무게·항력·정적여유 mission 반영, 배치도에 꼬리 도시, 대시보드 옵션·안정성 표시. 테스트 포함
      · 수식 검증: AR=9→k=0.573, SM=15%→V_H=0.262, S_HT=0.031m²(355×89mm) (Nelson 참조)

- [x] `verify.py` + `tools/download_solvers.py` — **실제 XFOIL(2D 점성) + AVL(3D VLM) 고충실도 재검증**
      · XFOIL/AVL 바이너리(MIT) 자동 다운로드(bin/, gitignore), AeroSandbox로 구동
      · XFOIL 실측이 NeuralFoil 대체모델과 거의 일치 확인(a=5°: 1.013/0.0114 vs 1.008/0.0114)
      · AVL 중립점 Xnp로 실제 정적여유 검증(공식 15% vs AVL 실측 19% — 공식이 보수적)
      · 대시보드 재검증 버튼 + 빠른추정 vs 고충실도 비교표
- [x] 필렛: 규칙기반 권장 반경(루트시위 8%) PDF·대시보드 표기(공력최적 아님 명시)

- [x] **풀 설계도 파이프라인** (로드맵 Phase 1~5, CFD 필렛최적화 제외)
      · `solid.py` — build123d 3D 솔리드(날개 로프트+동체+붐+꼬리+모터캔+동체필렛) → **STEP/STL**
      · `structures.py` — 스파 빔모델(루트 굽힘응력·안전율·팁 처짐), 재료 강도 물성 연동
      · `bom.py` — 부품표(추진·에너지·항전·구조·탑재 질량, 배터리 셀수/용량)
      · `export.build_full_design_pdf` — 4시트(날개상세·GA·3면도·구조/BOM)
      · 대시보드: 구조 지표·BOM·STEP/STL/풀PDF 다운로드
      · 검증: 솔리드 12바디 STL 3면 렌더 육안확인, 구조 손계산 일치, BOM≈MTOW(오차<10%)

- [x] **IMPROVEMENTS.md 기반 개선 일괄 반영** (유사 프로젝트 실코드·논문 정독 근거)
      · ① `sizing.py` 제약 다이어그램(W/S·W/P, 호버가 출력 지배) — 대시보드 플롯
      · ② `mission` 천이(transition) 세그먼트(중간천이점 로터부하+호버 하한) + 에너지
      · ③ `verify` 동적 안정성(AVL Cma/Cmq/Cnb/Clb + phugoid 감쇠 + 나선)
      · ④ 항력마진(×1.35, VLM 저평가 보정) ⑤ 구조 비틀림(Bredt) ⑥ BEMT Figure of Merit
      · ⑦ 모터 KV/프롭 매칭(BOM) ⑧ 상승 세그먼트 + 배터리 예비율(20%)
      · 테스트 11종 통과, 대시보드 부팅 정상
      · 제외: ⑨연성 aerostructural(대형 리팩터), ⑩surrogate(현재 불필요)

- [x] **검증(validation)**: 공력 XFOIL 대비 <3%·박막이론 0.5% 일치, 3D L/D 9% 오차, 무게 보수적
      (`validation/validate.py`, `docs/VALIDATION.md`)
- [x] **납품 완성(v1.0)**:
      · 무게 보정계수(structure_calibration) — 실측 후 조정
      · `ardupilot.py` — ArduPilot .param 스타터 출력(속도·프레임·틸트·배터리)
      · 대시보드 신뢰 지침·보정 슬라이더·ArduPilot 다운로드
      · README 납품용 전면 재작성, 테스트 13종
      · main 병합 + v1.0 태그

## 하고 있는 일
- v1.0 납품 완료

## 향후 과제 (범위 밖/후속)
- 무게모델 실측 캘리브레이션(현재 보수적), 플라잉윙 config, 연성 공력-구조 최적화
- 완전 BEMT 블레이드 설계, 로터-날개 간섭, 천이 전구간 스윕
- 2D SU2 RANS 검증(랩탑 가능), 필렛 3D RANS 최적화(클라우드)

## 할 일 (다음)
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
- **[범위] 필렛·국부형상 공력 최적화 = CFD 영역, 본 도구 불가** — VLM+NeuralFoil은 얇은 양력면+2D극선이라
  필렛·접합부·국부 곡면 기울기를 표현조차 못함. 간섭항력(전체 수%) 최적화는 3D 점성 CFD(RANS: SU2/OpenFOAM)
  필요 — 1런 수분~수시간, 형상최적화 수백런 = 며칠. "빠른 개념설계" 전제와 충돌 → 스코프 밖.
  본 도구는 master shape(평면형상·에어포일·후퇴각·비틀림·크기)만 최적화. 필렛은 Fusion 상세설계에서 추가.
- **[미해결] 저충실도** — 개념설계 단계 추정치. 절대값보다 상대 비교(구성 간 트레이드오프)에 신뢰.
  AVL/XFOIL 재검증으로 보완 예정.
