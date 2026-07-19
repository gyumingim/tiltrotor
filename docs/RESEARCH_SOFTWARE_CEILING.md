# 조사: 소프트웨어만으로 도달 가능한 최대 신뢰성 — 전체 지도와 하드 천장

> 2026-07-19 심층조사 결과 보존본. **다른 AI/개발자가 이어받기 위한 문서** — Top-10 실행계획과
> 각 항목의 근거·출처 포함. 결론: 소프트웨어 천장 ≈ 7009B 평균 3.0-3.2/4 ≈ **~78%**
> (현재 ~2.7/4 ≈ 68%). Validation은 표 9의 "실물(RWS) 측정" 명문 때문에 **2/4 하드캡**.

**1차 출처 (전문 확인됨)**:
- NASA-STD-7009B (2024) 전문: https://standards.nasa.gov/sites/default/files/standards/NASA/B/1/NASA-STD-7009B-Final-3-5-2024.pdf
  — 인자 구조: Capability(검증 표8, 확인 표9, 개발기술검토 표10, 개발프로세스 표11),
  Results(사용평가 표15, 입력혈통 표16, 불확실성 표17, 강건성 표18, 사용기술검토 표19). 각 0-4점.
- Oberkampf, Trucano & Hirsch, "Verification, Validation, and Predictive Capability":
  https://sokocalo.engr.ucdavis.edu/~jeremic/UsefulReadings/Oberkampf-Trucano-Hirsch.pdf
- AIAA G-077-1998 (인증/인가용 아님을 명시), ASME V&V 10-2019 / V&V 20-2009.

## 핵심 인용 (판단 근거)

- 검증 4/4 (표8 L4): *"The model is correctly implemented as determined by reliable verification
  practices, which evaluate all components… Reliable estimation methods are used to assess model
  errors."* → **하드웨어 요구 없음. 소프트웨어로 4/4 도달 가능.**
- 확인 캡 (표9): L4 = *"measurements on the RWS in its operating environment"*, L3 = *"on the RWS
  in a representative environment"* → **실물 측정 명문 = 2/4 하드캡.** "고충실도 M&S 대체" 조항은
  재귀적(그 모델이 L4 실물검증 필요) → 실험에서 바닥남.
- 입력혈통 캡 (표16): L4 = *"All input data known and fully traceable to the RWS"* → as-built 없이 3/4.
- Oberkampf 외삽: *"the epistemic uncertainty of extrapolating beyond the validation domain cannot
  be assessed from within the validation database itself"* — 우리 상황은 Fig 5b(부분 겹침).

## 인자별 소프트웨어 최대치

| 인자 | 현재 | 최대 | 경로 |
|---|---|---|---|
| 검증 Verification | ~3 | **4** | MMS+전면 해검증 (버킷 A) |
| 확인 Validation | ~2 | **2 (하드캡)** | 공개데이터 마이닝으로 L2 포화 (버킷 B) |
| 개발기술검토 | ~2 | 3-4 | JOSS/저널 피어리뷰 (E2, 무료) |
| 개발프로세스 | ~2 | 3 | 형식 CM/릴리스 (E1) |
| 입력혈통 | 3 | 3 | 문헌 대표값 = L3 언어 그대로 |
| 불확실성 | 3 | **4** | p-box+외삽경계 (버킷 C) |
| 강건성 | 2-3 | **4** | 조합 민감도까지 (C5) |
| 사용이력 | 1 | ~2 | 외부 사용자 재현 (E3) — 시간 필요 |
| 인력 | ~2 | 2-3 | 솔로 개발 구조적 상한 |

## Top-10 실행계획 (랭킹, 총 ~90-100 솔로일)

| # | 작업 | 일수 | 올리는 인자 | 핵심 출처 |
|---|---|---|---|---|
| 1 | **TRAM DNW + XV-15 실기 + TTR 성능 마이닝** — FM vs CT/σ 표 디지타이즈→BEMT 대조 | ~12 | Validation L2 포화 | Johnson TRAM DNW 해석논문(2000), Felker/Betzina/Signor NASA TM(OARF), TTR 699(2018 40x80) — ntrs.nasa.gov |
| 2 | **MMS+전면 해검증** — 빔/CLT/VLM/BEMT 제조해+수렴차수, 전 이산화에 GCI | ~15 | 검증→4/4 | Salari&Knupp SAND2000-1444; Roache; Oberkampf §3 위계(해석해→MMS→보존/대칭 테스트) |
| 3 | **JOSS/저널 피어리뷰** | ~15(+달력) | 기술검토 L3 | joss.theoj.org (무료 코드리뷰 저널) |
| 4 | ~~PIRT~~ ✅ 완료(docs/PIRT.md) | 3 | 기술검토 | Oberkampf 권고#3 |
| 5 | **UIUC/APC 프롭 배치검증** — 실제 Re 오차지도 | ~5 | Validation+강건성 | m-selig.ae.illinois.edu/props/propDB.html; Brandt&Selig AIAA 2011-1255; apcprop.com |
| 6 | **DUST 통합** — PoliMi vortex-particle 중충실도(MIT 라이선스, 틸트로터 전용) — 전환영역 교차검증 | ~12 | Validation 교차+모델형식 축소 | dust.polimi.it; AST 2024 틸트로터 적용 논문 |
| 7 | **AGARD 445.6 + 베이지안 모델평균** — 플러터 59% 스프레드를 정량밴드로 | ~10 | 불확실성 | Yates AGARD-R-765(1988); Ferson&Oberkampf 열챌린지 방법론 |
| 8 | **p-box + 외삽거리 불확실성** | ~12 | 불확실성→4/4 | Ferson SAND2002-4015 |
| 9 | ~~블라인드 홀드아웃 프로토콜~~ ✅ 완료(docs/BLIND_HOLDOUT_PROTOCOL.md) | 2 | 검증 프로세스 | Sandia validation challenge |
| 10 | **형식 CM + 7009B 보고패키지** — 출력마다 신뢰성 매트릭스/도메인 선언 | ~10 | 프로세스 L2-3 | 7009B 43개 shall + NASA-HDBK-7009B |

### "왜 오래 걸리나" (시간의 정체)
- #1: 스캔 PDF **디지타이즈+조건맞추기**(데이터 고고학) — 코드가 아니라 읽기·발굴이 본체
- #2: 솔버마다 **수학 유도**(제조해→소스항)+차수 안 나올 때 디버깅(그게 발견이기도)
- #3: **외부 인간 대기**(리뷰 왕복) — 유일한 통제불능 항목
- #6: **남의 코드 관례 전투**(빌드·단위·좌표계·트림 불일치 디버깅이 80%)
- #8: Oberkampf 본인이 "미해결 연구문제"라 한 것 — 표준 레시피 부재

## 데스크톱 고충실도 현실성 (버킷 D)
- **DUST** ≫ OpenFOAM RANS(10-30M셀, 16코어 밤샘~주말; DTIC AD1002391: 16코어 34-90h) >
  turbinesFoam 액추에이터라인 > preCICE+CalculiX > MACH-Aero/ADflow.
- 정직한 한계: 전환 중 blade-resolved 비정상 CFD는 데스크톱 불가(수백만 CPU시간).
  D항목은 모델간 교차지 검증이 아님(참조모델 자체의 실물혈통 필요).

## 최종 방어 가능한 주장 (소프트웨어 100% 달성 시)
*"완전 검증(4/4)·불확실성 완비(4/4)·피어리뷰된 도구, 대표 시스템(XV-15/TRAM/UIUC) Level 2 검증
(작동영역 상당 부분 커버), 미비행 기체 예측에는 정량화된 — 그러나 소거 불가능한 — 외삽 인식론적
불확실성 명시."* — 이것이 소프트웨어가 될 수 있는 100%이고, 7009B 잣대로는 ~78%다.
리뷰어는 평균이 아니라 벡터를 본다: Validation 2/4가 비행 결정의 지배 인자.

## 진행 이력 (이어받는 AI를 위해)
- ✅ #4 PIRT(fe17a45), #9 홀드아웃 프로토콜(fe17a45)
- 🔄 #1 데이터 마이닝: Sonnet 에이전트 2개가 TRAM/XV-15 FM표, TTR/UIUC 프롭 실측 추출 중
  → 결과는 docs/DATA_MINING_*.md로 저장 예정 → 홀드아웃 절차(조건만→예측 커밋→대조)로 하니스 구현
- 다음: #5 UIUC 하니스 → #2 MMS(자체 빔/CLT부터)
