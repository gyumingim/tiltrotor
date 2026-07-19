# AI 인수인계 문서 — 이 세션의 상태·교훈·팁·다음 작업

> 2026-07-19 작성. **다른 AI가 이 문서 하나로 이어받을 수 있게** 만든 마스터 문서.
> 규칙은 HARNESS.md(필독), 상태는 STATUS.md, 계획은 RESEARCH_SOFTWARE_CEILING.md.

## 1. 지금 어디까지 왔나 (한 줄)

나사급 소프트웨어 큐 7/7 + CG 근본수정 + PIRT/홀드아웃 + 데이터마이닝·곡선검증 완료.
신뢰성(시뮬-인정 기준) ~68→**~72%** 추정, 소프트웨어 천장 ~78%. 남은 큰 덩어리: UIUC 하니스,
MMS, DUST, AGARD 445.6, p-box (RESEARCH_SOFTWARE_CEILING.md의 Top-10 참조).

## 2. 필수 워크플로우 (HARNESS.md 요약 + 세션에서 확립된 것)

- **Planner→승인→Generator→Evaluator**. 코드 수정 전 방안 제시·승인. 커밋마다 push.
- **에이전트 정책**: 서치/조사 = **Sonnet**, 무거운 구현 = **Opus** 하위 에이전트. 동시 최대 2개.
- **에이전트 산출물은 무조건 재검증**: 테스트 직접 재실행 + 핵심 수식 손계산 + 반환 키 실물 대조.
  (이 세션에서 에이전트가 준 ACAH 구조 버그·추측 API 2건을 재검증으로 잡음.)
- 커밋 트레일러: `Co-Authored-By: Claude Opus 4.8 <noreply@anthropic.com>`, pathspec 커밋
  (`git commit -- <files>`) — 다른 에이전트 스테이징 침범 방지.

## 3. 핵심 교훈 (실수에서 배운 것 — 반복하지 말 것)

1. **W² 오탐 교훈 (최중요)**: 감사/에이전트가 "이 공식이 틀렸다"고 지목해도 **직접 유도로 검증**
   먼저. whirl_flutter의 V²는 틀린 게 아니라 틸트→AoA 이득(V²/W²)과 국소동압(W²)이 **상쇄**된
   결과였다(Ribner 프로펠러-요). 밴드왜건 수정이 정답을 오답으로 바꿀 뻔함. → 불확실한 상수를
   "권위 있어 보이는 틀린 공식"으로 교체하지 말 것(acoustics K_BB 유지 결정이 같은 원칙).
2. **홀드아웃 순서**: 검증 데이터로 상수 튜닝하면 그 데이터는 보정용으로 강등. 검증 증거가
   나쁘게 나오면 **모델이 아니라 선언 불확실성을 넓힌다**(model_form 로터 3%→6%가 그 예).
3. **사전 기준은 사후조정 금지**: validate_hover_curve의 80% 기준으로 20/27=74%가 나왔지만
   기준을 낮추지 않고 "DOES NOT VALIDATE" 유지 + 구조(어느 데이터셋이 왜)를 정직 기록.
4. **에이전트 반환 키는 추측 금지**: generate 배선 시 함수명/키를 grep으로 실물 대조
   (dynamic_inflow_hover이지 dynamic_inflow가 아니었고, download_direct지 direct_fraction 아님).
5. **발견은 상수조정으로 가리지 말고 근본수정**: payload 투하 SM=-0.13 발견 → 최적화기 제약
   (틀린 메커니즘: DV가 엔벨로프 못 움직임)이 아니라 **payload를 CG에**(stores 관행) 1줄 수정.
6. **테스트는 발견가드→수정가드로 진화**시킨다(같은 테스트가 결함을 고정했다가 수정을 고정).

## 4. 데이터 마이닝 팁 (재현 가능한 노하우)

- **NTRS PDF**: `https://ntrs.nasa.gov/api/citations/<ID>/downloads/<ID>.pdf` 패턴.
  텍스트 네이티브면 WebFetch로 읽힘. **1980년대 스캔은 OCR 붕괴** — 부록 원시표는 포기하고
  후속 논문의 재인용 표를 찾을 것. 26MB급 대형 스캔은 WebFetch 실패(poppler 필요).
- **rotorcraft.arc.nasa.gov/Publications/files/** 에 AHS 논문 클린 PDF 많음(Johnson, Betzina).
- **금광 패턴**: "Addendum: Numerical Data" 류 NASA 수치부록(TP-20260001346) — 그림 뒤 원시표
  공개라 figure-read가 아닌 **표-정확** 데이터. 이런 부록부터 찾을 것.
- **UIUC 프롭 DB**: `m-selig.ae.illinois.edu/props/volume-1/data/<code>_<DxP>_<type>_<run>.txt`
  curl로 직접 다운로드 가능(클린 텍스트). 프롭 관례 CT=T/(ρn²D⁴) ↔ 로터 관례 변환:
  CT_r=CT_p·4/π³, CP_r=CP_p·4/π⁴. σ는 `_geom.txt`의 시위분포에서 추력가중 계산 필요.
- figure-read 디지타이즈는 ±0.02-0.03 FM 불확실성 명시, 표-정확과 구분 표기.
- **스캔 PDF 표 읽기 결정타**: OCR 붕괴된 1980년대 NTRS 스캔은 **PyMuPDF로 해당 페이지를
  300dpi PNG 렌더 → 이미지로 직접 읽기**(에이전트가 TM-89419 468pp에서 표/그림 복구 성공).
  pdftotext는 서사부만. CCITT-fax 부록(초저품질)은 그래도 불가 — 포기 판단 기준.
- 같은 물리량의 **측정기법간 계통차**를 찾아라(TM-89419: 날개저울 vs 압력적분 D/T 0.02-0.03 차)
  — 그게 그 양의 진짜 실측 불확실성 바닥이다.
- 시설간 교차(XV-15 OARF vs NFAC 3.5%)가 **모델 검증의 정직한 하한** — 실측끼리 차이보다
  잘 맞기를 기대하지 말 것.

## 5. 미확보 리드 (다음 마이닝 대상)

- ~~NASA TM-89419~~ ✅ 정독 완료(e66b17d) — D/T 1차 확인·기법간 계통차·JVX Mtip0.60 11점.
  잔여: 부록 C 원시표(CCITT-fax 불가독), Felker&Light JAHS 1988(h/R 스윕, 페이월).
- ~~NASA TM-86854~~ ✅ 완료(2026-07-19) — curl 직접 다운로드 성공(WebFetch 26MB 한도 우회),
  Appendix A는 PyMuPDF 300dpi 렌더로 완전 legible(스캔인데 텍스트 아님에도 판독 성공).
  Table1 형상(σ=0.103,R=7.62m 텍스트네이티브) + Run41 pt29-43 Mtip스윕(0.35-0.67, 표-정확
  FM,C) + Run31/44 앵커(Mtip0.68/0.73) 전사 완료 → docs/DATA_MINING_TM86854_ATB.md.
  잔여: Run33/36/37/40/45/50 중간 채움, Appendix B(wake rake, p166-359) 미터치.
- ~~TTR 수치부록 잔여 런 11개~~ ✅ 완료(2026-07-19) — 61,62,63,78,99,101,102H/A,103,110H/A
  전부 표-정확 전사(텍스트 네이티브 PDF). 102/110 H↔A 쌍으로 Vtip²∝Thrust 정합 확인.
  → docs/DATA_MINING_PROPS_UIUC_TTR.md 섹션C.
- ADS-33 경계 확정: CONDUIT 스펙(`BnwPiHo`류) 벡터 리스트 입수 시 ads33_hover.py의
  ADS33_BOUNDARIES 교체(현재 편집가능+신뢰도 라벨).

## 6. 즉시 이어받을 작업 (레시피 포함)

1. **UIUC 정적 하니스(#5)**: geom 파일 curl(예: `apce_19x12_geom.txt`) → r/R, c/R 분포에서
   σ_tw = ∫c·r²dr 가중 → docs/DATA_MINING_PROPS_UIUC_TTR.md의 CT/CP를 로터 관례 변환 →
   figure_of_merit_bemt(cd0은 소형프롭 0.02 근거)와 대조. 작은 프롭일수록 저Re라 cd0 커짐 —
   Re별 오차 지도가 목적(합/불합보다 경향).
2. **MMS(#2)**: structures.py 해석빔부터(제조해 w(y)=sin, 소스항 유도, 수렴차수). 그다음 CLT.
3. **generate 통합 규칙**: 새 모듈은 반드시 generate.py 출력 라인 추가(북극성: 단 한번의 출력).
   fast=코어, thorough=고충실도 층 구조 유지.

## 7. 파일 지도 (이 세션 산출물)

| 파일 | 내용 |
|---|---|
| docs/RESEARCH_SOFTWARE_CEILING.md | 천장 ~78% 조사 전문 + Top-10 계획 |
| docs/DATA_MINING_PROPROTOR_HOVER.md | TRAM/XV-15 FM 곡선 (figure-read) |
| docs/DATA_MINING_PROPS_UIUC_TTR.md | UIUC 6프롭 + JVX 표-정확 + 변환식 |
| docs/PIRT.md | 현상 랭킹 — 최우선 갭: 전환공력, 플러터값 |
| docs/BLIND_HOLDOUT_PROTOCOL.md | 검증/보정 분리 절차 |
| docs/PROVENANCE_AUDIT.md | 공식 출처 원장(임의→근거 교체 이력) |
| validation/validate_hover_curve.py | 5데이터셋 38점 곡선 검증 — 31/38 VALIDATES |
| src/tiltrotor/{turbulence,cg_envelope,battery_mission,fatigue,dynamic_inflow,model_form,download_model,ads33_hover,mfmc_uq,joint_sizing}.py | 이 세션 신규 모듈(각각 tests/test_*.py 짝) |

## 8. 신뢰성 스코어카드 (7009B, 시뮬-인정 기준)

검증 3(→4 가능: MMS), 확인 2(하드캡, L2 포화 진행중), 기술검토 2(→3: JOSS), 프로세스 2-3,
입력혈통 3, 불확실성 3.5(→4: p-box), 강건성 3(→4), 사용이력 1-2, 인력 2.
**현재 ~72%, 천장 ~78%.** 하드웨어 없이 Validation 3+ 불가(표 9 "RWS 측정" 명문).

## 9. AGARD 445.6 마이닝 — 중단 상태 (2026-07-19, 세션한도)

에이전트가 세션 한도(2:30pm 리셋)로 중단. **부분 성과**: Lee-Rausch & Batina AIAA 93-3476
전문 확보 — weakened model 3 기하·고유진동수는 AGARD-R-765/TM-100492와 대조 확인됨(수치는
에이전트 트랜스크립트에 있으나 미전달 — 재마이닝 권장). **미완**: 플러터-마하 표
(V_f* = U_f/(b_s·ω_α·√μ), 유명한 transonic dip). 
재개 레시피: AGARD-R-765 원문 OCR 또는 플러터 표를 '표로' 전사한 검증논문(FUN3D/SU2 검증류)
탐색. 저마하점(M=0.338/0.499)만 우리 비압축 p-k와 정직 비교 가능. b_s·ω_α·μ 정의를 원문
문구로 확보할 것(재현 실패 대부분이 정의 차이). 목적: 플러터 59% 모델형식 밴드 공략(PIRT ●●●).
