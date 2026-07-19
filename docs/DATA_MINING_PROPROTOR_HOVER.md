# 데이터 마이닝: 프로프로터 호버 성능 (TRAM DNW / XV-15 OARF / XV-15 NFAC)

> 2026-07-19 Sonnet 에이전트 추출 보존본. **다른 AI가 바로 검증 하니스를 만들 수 있는 형태.**
> 모든 FM 값은 figure-read(±0.02-0.03), 기하·저울정확도는 table-exact. 1차 PDF 직접 열람함.
> 블라인드 등급: **약한 블라인드**(수집 시 결과값 동반 도착 — BLIND_HOLDOUT_PROTOCOL.md 규칙 5).

## 데이터셋 1 — TRAM DNW (1/4스케일 V-22 로터)

**출처**: Wayne Johnson, "Calculation of Tilt Rotor Aeroacoustic Model (TRAM DNW) Performance,
Airloads, and Structural Loads," AHS Aeromechanics Specialists' Mtg, 2000.
PDF: https://rotorcraft.arc.nasa.gov/Publications/files/Johnson_AHSGT.pdf (텍스트 네이티브, 깨끗)

**기하(표-정확)**: R=4.75 ft, 3엽, σ=0.105(추력가중), 100% rpm Ω=1588rpm(ΩR=789.9ft/s, Mtip 0.708
공칭; 호버시험 실측 Mtip 0.58-0.63), V-22 익형 XN28/18/12/09 @ r/R=0.2544/.50/.75/1.0,
김벌허브 δ₃=-15°, 프리콘 2°.

**Figure 12 (FM vs CT/σ), figure-read ±0.02-0.03**:

| CT/σ | JVX(OARF, Mtip.68) | TRAM heli(Mtip.63) | TRAM airplane(Mtip.62) | TRAM airplane(Mtip.58) |
|---|---|---|---|---|
| 0.04 | 0.50 | 0.57 | 0.61 | — |
| 0.06 | 0.65 | 0.68 | 0.65 | 0.66 |
| 0.08 | 0.73 | 0.75 | 0.71 | 0.72 |
| 0.10 | 0.78 | 0.78 | 0.75 | 0.76 |
| 0.12 | 0.80 | 0.79 | 0.78 | 0.78 |
| 0.14 | 0.81 | 0.79 | 0.78 | 0.785 |
| 0.16 | 0.815 | 0.79(외삽) | — | 0.775 |

주: JVX 곡선 = 0.658스케일 V-22/JVX 로터(R=12.5ft, σ=0.1138, OARF, Mtip 0.68) —
Felker/Signor/Young/Betzina **NASA TM-89419 (1987)**. 미확보 — 4번째 데이터셋 후보.

## 데이터셋 2 — XV-15 실기 로터, OARF (최고 기하·불확실성 출처)

**출처**: Felker, Betzina, Signor, "Performance and Loads Data from a Hover Test of a Full-Scale
XV-15 Rotor," **NASA TM-86833**, 1985.
PDF: https://ntrs.nasa.gov/api/citations/19860005773/downloads/19860005773.pdf

**기하(표-정확)**: R=7.62m(25ft), 3엽, 시위 0.356m(일정), **σ=0.0891**, 비틀림 -42°(비선형),
프리콘 2.5°, 익형 NACA 64계열(64-935→64-208, r/R 0→1.0). OARF 수평축, 허브 지상 1.76R.
Mtip 0.60-0.73. 밀도 점별 실측, 풍보정 K=1.16(≤3.5m/s).

**저울 정확도(표-정확·인용)**: 추력 ±50N@50kN(0.1%), 토크 ±70N·m(<0.3%), 설치계 체크로드
±200N/±70N·m(0.3%), 콜렉티브 <±1°, CQ 풍보정 <3%(<1.5m/s).

**Figure 10(c) (풍보정, FM vs CT), figure-read ±0.02-0.03**:

| CT | CT/σ | FM |
|---|---|---|
| 0.002 | 0.022 | 0.30 |
| 0.004 | 0.045 | 0.50 |
| 0.006 | 0.067 | 0.62 |
| 0.008 | 0.090 | 0.70 |
| 0.010 | 0.112 | 0.76 |
| 0.012 | 0.135 | 0.78 (피크) |
| 0.014 | 0.157 | 0.78 |
| 0.016 | 0.180 | 0.77 (롤오프) |

주: 부록 A에 ~1600점 원시표 존재하나 1980년대 도트매트릭스 스캔 OCR 붕괴로 전사 불가(정직 플래그).

## 데이터셋 3 — XV-15 NFAC 80×120 (2002) — 데이터셋 2와 교차검증

**출처**: Betzina, "Rotor Performance of an Isolated Full-Scale XV-15 Tiltrotor in Helicopter
Mode," AHS TS Mtg, 2002. PDF: https://rotorcraft.arc.nasa.gov/Publications/files/Betzina_AHS02.pdf

**기하**: 동일 XV-15 로터(R=12.5ft, σ=0.089 추력가중, 비틀림 -40.9°, 프리콘 1.5°), RTA 장착,
호버 Mtip **0.691**(Run 33/51). 저울: 추력 σ=25lb, 토크 10ft-lb; 체크로드 기울기 0.08%/0.22%.

**Figure 14 (FM vs CT), figure-read ±0.02**:

| CT | CT/σ | FM NFAC(현시험) | FM OARF(데이터셋2 fit) |
|---|---|---|---|
| 0.002 | 0.022 | 0.29 | 0.30 |
| 0.004 | 0.045 | 0.48 | 0.50 |
| 0.006 | 0.067 | 0.60 | 0.62 |
| 0.008 | 0.090 | 0.68 | 0.71 |
| 0.010 | 0.112 | 0.72 | 0.755 |
| 0.012 | 0.135 | 0.735 (피크) | 0.76-0.77 (피크) |
| 0.014 | 0.157 | 0.73 | 0.76 |

**핵심 정량 경계(논문 명시)**: 두 독립 실기 측정이 피크 FM에서 **~3.5% 차이**("expected facility
effects") — **BEMT 검증의 정직한 하한**: 실측끼리도 3-4%니 모델이 그보다 잘 맞기를 기대하지 말 것.

## 미확보 리드 (정직 플래그)
- **NASA TM-86854** (1986, Advanced Technology 복합재 XV-15 로터, Mtip 0.35-0.73): 26MB 스캔이
  WebFetch PDF 파싱 실패. poppler 있는 환경에서 재시도 요망.
  https://ntrs.nasa.gov/api/citations/19870014976/downloads/19870014976.pdf
- **NASA TM-89419** (JVX 0.658스케일 + 날개 다운로드): 미페치 — 강력한 4번째 후보.

## 커버리지 요약 (하니스 설계용)
σ = 0.089-0.105, CT/σ = 0.02-0.18, Mtip = 0.58-0.73. 기하 전부 표-정확 →
BEMT에 XV-15 기하(R 7.62m, σ 0.0891, Mtip 0.691) 입력, CT/σ 스윕으로 FM 곡선 생성,
OARF·NFAC 두 곡선과 대조(합격 기준: 실측 상호차 3.5% + 디지타이즈 ±0.03 고려 시 ~5% 밴드).
