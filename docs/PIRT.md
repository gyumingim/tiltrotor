# PIRT — 현상 식별·랭킹 표 (Phenomena Identification and Ranking Table)

> 근거: Oberkampf & Trucano & Hirsch, "Verification, Validation, and Predictive Capability"
> (권고 #3: *"A PIRT should be constructed to identify and rank the importance of physical
> processes… for all tiers and faces of the validation pyramid"*); NASA-STD-7009B 기술검토 인자.
>
> **목적**: 이 도구가 다루는 모든 물리 현상을 (설계 결정에 대한) **중요도** × (모델의) **적정성**으로
> 랭킹해, 어디의 모델 갭이 실제로 위험한지 한 눈에 보이게 한다. 위험 = 중요도 高 × 적정성 低.
> 갱신: 2026-07-19. 새 분석/검증이 들어올 때마다 갱신할 것.

**중요도(Imp)**: H = 사이징/안전 결정을 직접 좌우, M = 성능/마진에 기여, L = 부차적.
**적정성(Adq)**: H = 검증된 방법 + 외부 대조 有, M = 정통 방법이나 대조 부분적, L = 개념 스크린/모델형식 불확실 大.
**위험(Risk)** = Imp×(1/Adq): ●●● 최우선 갭, ●● 주의, ● 양호.

## 1. 공력 (Aerodynamics)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 날개 양력/유도항력 (순항) | VLM(AeroSandbox)+MachUpX 교차 | H | H | ● | VLM↔비선형LL 교차검증됨. 실기 스케일 대조는 XV-15 L/D 간접 |
| 익형 2D 극선 (저Re) | NeuralFoil↔XFOIL (ρ=0.998) | H | H | ● | MFMC로 불확실성 정량. **전이 CFD는 모델벽**(γ-Reθ 동결) — XFOIL이 정답 취급 |
| 전기체 항력 빌드업 | Raymer FF+skin friction, drag_margin 1.35 | H | M | ●● | 마진 1.35는 경험보정 — 전기체 RANS 1점과 3% 일치했으나 형상 변경엔 미검증 |
| 간섭항력 (필렛/접합부) | 미모델 (스코프 밖 선언) | L | L | ● | 전체 수% — CFD 영역으로 정직 선언됨 |
| 프로프로터 호버 성능 (FM) | BEMT+모멘텀, XV-15 FM 2-3% 대조 | H | H | ● | **데이터 마이닝 진행 중**(TRAM/XV-15 표) — L2 포화 목표 |
| 로터-날개 다운로드/파운틴 | download_model (Felker/Potsdam 근거) | H | M | ●● | XV-15 앵커 11.4%∈10-15% 적중. 쿼드 형상 자체의 실측은 없음(외삽) |
| 동적 유입 | Pitt-Peters 1-상태 | M | H | ● | 이 스케일에선 부차적(τ 23ms ≪ spool 100ms) 입증됨 |
| 전환(conversion) 공력 | 준정상 점트림 스윕 + DUST VPM 교차 | H | M | ●● | **DUST 교차검증 완료**(cfd/dust/tilt_case): 발견 — 코리도 모델이 로터후류 운전점 양력손실 ~5% 누락(tilt 0서도), fore-장착 다운로드 4-5%T(투영모델 ~0 한계 노출). 45° 케이스는 저신뢰 플래그(edgewise LL 병리) |

## 2. 구조 (Structures)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 날개 굽힘 (기동/돌풍) | 해석 복합빔 ↔ 3D FEM (8% 일치) | H | H | ● | 모델형식 밴드 8% 정량됨 |
| 복합재 파괴 (ply-level) | CLT+Tsai-Wu | H | M | ●● | ±45° 지배 발견. PLA/카본 계면·프린팅 결함은 미모델(FDM 녹다운 0.55로 뭉뚱) |
| 좌굴 | CalculiX *BUCKLE (327×) | M | H | ● | 여유 커서 비임계 |
| 피로 (돌풍 스펙트럼) | rainflow+Miner, Ezeh&Susmel S-N | H | M | ●● | **수명 183h 스크린** — S-N이 타 프린터/방향에 어떻게 이전되는지 미검증(B8 계획) |
| 조인트/체결 | joint_sizing (하중유도) | M | M | ●● | 베어링 공식 기반, 실물 인발시험 없음 |
| 프린트 as-built 물성 산포 | 미모델 (문헌 산포만) | M | L | ●● | 입력혈통 L3 상한 원인. p-box 계획(C1) |

## 3. 공탄성 (Aeroelasticity)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 훨 플러터 | Houbolt-Reed+김벌+δ₃ 3모델 합성 | H | M | ●● | 방법은 XV-15 경계 재현(2.3× 보수). 3모델 간 분산 존재 — 베이지안 평균 계획(C2) |
| 고전 플러터 | 전형단면 ↔ 모달 p-k | H | M | ●● | 모델형식 59%(68 vs 125 m/s)는 잔존하나, **전형단면 p-k가 AGARD 445.6 벤치마크에 방법 검증됨**(저마하 2점 V* 밴드 안 + 주파수 ~1Hz — validate_agard445.py). 두 모델 차이는 우리 날개의 3D/모달 효과로 귀속 |
| 발산 | 닫힌형 + 테일러링(η 밴드) | M | M | ●● | η=0.5 선택상수 — 민감도 밴드로 정직화됨 |
| 지상/공중 공진 | Coleman-Feingold | M | H | ● | stiff-inplane 고유면역 — 결론 강건 |

## 4. 비행역학·제어 (Flight Dynamics & Control)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 순항 모드/HQ | AVL 미분계수+MIL-1797A, JSBSim 교차 | H | H | ● | 선형↔6-DOF 교차검증 |
| 호버 HQ | ADS-33E 대역폭-위상지연 (증강 ACAH) | H | M | ●● | 계산법 검증됨. **경계 코너값 도표 신뢰도 中**(CONDUIT 확정 필요) + 멀티로터 적용은 연구관행 |
| 게인 스케줄 | const-ζ frozen-derivative | M | H | ● | ζ∝1/V 오류 수정됨(정직 이득 계산) |
| 전환 동역학 | flight.simulate_transition (시간이력) | H | M | ●● | 추력/자세 스케줄 단순화 — 전환 HQ 미채점 |
| 돌풍 응답 | Pratt 이산 + Dryden 연속 PSD | H | H | ● | PSD=σ² 검증. moderate 3σ 초과는 정직 플래그 |
| 액추에이터/센서 지연 | ADS-33 모델에만 lumped (τ_d 0.02) | M | L | ●● | FCS 마진에 서보 동역학 미반영 |
| 1로터 소실 제어 | motor_out + **control_allocation rank 감사** | H | M | ●● | **발견: '마진 1.5'는 추력만** — 실제 1-out 트림은 액추에이터 경계(생존 2로터=T_max, 마진 0), 요 불가(스핀 2.4-3.4N·m). survivable은 wing-borne 탈출로만 성립(스핀 중 탈출은 미검증 가정 명시) |

## 5. 추진·에너지 (Propulsion & Energy)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 호버 파워 | 모멘텀+BEMT FM | H | H | ● | XV-15 FM 대조 + 데이터 마이닝 진행 |
| 배터리 방전/사그 | battery_mission (2차 사그+선형 OCV) | H | M | ●● | OCV 선형화 가정 — 실팩 방전곡선 대조 없음. **착륙호버 바인딩 발견** |
| 배터리/모터 열 | 0-D lumped + 미션 적분 | M | M | ●● | 0-D 한계 명시. 호버 열한계 3.5분 발견 |
| 프롭 순항 효율 | η_prop 0.75 고정 | M | L | ●● | J-스윕 무모델 — **UIUC 프롭 DB 하니스 계획(B4)이 직접 대응** |

## 6. 시스템·운용 (Systems & Ops)

| 현상 | 모듈/방법 | Imp | Adq | Risk | 비고·갭 |
|---|---|---|---|---|---|
| 무게/CG | 물리 빌드업(분율 제거) + CG 엔벨로프 | H | H | ● | **payload@CG 근본수정 완료** — 투하 안정성 확보 |
| 전환 코리도 | 기하근거 CLmax 손실 + 훨 매핑 | H | M | ●● | 저속 경계는 침수기하 근거화, 고속 훨 매핑은 1차 |
| HV/자동회전 | 에너지법 (R22 상대지수) | M | M | ●● | 고정피치 정직 선언. Pegg 방법 완전 구현은 아님 |
| 음향 | Gutin 톤 + broadband(K_BB 보정) | L | M | ● | K_BB는 disclosed 보정 — 의도적 유지(W² 교훈) |
| 열환경/고온일 | **density_altitude 그리드**(15-45C×0-1500m) | M | H | ● | 35C/500m 마진 1.92, hot_day_ok — 엔벨로프 내 한계조건 없음. 열이 watch-item(모터). FM-CT 결합은 명시적 2차 선택 |

## 종합 — 최우선 갭 (Risk ●●●)

**남은 ●●● 없음** (2026-07-19 캠페인 종료 시점). 전환 공력은 DUST 교차검증으로,
플러터 값은 AGARD 445.6 방법검증으로 각각 ●●로 강등 — 각 잔여 불일치는 정량 문서화됨.

Risk ●● 중 계획이 이미 잡힌 것: 프롭 효율(UIUC #5), 피로 S-N 이전성(B8), as-built 산포(p-box C1),
ADS-33 경계(CONDUIT), 다운로드 외삽(DUST). 계획 없는 것: 전환 HQ 채점, 서보 동역학, 고온일 성능,
제어할당 재구성 — 후속 큐 후보.

**해석**: 이 표가 곧 작업 우선순위다. "무엇을 더 믿어야 하는가"가 아니라 "어느 갭이 설계 결정을
위협하는가"로 읽을 것. (Oberkampf: 검증 피라미드의 모든 층에 대해 중요도×지식수준을 명시하라.)
