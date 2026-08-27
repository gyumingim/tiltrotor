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

### 병렬 확장 (2026-07-12) — 5 에이전트 동시 + 세션 후반 보강
세션 후반: 좌굴(CalculiX \*BUCKLE, 임계 327x), Dryden 돌풍+피치홀드 FCS(난류 피치RMS -82%, 표류분리),
전이 심층진단(y+·Tu 스윕→LM gamma 동결=솔버벽)+GCI 메시수렴(p3.68,2.95%), V&V 신뢰성
평가(NASA-STD-7009B). 이어 **서브에이전트 5개 병렬**(각 새 파일만, 격리 커밋):
- **조종성**(`handling_qualities.py`): CAP·MIL-STD-1797A 등급. CAP 13→단주기 Level3(소형UAV 과민피치).
- **복합재 ply-level**(`composite.py`): CLT+Tsai-Wu. **±45° 플라이 지배**(빔이 못보는 발견), MoS 2.43.
- **열**(`thermal.py`): 모터 185C→**호버 열한계 3.5분**(에너지 아닌 열이 지속호버 제한).
- **음향/피탐**(`acoustics.py`): Gutin 로터소음, tip M 0.32, 49dBA@10m, 탐지 40m.
- **로터 CFD**(`cfd/openfoam/rotor/`): 액추에이터디스크 다운로드. 정직: 1케이스 수렴(8.5N),
  기준·오프셋스윕 중단→분율 미확정(후속).
generate thorough에 4종(조종성·복합재·열·음향) 통합. 사용자 지시로 이후 동시 에이전트 2개 제한.

**공탄성 격상(12→~40%) + 전이 재확인 (2026-07-12, 2개씩 배치):**
- **모달 p-k 플러터**(`flutter_modal.py`): CalculiX 3D 모달(굽힘 8.7Hz/비틀림 83Hz, 해석해와 근접)
  + Theodorsen 비정상 C(k) → Vf 130m/s(여유 4.0). 전형단면 68m/s보다 높음(비정상이 플러터 지연).
- **공탄성 테일러링**(`aeroelastic_tailoring.py`): 복합재 굽힘-비틀림 커플링 ψ=D16/√(D11·D66),
  +20° 워시아웃 → **발산속도 +17%**(137→160m/s), 워시인 −20%(방향 물리 확인).
- **전이 재확인**(`cfd/openfoam/airfoil_transition/`): OpenFOAM kOmegaSSTLM(SU2와 독립 구현)도
  **같은 벽** — gammaInt 층류 floor 고정, Tu 20× 무반응, CD +66%. 2개 독립코드 일치 →
  **γ-Reθ 모델 계열 자체 한계**(우리 문제 아님), 저Re 익형=eN/XFOIL 정답 model-independent 확정.
- **로터 다운로드 CFD**: disk-ON 1케이스(8.5N)까지, 기준·정규화는 백그라운드-solve 패턴으로 2회 미완결(정직기록).
generate thorough에 플러터·테일러링 추가.

**4차: 종합·제어·엔벨로프 + 적대적 리뷰 (2026-07-12):**
- **적대적 코드리뷰 2건**(타인시선, 수치검증): 신규 9모듈 감사 → **실버그 5개 수정**. 최대 소득:
  돌풍/FCS "−97%"가 무추력 미트림 활공 표류 아티팩트였음 → 무난류 궤적 차감으로 정직한 **−83%**.
  composite 인장캡만 봄→압축캡(CFRP Xc<Xt) 추가로 0° 지배·MoS↓. 좌굴 min(abs)→min(양수).
  thermal 구리 이중계상 제거. oas W0 날개질량 이중계상 제거. (flutter/tailoring/handling/acoustics는 clean)
- **비행 엔벨로프**(`flight_envelope.py`): V-n 선도 종합(스톨·구조 ±n·Pratt 돌풍 + 플러터/발산 오버레이).
  V_stall 13.5/V_A 25/V_D 28, 플러터 125>>28, binding=dive. 정직: FAR 유인돌풍선 7.1g>3.5g(소형엔 보수적).
- **종축 SAS 제어설계**(`control_design.py`): 극배치로 단주기 **Level 3→1**(ζ 0.39→0.70, CAP 13→1.0,
  정착 2s) — 맨몸 과민피치(Level 3) 발견을 SAS로 해결.
- **로터 다운로드 CFD 완결**: disk-ON −9.95N / disk-OFF 0(호버=무자유류, 물리적 옳은 기준) →
  다운로드 9.95N. 완전노출 상한 ~63%, 부분노출 실값 툴의 5~15%대.
- **북극성 검증**: `generate.py thorough` 단일 실행 = STEP/STL/PDF4/BOM/param/viewer +
  **고충실도 14종**(UQ·JSBSim·돌풍FCS·OAS·3D FEM·좌굴·복합재·핸들링·열·음향·플러터·테일러링·엔벨로프·SAS)
  SUMMARY 일괄. 커밋마다 push(사용자 지시). 신규 테스트 파일 6개(composite/handling/thermal/acoustics/
  envelope/control/flutter/tailoring) 전부 통과.

**5차: 훨 플러터 + 신뢰성 (2026-07-12):**
- **훨 플러터**(`whirl_flutter.py`): Houbolt-Reed 프롭로터-파일런 2-DOF(나셀 피치/요) 자이로+준정상
  프롭로터 허브하중 고유치. **V_whirl 39m/s(후진훨 10Hz)** — 날개플러터(120)보다 훨씬 낮아 **틸트로터의
  진짜 공탄성 구동자**. V_required 32 대비 1.21× CLEARS but marginal. 물리검증: 자이로가 파일런모드를
  후진훨(불안정)/전진훨(안정)로 분리 = 교과서 시그니처, 강성·크기 트렌드 정확.
- **신뢰성기반 마진**(`reliability.py`): uq.py 불확실성 입력 Monte Carlo → 각 제약 만족확률 P·β=Φ⁻¹(P).
  **시스템 신뢰성 14%**(β −1.1), 지배=돌풍하중(P 15%). **결정론 GO 설계가 확률적으론 취약** — 최적화기가
  구조SF 최소·돌풍 3.5g 경계까지 밀어서(RBDO 필요성 실증). flutter/thermal/hover는 P=1.0 강만족.
generate thorough 고충실도 **16종**으로 확장(둘 다 통합).

**6차: 루프 닫기(RBDO) + 단방향 FSI (2026-07-12) — 분석→설계 되먹임:**
- **RBDO-lite 강건최적화**(`optimize.py` `robust=True` + `scripts/rbdo_compare.py`): 훨플러터·신뢰성·열
  분석을 최적화기 제약으로 되먹임. 훨플러터는 4ms/eval라 매평가 호출. 결과 **시스템 신뢰성 21%→99.6%**
  (β −0.82→2.66), 훨여유 1.90→2.16. 정직한 비용: MTOW +9.6%(4.38→4.80kg), L/D 14.6→11.8(더 두꺼운 저AR
  날개+큰 로터). 정직한 정정: 실최적설계선 로터가 최소반경이라 훨은 이미 안전, 진짜 킬러는 **호버 열한계**
  (P≈0.20) → 열·SF·돌풍 셋 다 버퍼링. **분석이 실제로 더 나은(강건) 설계를 뽑음 = 루프 닫힘.** 기본경로 무결.
- **단방향 FSI**(`fsi.py`): 균일 body force 대신 **타원 스팬양력**을 CalculiX에 `*CLOAD` 분포인가.
  타원 팁 11.3mm/5.1MPa vs 균일 24.2mm/10.5MPa(~0.47배) — 합력이 루트 가까워 굽힘팔↓ = 물리적으로 정확,
  균일하중이 과대평가였음. 진짜 공력→구조 단방향 연성(양방향/변형피드백은 후속).
신규 테스트 rbdo/fsi 통과.

**7차: 양방향 FSI + 설계 dossier (2026-07-12):**
- **양방향 정적 공탄성 FSI**(`fsi_twoway.py`): VLM↔CalculiX 고정점 반복(변형→국부받음각→하중갱신→재트림,
  under-relax) 수렴. 강체 팁 11.83→유연 11.80mm(0.997), 팁 탄성비틀림 0.32° 워시아웃, 2회 수렴.
  정직: solid-PLA가 뻣뻣해 효과 미미(~0.3%)=**하한값**, 실제 중공+스파 날개라야 유의미(능력은 확보).
- **군용급 설계 dossier**(`dossier.py`, generate에 배선): 7페이지 종합 리포트 — 분야별 스코어카드,
  V-n 엔벨로프, 복합재 ply, **훨플러터 강조**, SAS Level 3→1 썸프린트, NASA-STD-7009B 신뢰성표.
  **종합판정 NO-GO**(정직 — 결정론 설계는 신뢰성 β −1.01/16% 돌풍지배로 탈락; robust 모드가 이를 해결).
- **robust 배선**: `python generate.py thorough robust` → RBDO 강건설계(신뢰성 99.6%) 직접 산출.
generate 산출물에 dossier.pdf 추가. 신규 테스트 fsi_twoway/dossier 통과.

**8차: 충실도 격상 + 클래스급 발견 (2026-07-12 밤, 자율):**
- **복합재 쉘 FEM**(`fem_shell.py`): solid-PLA(과대강성) 교체 — 얇은벽 PLA스킨+카본스파캡 쉘.
  팁 44mm vs solid 24mm(**1.83배**) = 실제 유연 날개. solid이 여러 분석 왜곡하던 최대 갭 메움.
- **고충실도 훨플러터(gimbal/flap)**(`whirl_flutter_flap.py`): 강체 39m/s(CLEAR)였으나 gimbal flap
  포함시 **17m/s로 FAIL**(flap-regressing 저주파). 저충실도가 숨긴 진짜 문제 = V-22급.
- **훨-flap RBDO**(`optimize.py robust`): **클래스급 발견** — flap 훨플러터는 설계박스 내 **어떤 설계로도
  못 넘음**(모든 실현가능설계서 V~17-18m/s 고착, required 32.2, 순항 20보다도 낮음). 강건모드가 신뢰성
  0.20→1.0은 고쳤으나 flap훨은 박스한계 — delta-3/전용 강성파일런/저순항속도 필요(현 설계변수 밖).
- **게인스케줄 SAS**(`control_schedule.py`): stall→dive 전 속도 aug Level 1, 고정순항게인은 dive서 L3 붕괴.
- (진행) 페이로드-항속 선도, delta-3 pitch-flap 훨 해법(표준 XV-15/V-22 cure가 통하는지).
generate에 쉘FEM·flap훨·게인스케줄 통합. 신규 테스트 fem_shell/whirl_flap/whirl_rbdo/schedule 통과.

**9차: 훨플러터 완전해결 + 아에로 검증 + 품질 (2026-07-13 새벽, 자율):**
- **블레이드 구조·동역학**(`blade_structure.py`): 회전보 flap/lag/torsion(Southwell), CF장력 762N, 응력여유 +5.34.
  핵심: 실제 flap **ν=1.29**(가정 1.1보다 뻣뻣) — 훨플러터에 직결.
- **훨플러터 확정평가**(`whirl_assessment.py`): 블레이드 실제 ν로 전 체인 종합. 강체 39(false pass)→
  flap+실제ν **30.7**(맨몸 아슬 FAIL)→+표준 δ3 −15°(XV-15/V-22) **32.9 통과**. **최종: 실블레이드강성+표준
  δ3면 통과** — 초기 "17 FAIL/uncleanable"은 소프트 gimbal 가정 탓. NASA급 완결 결론.
- **적대적 리뷰 → 실버그 수정**: 훨 검출이 상승 영교차만 잡아 전속도 불안정 설계가 clear=True 오판정
  (false-pass). damping_low≥0 가드로 3파일 수정, synthetic 검증. (나머지 δ3 부호 등은 코드 맞음/문서 캐비엇.)
- **전기체 3D RANS 드래그 폴라**(`cfd/CFD_RESULTS.md §7`): 4점(AoA 2/4/5/8°) L/D 11.6/13.2/13.2/9.7,
  **분리경계 CL 0.73-0.84가 툴의 0.75 순항분리한계를 거의 정확히 bracket**, 가정 CL 1.0 도달불가. 실지오메트리 검증.
- **게인스케줄 SAS·페이로드-항속·복합재 쉘FEM(1.83배 유연)·훨-flap RBDO(박스한계)** 등 포함. generate 통합.
전 신규 테스트 그린(62 src모듈, 23 테스트파일). 커밋마다 push, pathspec 커밋으로 레이스 방지.

**10차: 충실도 전파 + 작동/안전 + capstone (2026-07-13):**
- **쉘 유연 날개 플러터**(`flutter_shell.py`): 실제 얇은벽 모달로 p-k. 정직한 nuance — 굽힘 8.7→12.2Hz(오히려
  상승, 폐airfoil이 EI유지+질량↓), 비틀림 83→47Hz(하락, 단일셀 GJ↓)=플러터 구동 → V_flutter 130→71m/s
  (여유 4.0→2.2×). 절반 났지만 **여전히 cleared** — 날개플러터는 여유, **훨플러터만 marginal 공탄성 제약**.
- **전환 코리도**(`conversion_corridor.py`): 나셀 틸트각별 안전밴드(저=스톨/로터borne, 고=min(훨,V_D,동력)).
  연속 코리도 존재, 최협 비행기모드 14.5m/s(binding 구조), 훨 30.7 근소차 2위=whirl-marginal.
- **파워손실 생존성**(`survivability.py`): 활공 14.6:1(300m서 4.4km, 벨리랜딩 가능), HV 회피 1.9-14.8m,
  고정피치 오토로테이션 불가(AI 0.09). failure_modes(N-1)의 여집합=총 동력상실.
- **설계 dossier v2**(`dossier.py`): 9페이지 종합 — 훨 확정 progression 강조·전환코리도·게인스케줄·페이로드항속·
  쉘FEM, 8분야 스코어카드+Top Recommendations, **NO-GO**(신뢰성 β−1.01 gust_load; 권고: δ₃≥15°·robust·열제한).
- 품질: 신규 회전-공탄성 모듈 적대적 리뷰 → **훨 false-pass 실버그 수정**(전속도 불안정→clear=True 오판정).
  순수-파이썬 18 테스트파일 전부 GREEN. generate에 훨확정·블레이드·코리도·성능·생존성 통합.

**11차: 통합 검증 + 품질 마무리 (2026-07-13):**
- **북극성 통합 검증**: `generate.py thorough robust` end-to-end 성공(exit 0) — 로버스트 설계(AR 7.1,
  MTOW 5.14kg)를 고충실도 24종 + 전 산출물(STEP 26MB·9p dossier·PDF·뷰어)로 단일 출력. **강건모드가
  신뢰성 100%(β7.99) AND 훨플러터 CLEARS(실ν1.22→38.4≥32.2) 둘 다 해결** — 결정론 NO-GO를 강건설계로 극복.
- **적대적 리뷰 2라운드 추가 → 실버그 수정**: (a) `fsi_twoway` 탄성비틀림이 배열위치를 노드ID로 혼동
  → 유연/재분배 출력 무효였음, ids[sel]로 수정(형제 fsi.py는 원래 정상). (b) `survivability` 자동회전지수
  "≥1" 비물리 서술 → R22급 상대지수(우리=42%)로 정직화. (c) `performance` 엣지 크래시 방어가드.
  review clean: control_schedule·flight_envelope·reliability·conversion_corridor·flutter_shell.
- 누적: 세션 6+회 적대적 리뷰로 실버그 10여개 포착·수정(FCS아티팩트·훨false-pass·fsi노드ID·복합재압축캡·
  좌굴음수고유치·열구리이중계상·oas W0·자동회전서술 등). 전 산출물 무영향·판정 무오염 확인.
소프트웨어 천장 ~55%(고충실도·검증·품질까지). 남은 상한(preCICE FSI·MACH-Aero)은 고비용·저마진, 그 위는 실물(돈).

**12차: 공탄성 세트 완결 + verdict 버그 (2026-07-13):**
- **지상/공중공진**(`ground_resonance.py`, Coleman-Feingold): lag ν=6.24/rev=**stiff-inplane** → 회귀래그
  327Hz vs 지지 9.8Hz(33배 이격, 교차 없음) → **본질적 면역**(safe). 물리적 ω_lag(Ω) 사용(naive |ν−1|Ω의
  저rpm 허위교차 회피). **공탄성 불안정성 5종 완결**: 날개 플러터·프롭로터 훨플러터·발산·테일러링·지상공진.
- **whirl_assessment verdict 실버그 수정**(6번째 리뷰): min|δ₃|>15°여도 "현실 −15°면 충분"이라 무조건 주장
  → boolean과 모순(리포트 노출). 실제 clears_with_realistic에 게이트, 테스트를 verdict↔boolean 일관성으로 강화.
  control_design 독스트링 부호(+M_de·Kq) 정정. review clean: fsi·fem_shell·dossier.
공탄성·구조·비행역학·MDO·V&V·추진·시스템·작동안전 전 분야 심화 + 6회 적대적 리뷰 하드닝 완료.

**13차: 실기 검증 + 설계 지침 (2026-07-13) — 검증된 설계도구 완성:**
- **XV-15/V-22 실기 문헌 검증**(`validation/validate_xv15.py`, `docs/VALIDATION_XV15.md`): **12점** 대조.
  정확 일치 — 호버 FM(2-3%)·디스크로딩(13.2 vs 13)·추진효율(0.75)·solidity(0.089)·tip Mach(0.691);
  차수/등급 검증 — 다운로드(8 vs 10-15%)·훨플러터 방법(실 날개강성서 275-335kt 경계)·전환코리도·자동회전.
  **핵심**: 공탄성 코어·BEMT·추진 실기 검증됨; 절대오차는 일관되게 소형-UAV 구조/질량 미스케일(방법 아님).
  NASA-STD-7009B 확인 인자 1/4 → **~2/4**(`docs/VV_CREDIBILITY.md`).
- **설계공간 트레이드 스터디**(`trade_study.py`): 설계변수 스윕 + Morris 전역민감도 → 실행지침. 훨여유는
  rotor_radius(−) 지배, 신뢰성은 span(−, 돌풍), L/D는 AR(+), MTOW는 span(+). 검증된 도구가 설계 정보까지 제공.
소프트웨어 천장 ~55% + 실기 부분검증. 남은 상한은 신규 하드웨어(풍동·비행=돈)뿐 — 저비용 소프트웨어 영역 소진.

### 소프트웨어 천장 로드맵 5기둥 (2026-07-12) — "100%까지" 자율 구현
사용자 "리서치 검증 후 전부 적용, 끝까지, 허락받지말고". `docs/ROADMAP_TO_SOFTWARE_100.md`의
8분야 중 상승폭 큰 5개를 모듈→검증→커밋. 전체 진척 **~22%→~37%**. 45→49 테스트.
- [x] **구조 15→50%: CalculiX 3D 솔리드 FEM**(`fem3d.py`): gmsh 2차 tet(C3D10)→ccx(Docker) 정적,
      기동하중 body force, **루트=중앙평면**(대칭 y=0, 끝단 고정시 강체모드) 고정. 검증: 팁처짐
      79mm(3D) vs 92mm(1D빔) 14%일치, vM 9.5MPa. 정직: solid-PLA 단일재(복합 아님)=실날개보다 강함.
- [x] **비행역학 18→55%: JSBSim 비선형 6-DOF**(`jsbsim_fdm.py`): 설계→항공기XML(관성텐서+해석적
      미분계수) 생성, 순항 트림, 5° 피치교란→시간응답서 단주기 ω/ζ 추출(로그감쇠). 검증: ω16 z0.10
      settled, 선형모드와 교차검증.
- [x] **MDO 20→50%: OpenAeroStruct 연성 공력-구조**(`oas_mdo.py`): VLM↔스페이셜빔(카본튜브 스파)
      OpenMDAO 커플링→날개 변형 피드백→SLSQP가 트위스트+스파두께를 L=W·KS응력제약 하 CD 최소화.
      검증: 커플드최적 L/D 16.2(툴 ~15·CFD 13-15 일치), 날개 0.16kg, KS<0. **버그추적**: t_over_c
      연결 누락→형상계수 100·t/c⁴ 폭발(CDv 59)→연결 추가로 정상.
- [x] **V&V/UQ 20→55%: SALib Saltelli+Sobol**(`uq.py`): 4입력 불확실성(항력마진·적재·구조보정·순항속도)
      전파→MTOW/L-D/호버 분포(mean·P5-P95·CoV) + Sobol 전지수. 검증: MTOW 4.4±0.21kg, 지배=적재58%+구조43%.
- [x] **공력 30→38%: 전이모델 CFD**(`cfd/su2_cases/sd7037_transition/`): SU2 v8.5로 sd7037 Re15만
      4종(SA/SST 완전난류·SST+LM γ-Reθ·SA+BCM) 실행+비교. **정직 소견**: 두 독립 전이모델 모두 CD
      2-6%만↓(XFOIL/NeuralFoil 기준 대비 여전히 +80%), LM 간헐도 gamma 0.01-0.13 갇힘(전이 미포착)
      → 이 SA-튜닝 메시가 γ-Reθ에 부적합(y+<1 BL메시 필요=남은 과제). **귀결**: 완전난류 RANS는 저Re
      익형항력 부적합→툴이 이미 쓰는 XFOIL/NeuralFoil이 옳음. CFD_RESULTS.md §6.
- [x] **단일 출력 통합**: `generate.py thorough` SUMMARY.txt에 4종(UQ·JSBSim·OAS·CalculiX) 통합,
      각 graceful skip(도구/Docker 없으면 스킵). OpenMDAO reports=False로 프로젝트 오염 방지.
- 49 테스트 전부 통과(신규 fem3d·oas·jsbsim·uq, 각 도구 없으면 skip). requirements에 openmdao·openaerostruct.

### 로컬 3D RANS (2026-07-11) — "나사 근접" 고충실도 도약
사용자 "나사에 최대한 근접하도록 3D CFD 하자". gmsh 3D 점성메시 벽을 **Docker+OpenFOAM
v2512**로 돌파(16코어/63GB, GPU無).
- [x] **로컬 3D RANS 완성**(cfd/openfoam): snappyHexMesh 프리즘레이어(98%커버리지 y+16 —
      3층·절대0.6mm·featureAngle60·errorReduction이 관건, medial-axis 기본은 1-2%뿐) +
      simpleFoam kOmegaSST. 1.98M셀, 순항 3.5분 수렴. 재현 README+dict 커밋.
- [x] **도구 공력 검증**: 부착유동 CFD L/D 13.2 @ CL0.67 ≈ 도구 13.6 (3% 일치) — VLM+buildup 신뢰확인.
- [x] **실제 설계결함 발견**: 도구 가정 순항 CL 1.0은 **박리로 도달불가**(CL 0.83서 실속, L/D
      9.4붕괴). 완전난류라 실제는 더 일찍 = 보수적 발견.
- [x] **CFD가 모양을 깎음**: CRUISE_CL_SEPARATION_LIMIT=0.75를 최적화기에 반영 -> 설계 재점화:
      순항 CL 1.0->0.75(부착), **L/D 13.6->15.1(+11%)**, 순항전력 93->89W, MTOW 4.08->4.34kg,
      GO. 도달불가 점->비행가능·더효율 점. 45 테스트 통과.

### 자율 세션 (2026-07-10~11) — 실측 CFD 통합 + 군용급 완성도
목표: "단 한 번의 출력으로 실제 군용급 틸트로터"(사용자 북극성). 8시간 자율.
- [x] **SU2 실측 RANS 로컬 구동**(bin/su2, gitignore): NACA0012 NASA표준 CL 1.083(<1% 검증),
      sd7037 Re15만 SU2-SA CD 0.0257 vs XFOIL 0.0137(양력4%일치, 완전난류라 CD과대=정직).
      gmsh 경계층 메시 파이프라인(cfd/gen_airfoil_mesh.py, run_airfoil_su2.py, CFD_RESULTS.md).
- [x] **로컬 3D CFD 한계 정직 규명**: OML watertight 지오메트리(oml.step, SimScale준비완료)는 되나
      gmsh 3D BL 미지원+볼륨메셔 크래시 -> 로컬 3D RANS 비현실적, 생산은 SimScale 경로.
- [x] **MachUpX 비선형 양력선**(machupx_analysis): 2번째 독립 3D 방법(V&V). 날개 L/D를 VLM과
      브래킷(27 vs 23) -> 전기체 13.8의 절반이 비날개 항력임 규명.
- [x] **공탄성 클리어런스**(aeroelasticity): 비틀림발산·굽힘/비틀림 고유진동·전형단면 플러터(p-법,
      부호검증). 군용 필수 물리갭. sd7037: 발산134/플러터66m/s(FAR23.629 클리어). 설계원칙:
      날개 CG를 탄성축 앞에(카본스파 도움).
- [x] **구조 하중케이스 엔벨로프**(loadcases): +3.5g·돌풍·-1.5g별 극한(1.5×) MS표+PASS/FAIL.
- [x] **V&V 설계입증 리포트**(substantiation.pdf): 요구컴플라이언스+MS표+검증상태(신뢰 vs 추정)
      매트릭스+GO/NO-GO. 군용급 캡스톤. 구조 극한여유0을 NO-GO로 포착.
- [x] **구조 여유 군용급화**: MIN_SAFETY_FACTOR 1.5->1.6 (극한여유 0->+7%). 결과: MTOW 무변화
      (4.08kg), 입증 판정 **GO**. generate에 substantiation.pdf 추가.
- [x] **고장모드/이중화**(failure_modes): 단일 모터-아웃 호버 N-1 추력여유(1.5×, 복구=wing-borne)·
      OEI 순항·배터리예비. **생존가능=True**. 입증 요구사항에 추가.
- [x] **전기 시스템**(electrical): 팩 전류->메인/모터 AWG·커넥터·ESC·퓨즈 사이징(빌드 필수).
- [x] **축대칭 동체 RANS**(cfd/gen_fuselage_axi_mesh): 회전체=2D비용, 1차정확도 수렴(CD_frontal
      0.227, form-factor의 2.1×상한), 2차정확도 발산(뾰족노즈 축상 특이점) — CFD 위상bound.
- [x] **군용 미션 능력**(mission_capability): ISR 탑재체(40W) 가동 로이터 체공 58->40분(-30%),
      항속 48km, 동일체공 배터리 1.43배 — 미션계획 핵심지표.
- 테스트 36->43종. 리뷰 2패스(신규 물리 확정버그 0, 경미 1건 수정). 최종 thorough generate
      **11산출물·판정 GO** 검증. 코어 물리 리뷰(term-by-term 플러터 검증) 클린.
- **북극성 실현**: 단일 `generate.py`가 STEP/STL/도면/BOM/param/뷰어 + **V&V 입증리포트(GO)**
      + 실측 CFD 검증까지 = 군용급 개념설계 단일 출력물.

### 자율 개선 세션 (2026-07-10 밤) — CFD 브리지 + 6대 고충실도 기능
사용자 승인("B, C ㄱㄱ" + 야간 자율개선). 각 기능: 모듈→테스트→커밋, 검증수치 기록.
- [x] **B. CFD 브리지**(`cfd.py`): `calibrate_drag_margin`으로 CFD 측정 CD로 drag_margin(1.35 추정)
      앵커링→전 하류값 CFD기반. `write_cfd_recipe`로 우리 STL의 SimScale/OpenFOAM 실행절차+유동조건
      자동기입. 세션내 CFD=XFOIL(2D). 검증: CFD CD=0.045→margin 1.339(현 1.35 근접, 추정 타당).
- [x] **C1. 비선형 전이 시뮬**(`flight.simulate_transition`): 목표가속 지령→고도유지가 수직추력 고정,
      틸트 phi=atan2(D+ma, W−L)·추력이 물리서 유도(날개 인수시 자연히 90°, 특이점無), 추력 T_max 상한.
      검증: 9.9s에 날개지지, 틸트 11.5°→90°, 추력 47→13N, 670W피크, 1.15Wh.
- [x] **C2. FEM 구조**(`fem.py`): 2절점 Hermite 큐빅 Euler-Bernoulli 캔틸레버, 스팬방향 EI 테이퍼 반영.
      검증: 루트모멘트 FEM/해석=1.002(정역학·타원중심0.424 확증), 팁처짐비 1.00, 요소 8→64 수렴.
- [x] **C3. 반경적분 BEMT + 실프롭 DB**(`bemt.py`): Leishman 폐형식 인플로우+Prandtl 팁손실.
      이상 Betz블레이드 vs 선형 FM격차. 검증: 이상 FM 0.555>선형 0.509(+9.1%,40W절감), APC/T-Motor
      프롭5종 FM 0.59~0.73. 우리 momentum FM 0.443은 보수적(안전).
- [x] **C4. 돌풍 응답**(`gust.py`): Pratt 이산돌풍(FAR23, Kg·질량비)+1-cosine 플런지 시간적분 크로스체크.
      검증: 9m/s→n=2.73g(3.5g한계내), 시간시뮬 2.95g(8%일치), **구조가 견디는 최대돌풍 13.0m/s**.
- [x] **C5. 에어포일 형상 최적화**(`optimize_airfoil.py`): Kulfan(CST) 파라미터+NeuralFoil, asb.Opti
      역모드 autodiff(adjoint)로 설계 CL·Re서 CD 최소화(두께하한 구속). 검증: 섹션 CD 0.0187→0.0132
      (−29%), L/D 62→88. 크로스체크(3D는 카탈로그 유지).
- [x] **C6. 다목적 파레토**(`pareto.py`): 가중치 심플렉스 스윕→검증된 DE 재사용→호버·순항·MTOW
      비지배집합. 각 점이 비행가능 설계. generate thorough서 pareto.csv 출력.
- [x] **web-free 산출**(`generate.py`): `python generate.py`로 STEP/STL/PDF2종/BOM/param/SUMMARY/viewer.html
      /analysis_report.pdf 일괄생성(트리거 불필요). SUMMARY에 B+C1~C6 결과 전부 기입.
- [x] **오프라인 3D 뷰어**(`build_viewer.py`): STL→자기완결 WebGL2 viewer.html(더블클릭 회전/줌/이동).
- [x] **비행동역학 분석 리포트**(`analysis_report.py`): 전이궤적(틸트·속도·추력·전력)+돌풍응답(하중배수
      시간이력·엔벨로프) A4 4패널 PDF. 육안검사 통과.
- [x] **하드닝 패스**: (1) 전체 파이프라인 end-to-end 클린(exit0, 8산출물) (2) SUMMARY에 B+C1~C6 통합확인
      (3) 세션내 XFOIL 2D CFD 실행→NeuralFoil 2%내 일치(교차검증) (4) STL 3D렌더 육안검사(일관형상)
      (5) **신규 7모듈 코드리뷰: 확정버그 0**(전 공식 문헌대조+수치검증) — rho float() 관례정리만 반영.
- 테스트 28→36종. B+C1~C6+분석리포트 각 모듈 테스트 추가. 전 36종 통과.

### 최근 세션 (2026-07-10) — 검증·형상·아키텍처 강화
- [x] **전이 코리도**(flight.transition_corridor): 속도별 추력벡터 T=hypot(W−L,D) 스윕으로
      나셀 틸트 스케줄·전이완료속도·추력/전력 여유 산출 (ArduPilot Q_TILT용). go/no-go+그래프
- [x] **배터리 C-rate 점검**(flight.battery_power_check): 에너지뿐 아니라 호버/이륙 전류 검증
- [x] **몸통 형상 공식화**: 손튜닝 11점 → Haack 급수(LV-Haack C=1/3, 최소항력/부피) + 원형단면(W/H=1)
- [x] **몸통-꼬리 연결**: 일정관 → 테이퍼 콘(보트테일 폐합, 반각 ~1°)
- [x] **손튜닝 제거**: 전이 계수 4개→물리 스윕, 정지로터 항력→Cd·solidity·disk, 전이CD0→순항서 역산
- [x] **#3 구조 복합단면**: PLA셸+카본스파 EI분담 + FDM 강도감쇠(0.55) → SF 3.8→2.16(현실적)
- [x] **#2 단일소스 상수**: CARBON_SPAR_DIAMETER_MM·X_AC_MAC_FRAC를 config로 통합(공력·CAD·구조 동기)
- [x] **도면 솔리드 투영화**: 3-뷰+부품4장을 실제 솔리드 정점(tessellate) 볼록외곽 투영 → 도면=모델
- [x] **STEP 별도 바디**: 전체 모델(13부품/34바디)을 STEP로 → Fusion서 개별 숨김/삭제
- [x] **조종면 3D+트림**: 에일러론·엘리베이터·러더 별도 절개 + 순항 트림각(AVL) + 조종효과(AVL)
- [x] 외부 슬링 적재 옵션·카본 숨김 채널(끝막음)·날개뿌리 페어링(6%)·STL 촘촘화(64각형)·죽은코드 정리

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

- [x] **v2.0 군납급 완성도 (자율 개선 세션)**:
      · 통합 3D 모델 — 꼬리붐(동체↔꼬리 연결), 매끈한 11점 유선형 동체, 단일 워터타이트 fuse 옵션
      · **무게·균형(W&B)** — 부품 질량분포로 실제 CG 계산, 배터리 트림 가능성 검사(균형 경고)
      · **로터-날개 다운워시** — 기하 겹침 기반 물리모델(상수 1.05 대체)
      · **하드 제약** — 구조 안전율≥1.5 + 무게균형을 최적화가 강제(검증: SF 1.58)
      · **입력 검증 + 예외 강건성** — 잘못된 입력에 명확한 오류, 크래시 방지
      · **부품 제작도면** — 날개·붐·동체·꼬리 검정선 4시트 + 검정선 조립 3면도
      · 자체검증(렌더→비판확인→확정) 프로세스로 진행

- [x] **비행 적합성(flight-worthiness) 완성 — "ALL SYSTEMS GO"**:
      · 조종면(에일러론·엘리베이터·러더) + 서보 토크 **힌지모멘트 공식**(H=Ch·q·S·c) 산출
      · 호버 T/W≥2 제어여유·디스크로딩 검사, 로터 음향(팁마하 저소음)
      · 날개 스파 튜브채널(카본로드 정렬·보강), **부품별 워터타이트 STL 베드분할 ZIP**(바로 프린팅)
      · 설계요약 go/no-go 6항목, 부품도면 조종면 힌지선, BOM 서보·스파, ArduPilot 서보매핑
      · **검증: 최적화 설계가 성립·구조SF1.58·균형·정적여유15%·호버여유·조종면 전부 PASS**

### 나사급 소프트웨어 큐 (2026-07-19) — "전부 ㄱ" 승인, 순차 구현 중
사용자 승인 플로우(HARNESS: Planner→승인→Generator→Evaluator)로 7항목 큐 진행:
- **연속난류 Dryden PSD**(`turbulence.py`, b7ea10d): MIL-HDBK-1797 수직 Dryden, PSD 적분=σ_w²
  검증(2%내), RMS 하중 σ_n 폐형=수치(<1e-4), 플런지 완화 0.445. moderate 3σ에서 n=4.8(한계 3.5
  초과 — 정직한 스크린). 9테스트.
- **CG/적재 엔벨로프**(`cg_envelope.py`): 적재상태 스윕(payload 투하/위치공차·배터리 공차,
  배터리는 제작시 위치 동결), SM 밴드 [0.05,0.25] 채점. `layout._weight_balance` 컴포넌트
  재사용(단일소스, layout에 components 노출 추가). **진짜 발견: payload(2kg 전방) 투하 시 CG
  22mm 후방 → SM 0.0499로 안정성 바닥(0.05) 하향 돌파** — binding case, 상수조정으로 안 가림.
  5테스트. generate에 CG envelope 라인 추가.
- **배터리-미션 결합**(`battery_mission.py`, 49394cb): 세그먼트별 2차 전압강하+0-D 열 적분.
  **발견: 착륙호버(저SOC) 전류 +20%**(37.9→45.6A, 같은 935W) — 정전압 모델이 못 보는 바인딩.
- **피로수명**(`fatigue.py`, bd0248e): ASTM E1049 rainflow(레퍼런스 벡터 재현), Ezeh&Susmel
  2018 PLA S-N(k=5.5, as-printed), Goodman+Miner. 돌풍-피로임계 ~183h(대진폭 빈 지배).
- **Pitt-Peters 동적유입**(`dynamic_inflow.py`, 7428a81): 행렬방정식 유도 tau=4R/(3pi v_h),
  M11 문헌 분기 양쪽 명시. tau=23ms vs spool 100ms → 유입 부차적(정직한 음성결과).
- **모델형식 UQ**(`model_form.py`, 7428a81): 방법간 불일치+XV-15 앵커 분야별 밴드.
  **발견: 플러터 전형단면 68 vs 모달 p-k 125 m/s = 공탄성 모델형식 59%**(판정은 강건, 값은 모델의존).
- **다운워시/파운틴**(`download_model.py`): Felker&Light 1988·McVeigh V-22·Potsdam 2002 근거,
  q_wake=T/A 유도, CD 0.65 clean/0.50 flap, 파운틴 +3%T(centerline 검출). **XV-15 앵커 11.4%
  ∈ 10-15% 밴드**, 레퍼런스 쿼드 2.5%(날개가 후류 밖 — 형상 이점 정량화). 하위호환 불변.

### 100% 캠페인 (2026-07-19 후반) — Top-10 실행
- 조사: 소프트웨어 천장 ~78%(docs/RESEARCH_SOFTWARE_CEILING.md, 7009B 전문 인용).
- #4 PIRT + #9 홀드아웃 프로토콜(fe17a45). #1 마이닝: TRAM/XV-15/JVX/UIUC — 57점 곡선검증
  (JVX 표-정확 -0.9%!), COTS 고피치 프롭 도메인 경계 발견(+0.42 FM), 로터 밴드 3→6% 정직 확대.
- CG 결함 근본수정: 투하 payload를 CG로(afef161) — SM -0.13 불안정 해소.
- #2 MMS: 빔 FEM 관측차수 2.00=예상 + 절점 초수렴 기계정밀(0f7965f); 검증 스위트 2부 —
  CLT 불변량·훨적분 2차수렴·BEMT 극한/클램프 잡음(6e41c23).
- 문서: HANDOFF_AI.md(교훈·팁·레시피 — 다른 AI 인수인계), DATA_MINING_*.md 2건.
- 진행중: TM-89419(JVX+날개 다운로드) 마이닝 에이전트.

### 100% 캠페인 완결 (2026-07-19 심야) — Top-10 9.5/10
- #7 AGARD 445.6: 전부 표-정확 마이닝(발견: '표준' 주파수=FE 계산값, M=.338=model4) →
  p-k 무튜닝 밴드 **INSIDE ×2 + 주파수 ~1Hz**(방법검증, PIRT 플러터 ●●●→●●).
- #8 p-box: 코너로직 1e-12 증명, **P[SF<1] 점값 1.3e-6 vs 정직구간 [2.6e-16, 2.0e-2]**.
- #6 DUST: Windows 미지원→Docker 관통(dust:0.8.2b), simple_wings 스모크+**robin 840스텝 완주**.
- #3 JOSS: 정직판 드래프트(docs/PAPER_JOSS_DRAFT.md; paper_draft.md 날조수치 경고).
- #10: 7009B 스코어카드 갱신 + 모든 SUMMARY에 신뢰성 선언 부착. TM-89419 정독(D/T 1차 확인,
  기법간 계통차 0.02-0.03, JVX Mtip.60 11/11) → 곡선검증 **31/38 VALIDATES**.

### 형상 조화 감사 (2026-08-07) — 미학 불만이 실결함 3개를 끌어냈다
사용자 지적: "꼬리·본체·날개 조합이 조화롭지 않다". 눈으로 본 불만을 **수치 게이트**로 바꾼 결과
(src/tiltrotor/proportions.py 신설, 12개 비율 + 근거 등급 + 사유명시 수용), 12개 중 4개가 밴드 밖이었고
그 추적에서 **미학이 아닌 결함 3건**이 나왔다.

- **[결함] 동체가 자기 탑재물을 못 담았다.** 사이징은 필요부피의 상자(L×W×H)를 풀었는데 실제로 만들어지는
  솔리드는 Haack 회전체라 그 상자의 **53.8%**만 채운다. PACKING_MARGIN 1.4를 곱해도 1.4×0.538=**0.75**,
  즉 **탑재물의 75%밖에 못 들어갔다.** 프로파일을 layout.py로 단일소스화하고(solid.py가 import) 형상계수로
  나누도록 수정 → 포드 618×92 → 762×113. 대가는 정직하게 **MTOW +9.2%** (구 4.68kg은 실재하지 않는 기체였다).
- **[결함] 로터 횡위치가 최소간극 그 자체였다.** boom_y = 동체폭/2 + R + 간극 — 제약을 설계값으로 쓴 것.
  26% 반스팬은 아무도 고르지 않았고 포드 폭이 정했다. 날개 나셀 관례(0.30~0.40)의 **하단 0.32**로 설계값화하고
  훨플러터 여유가 1.21배뿐이라 하단을 고른 이유를 명시. proportions.bound_driven()이 이 안티패턴을 일반 탐지한다.
- **[결함] 단주기 추출기가 개선을 만나면 0을 반환했다.** 피크 개수 세기 방식이라 **감쇠가 좋아져 오버슈트가
  줄면 실패**한다 — 미익 AR 4→6(Cmq +17%)만으로 ω가 10.5 → **0.0**. 전 샘플 2차 ODE 최소제곱 적합으로 교체하고
  **합성신호로 정답 대조**(참 ω=8.000 ζ=0.150 → 추출 7.879/0.150). 부수 확인: 실제 기체 감쇠는
  구 추출기가 말하던 ζ 0.086이 아니라 **0.41**이었다(5배 과소평가).

**미익 확대는 측정 후 기각했다.** V_H를 규약(0.5~1.0)으로 올리는 안을 구현·실측: MTOW +2.2%,
순항 L/D 14.7→13.8(−6%), **CAP 25.8→34.6으로 악화**(이 기체는 과감쇠가 아니라 과민피치가 문제라 규약의
논리가 거꾸로 적용된다). VTOL은 이륙 회전도 없어 규약의 두 동인이 모두 부재 → **적용하지 않고 사유를 기록**.
대신 비용 0인 경로로 조화를 잡았다: 미익/핀 AR이 서로 무관하게 정해져 핀이 미익 스팬의 0.85였던 것을
AR_h 4→6, AR_v 1.5→1.0으로 교정(면적 불변) → **핀/미익 0.853→0.569**, 미익스팬/주익 0.158→**0.203**.
미익 스팬비 밴드 자체도 정정했다: b_h/b_w = √(AR_h·V_H/(f·AR_w))로 **고AR 날개는 기하학적으로 미익이 작다**
— 경비행기 밴드(0.30)를 12-AR 날개에 들이대는 게 잘못이었다.

결과: 비례 12개 중 **10개 밴드 내 / 2개 측정근거 명시 수용 / 미설명 0**. 게이트는 SUMMARY에 상시 출력되고
tests/test_proportions.py가 래칫으로 고정한다(미설명 위반 0 유지).

**핀 테스트 2건도 함께 정정.** MTOW를 4.377kg 리터럴로 박아둔 회귀 테스트는 정당한 설계 변경마다
실패하는 장치였다 — 두 경로(결정론 vs 강건) 사이의 **관계**를 검사하도록 교체. 밀도고도 테스트의
10.5C 임계값도 그리드에서 유도하도록 바꿔 하드코딩 스테일을 제거했다.

### 조합 근거 확립 (2026-08-28) — 날개+몸통+꼬리를 따로 보던 것을 합쳤다
사용자 요구: "각 부위 조합의 논문·근거를 확실히 해서 진짜 날릴 수 있게". 조합 효과를 뒤지자
**단일 부품 검사로는 절대 안 잡히는 결함 2건**이 나왔다. 둘 다 보고 숫자를 낙관 쪽으로 틀고 있었다.

- **[결함] 중립점에 몸통이 없었다.** np = x_ac + V_H·k, 즉 **날개+꼬리만**. 몸통은 받음각에서
  불안정 커플(Munk, NACA TR-184 1924)을 내는데 계산에 아예 부재했다. 신설 stability_buildup.py로
  Munk 커플(체적 기반, 겉보기질량계수 k2-k1)과 **USAF DATCOM 다운워시**(구식은 원거리 극한
  2·CLα/πAR라 꼬리 위치를 몰랐다 — 꼬리를 옮겨도 다운워시가 안 변했다)를 넣었다.
  결과: **주장 안정여유 0.150 → 실제 0.115** (몸통이 −3.5%p, DATCOM 다운워시가 추가로 깎음).
  미익을 진짜 여유 0.15를 맞추도록 재사이징 → V_H 0.231→0.297, 미익 스팬 354→437mm.
  Munk 평면형은 후미 동체가 다운워시에 잠긴 안정화분을 버리므로 **보수측**이며, 그 사실을 명기했다.
- **[결함] 피로가 61배 밴드 위에서 단일값으로 보고되고 있었다.** turbulence.py는 준정상(완화 없음)과
  플런지 완화 두 σ_n을 다 계산하는데, fatigue.py는 **말없이 보수값만** 썼다. 피로손상이 응력^5.5라
  σ 비율 2.1배가 수명 61배가 된다: **236h(보수) ~ 14,279h(완화)**. 즉 "돌풍 피로가 치명적"인지가
  명시 안 된 모델 선택 하나로 뒤집힌다. 한쪽을 고르는 대신 **밴드를 보고**하도록 바꿨다
  (기본은 보수측 유지 — 조용히 쉬워지지 않게). 어느 쪽도 완성이 아니다: 준정상은 실제로 받는
  플런지 완화를 버리고, 동적값은 고주파 Sears 롤오프가 없다. 해소는 비정상 돌풍 공력이지 기본값 선택이 아니다.

**설계점**: 사용자 지정 스팬 2.0m 고정, 페이로드 2.0kg(구호품 1kg의 2배 여유), 체공 70분에서
**MTOW 6.48kg** — 항공안전법 3종 상한(7kg) 안. 날개하중 18.7 kg/m²는 여전히 낮아 돌풍 감도가 남는다.

## 하고 있는 일
- 캠페인 종료 시점. **~77%(시뮬-인정), 천장 ~78%** — 소프트웨어 도달점 실질 도달.
- 후속 세션 큐(HANDOFF_AI.md): DUST 자체 틸트케이스(전환코리도 교차검증 — 마지막 ●●●),
  robin vs 발표데이터 정량대조, MMS 전 솔버 확장, JOSS 투고(인간 리뷰), CONDUIT 경계.

## 향후 과제 (범위 밖/후속)
- 무게모델 실측 캘리브레이션(현재 보수적), 플라잉윙 config, 연성 공력-구조 최적화
- 완전 BEMT 블레이드 설계, 천이 전구간 스윕, 단일소스 기하 아키텍처
- 2D SU2 RANS 검증(랩탑 가능), 필렛 3D RANS 최적화(클라우드)
- CAD급 도면(FreeCAD TechDraw), OpenVSP 연계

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
