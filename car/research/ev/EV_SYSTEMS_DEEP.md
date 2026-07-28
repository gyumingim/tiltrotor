# EV 시스템 심층조사 (유성·차동·통합) — 공식·수치·출처

**작성** 2026-07-28 자율세션. 실차 시스템 재현용. 측정/추론 구분.

## 1. 유성기어 (자동차 유성/EV 감속기)
- 메싱 `Zr = Zs + 2 Zp`. 비율(링고정,sun입력,carrier출력) `i = 1 + Zr/Zs`.
- **조립조건** `(Zs+Zr) mod N == 0` (등간격 N유성). — [KHK](https://khkgears.net/new/gear_knowledge/gear_technical_reference/gear_systems.html)
- **무충돌(인접유성)** `(Zs+Zp)·sin(π/N) > Zp+2`.
- 내접기어 간섭: 트로코이드 회피 `Zr−Zp > 9`, 트리밍 회피 `Zr−Zp ≥ 8~10`. — [Gear Solutions/KHK](https://khkgears.us/media/beqhhrye/gear-solutions_khk_internal-ring-gears-design-and-considerations.pdf)
- 내접 치수(부호반전): `da_ring=d−2m(ha*−x)`(팁 안쪽), `df_ring=d+2m(ha*+c*+x)`(뿌리 바깥).
- **단일단 실용 3~5:1**. 고비율/N4는 유성충돌 → 2단 필요. 부하분담계수 Kγ≈1.1~1.3.
- ISO 6336 굽힘: `σF=Ft/(b·mn)·YFa·YSa·Yε·Yβ·KA·Kv·KFβ·KFα`. 접촉(피팅) `σH=ZE·ZH·..·√(Ft/(b·d1)·(u+1)/u·..)`.
- **실차 감속비**: Tesla M3 9.03:1(2단 평행축 헬리컬), Bolt 7.05, Leaf ~8.19(17→32→17→75T, 중심거리 77mm, 링Ø205), i3 9.67, ID.3 ~10, **대부분 평행축 헬리컬(유성 아님)**. 유성은 Taycan 2단/Prius 파워스플릿(sun30/ring78/planet24)/ZF 대형 e액슬. — [InsideEVs](https://insideevs.com/news/518692/tesla-model-3y-drive-units/), [300mpg Leaf](https://300mpg.org/2020/03/17/nissan-leaf-transmission-tear-down/)
- **우리 채택 이유**: 전부 PLA라 부하분담 필요 → 유성 채택(실차 관행과 다르나 PLA 제약상 정당).

## 2. 차동 (개방 베벨)
- 운동학 `ωL+ωR=2ωc`, 토크 50/50(스파이더 자유회전 -> 양측 접선력 동일).
- **Gleason 직선베벨 기하**(Σ=90°): 피치콘각 `δ1=atan(Z1/Z2)`, `δ2=90−δ1`. 콘거리 `Re=d2/(2·sinδ2)`. 이폭 `b≤Re/3`. 장단addendum `ha2=0.54m+0.46m/(Z2/Z1)²`, `ha1=2m−ha2`. 이끝Ø `da=d+2ha·cosδ`. — [KG Gears Gleason PDF](https://www.kggear.co.jp/en/wp-content/themes/bizvektor-global-edition/pdf/9.6_Calculation-for-Gleason-system-Straight-bevel-gear_TechnicalData_KGSTOCKGEARS.pdf)
- CAD 레시피: 콘 apex를 축교점에, 백콘 평면에 등가스퍼(가상잇수 `zv=z/cosδ`) 인볼류트 치형 생성, 힐→토 선형축소(모듈 `m_toe=m(Re−b)/Re`) 로프트.
- 잇수: 스파이더(피니언) 10T·사이드 14T 표준(또는 10/16). 제약 `Nside+Npinion<19`, `|Nside−Npinion|≤3`. 언더컷 회피 낮은잇수엔 22.5°/25° 압력각.
- 스파이더 2개(경하중)/4개(중하중). 강도: 평균반경 Lewis `σ=Ft/(b·m_m·Y)`, `Ft=2T/d1`, Kv=6.1/(6.1+V).
- 부품: 케이스(캐리어)+사이드기어(축스플라인)+스파이더(십자핀)+스러스트와셔. 백래시 0.003~0.005in.

## 3. 시스템 통합 / 재현
- 표준 체인: `배터리→인버터→모터→단속감속기→차동→반축(CV)→허브→휠`. 단속(1단) 고정비.
- 패키징: 오프셋 평행축(Leaf) / 코액시얼 / 인휠. **3-in-1 e액슬**(모터+인버터+감속) 통합. 우리 스케일 최적 아날로그 = **골프카트 트랜스액슬**(감속+차동+반축 1하우징).
- **코너모듈**(스프렁/언스프렁 경계): 업라이트(너클)에 허브베어링+캘리퍼+스티어링암+컨트롤암. 서스: MacPherson(경량) vs 더블위시본(정밀).
- **PLA/TPU 실현성(실측)**: 🟢 바디·브라켓·TPU부싱. 🟡 업라이트/하우징(금속인서트). 🔴 **기어·차동·CV·반축·스프링·댐퍼·로터·캘리퍼·베어링·림**(프린트 기어 이론강도 25~35%만, 층분리; CV는 50W/2000rpm만). — [ETASR 기어마모](https://etasr.com/index.php/ETASR/article/view/7113), [Hackaday CV](https://hackaday.com/2019/09/02/misuse-this-part-to-attach-3d-printed-stuff-to-a-shaft/)
- **설계도구 선례**: OpenLAP(Vehicle/Track/Drag/Lap 4모듈 분리) — 성능시뮬 계층 구조 참고.

## 결론 (정직)
전부 PLA 구동계는 실측상 연속주행 부적합(기어 25~35% 강도). 우리 도구는 **저속·단발 검증 + 전류제한** 전제로 PLA 치수를 정직하게 산출. 실주행 원하면 최종단 금속 or 골프카트 트랜스액슬 구매가 정답(도구가 그 트레이드오프를 수치로 제시).
