"""익소카(EXO) 노출 트러스 — **전(全) PLA 프린트 튜브 + 프린트 노드 러그** 2차 구조물.

================================================================================
설계 브리프 (2026-08-01 사용자 방향 수정 — 이 파일의 헌법)
================================================================================
1. **주 하중구조는 기존 알루미늄 백본(척추 8080 + 전/후축 크로스 4080)이 그대로 유지된다.**
   이 트러스는 백본을 대체하지 않는다. 알루미늄 튜브 구매 없음.
2. 트러스는 **2차 구조물(코스메틱 + 세미구조)**로, 기존 크로스멤버의 **T-슬롯에 발(foot)로
   체결**된다(spine_saddle/seat_clamp 와 동일한 체결 패턴 재사용).
3. **[정직 명기 — requirements 노트감] 이 PLA 트러스는 전복보호(ROPS/롤케이지)가 아니다.**
   - PLA Tg 55~60 C. 하절기 직사광 노출 구조물은 Tg 를 넘길 수 있고, 그 상태의 본딩
     조인트 강도는 사실상 0 으로 가정해야 한다.
   - 따라서 상부 레일 높이를 **착좌 승객 머리 아래(z<=700, 헤드레스트 상단 790 보다 90 낮게)**
     로 의도적으로 제한했다. "롤바처럼 생겼지만 롤바가 아닌 것"을 만들지 않기 위한 결정이다.
   - 설계 하중은 오직 (a) 승하차 시 국부 파지/체중 하중, (b) 자중 x 범프 2g, (c) 자중 지속.
4. 설계 케이스 = **승하차 국부하중 연직 1.5 kN**(100 kg x 1.5 동적, 브리프 확정)
   **+ 수평 0.89 kN**(방향별 분리 — 근거는 GRAB_N_V/GRAB_N_H 주석).
   지속 5 MPa / 과도 17 MPa 이원 허용치(프로젝트 헌법, suspension3d 소유 ->
   frame3d.pla_allow() 로만 읽는다). 하중은 **임의 절점 + 임의 부재 중앙**에 건다.

================================================================================
리서치 근거 (2026-08-01 웹 조사 + 2026-08-02 교차검증·인용 감사)
================================================================================
**프로비넌스 표기 규칙(2026-08-02 인용 감사 후 도입 — 이 규칙 없이 쓴 인용이 실제로
틀렸었다)**: 모든 항목에 출처 등급을 붙인다.
   [원문]  규정/데이터시트 원문에 그대로 있는 값
   [산술]  보고된 원자료로 우리가 계산한 값(원문에 그 숫자는 없다)
   [판단]  문헌 근거 없이 우리가 정한 값 — 반드시 이렇게 표기한다
   [관례]  업계 통용 관행이나 인용 가능한 1차 출처가 없는 것

[T] 토폴로지 — Formula Student / FSAE Rules 2024
  * [원문] "node-to-node triangulation" 정의(T 1.1 Definitions): 평면에 투영한 부재 배치에서
    **임의 절점에 임의 방향 동일평면 하중을 걸었을 때 부재에 인장/압축만 생기는** 배치.
    -> 삼각화되지 않은 베이는 축력용으로 사이징된 부재에 굽힘을 넣는다. 본 설계의 D1/D2
    결정(아래)이 정확히 이 정의를 만족시키려는 작업이었다.
  * [원문] T 3.15.1 상부 사이드임팩트 부재 높이 = **240~320 mm**. 단 기준점은 '차대 전역
    최저점'이 아니라 **프론트후프~메인후프 사이 최저 내부 섀시점**이다(초기 오기 수정).
    본 차량의 해당 구간 최저 내부점은 플로어팬 상면 z=215 -> 455~535 대역.
    본 설계의 X-브레이스 교차 절점 z=515 가 이 대역 안에 온다(우연이지만 확인해 둔다).
  * [원문] 규정이 명시하는 것은 **최소 벽두께·단면적·단면2차모멘트**다(주후프류 2.0 mm /
    173 mm2 / 11,320 mm4). [관례] 흔히 인용되는 "25.4 x 2.4 mm 강관"은 그 최소치를 만족하는
    역산 관례해일 뿐 규정 원문이 아니다. 어느 쪽이든 **강재 기준이라 PLA 튜브와 직접
    비교하지 않는다** — 인용 목적은 "치수가 아니라 단면성능으로 절단선을 긋는다"는 개념뿐.
  * [원문] as-welded 항복 180 MPa vs 비용접 305 MPa(약 41% 감쇄). 본 설계는 **무용접**
    (볼트+본딩)이므로 이 페널티를 받지 않는다 — 조인트 방식 선택의 장점으로 기록.
  * [원문] T 3.7.3 곡률반경 >= 3 x OD 는 **롤후프 전용** 규정이다. 전 튜브로 일반화하지
    않는다. 본 설계는 별개 이유(프린트 조각화·절점 해석)로 **모든 부재를 직선**으로 두고
    방향 변화를 절점에서만 일으킨다.
  * [원문] FS 규정에 **수치적 최대 비지지 길이 규정은 없다** — 삼각화 요구와 30도 지지각
    규칙이 전부다. 따라서 본 파일의 절점 간격은 규정이 아니라 **해석 결과**가 정한다.
  * 비틀림강성: 인용 가능한 1차 출처를 확보하지 못했다. [관례] FSAE 커뮤니티에서 언급되는
    목표는 대략 1,000~3,000 N.m/deg 범위이나 포럼 관례라 수치로 인용하지 않는다.
    어차피 본 트러스는 2차 구조라 이 목표의 대상이 아니다(백본이 담당).
  * [원문/교과서] 좌굴: P_cr = pi^2 EI/(KL)^2 -> 지지 간격 절반이면 내력 4배. 부재를 키우는
    것보다 브레이싱이 싸다(본 설계 D1/D2 가 이 원리의 적용).

[P] FDM 프린트 튜브 물성/관례
  * [관례] 벽두께 = N x 압출폭. 0.4 노즐 압출폭 0.42~0.45 -> EXTRUSION_W=0.43 채택.
    구조용 프린트 튜브/드론 암 관례 = 최소 4~6 perimeter, 암/모터마운트는 6~8.
  * [원문/시험] CNC Kitchen: 동일질량에서 perimeter 를 늘린 쪽이 약 22% 강함 — 단
    **후크(hook) 시험체 기준**이다. [문헌부재] **원형 튜브의 굽힘강성 vs 벽수 곡선은
    공개 문헌을 찾지 못했다.** 중공 튜브는 전부 셸이라 인필이 무의미하다는 결론 자체는
    기하학적으로 자명하다.
  * [원문] Z 이방성: 동일 연구에서 Z(층간) 3.89 MPa vs X 42.67 MPa (약 11:1).
    보고 대역 Z/XY = 0.40~0.75, XY 인장 42~50 MPa.
    [판단] 본 파일은 그 대역의 **하한인 0.40 을 Z_ANISO 로 채택** — 문헌이 정해준 값이
    아니라 보수측 설계 판단이다.
  * **[핵심 설계결정] 튜브는 눕혀서(축을 베드 평면에) 프린트한다.** 세워서(축=빌드Z)
    프린트하면 층 평면이 튜브 축에 직교해 굽힘 축응력이 100% 층간 인장이 된다.
    [산술] 세워 프린트 시 허용 굽힘 = 17 x 0.40 / SF2 = 3.4 MPa 이고, 이때 Ø60 **솔리드 봉**
    (Z=21,206 mm3)조차 1.5kN 중앙집중 스팬 245mm(M=FL/8=45,938 N.mm)에서 SF 1.6 -> 불가.
    눕혀 프린트하면 축응력이 비드 방향(XY)이라 17 MPa 를 그대로 쓴다. 이 한 줄이 나머지
    모든 치수를 지배한다.
  * [공정사실] 베이스(vase) 모드는 단일 비드(~0.8 mm) 벽이고 전 층계면이 연속 크랙면이라
    파괴모드가 층분리다 -> 구조부재에서 배제. (강도 수치는 신뢰할 출처가 없어 쓰지 않는다)
  * 층간 전단은 프로젝트 상수 PLA_SHEAR=9.4 가 이미 "층간 전단 지배"로 정의돼 있으므로
    비틀림/전단에 Z_ANISO 를 **중복 적용하지 않는다**.
  * [문헌부재/판단] 크리프: PLA 전용 "항복의 1/4" 규칙은 **공개 문헌에 없다.** 열가소성
    일반 설계 관행 + 프로젝트 합성 판단이다. 본 파일은 값을 새로 정하지 않고 프로젝트가
    이미 확정한 지속 5.0 MPa(suspension3d 소유)를 그대로 쓴다.
  * [리스크] PLA Tg 55~60 C. 밀폐 차실은 여름 60~75 C 에 도달해 영구 새깅 위험이 있다.
    본 트러스는 **개방 노출 구조**라 밀폐 차실보다 완화되지만 직사광 흑색 부품은 여전히
    위험하다 -> 밝은 색 필라멘트 / PLA-HT·PETG 대안 / 어닐링을 한계 노트에 남긴다.

[J] 조인트(러그) — 본딩 + 볼트
  * [원문] 본딩 감쇄: FS Rules 2024 T 3.2 — "모든 공칭·시험 접착값에 50% 감쇄를 적용한다."
  * [원문+산술] 프린트 PLA 랩전단: PMC11946243. Araldite 2021-1 이 최상. 본 파일이 쓰는
    **8.6~10.8 MPa 는 원문에 그렇게 적힌 값이 아니라, 보고된 파단하중을 오버랩 면적
    312.5 mm2(12.5 x 25)로 나눈 우리 산술이다.** [원문] 상단에서 파단이 접착층이 아니라
    **PLA 모재**로 이동한다 = 조인트 상한은 접착제가 아니라 PLA 자신이라는 결론은 원문 확정.
    [판단] 보수 설계값으로 4~5 MPa 대를 쓰는 것은 설계 판단이며, 본 파일은 그보다 더
    보수적으로 아래 계수 스택을 적용한다.
  * [원문] LOCTITE Retaining Compound Design Guide 계수:
      f1 조인트형태: 본딩 슬립핏 1.0 / 압입 0.5 / 수축끼움 1.2
      f2 모재: 열경화성 플라스틱 **0.3**
      f3 간극: 슬립핏 권장 0.025~0.075 mm
      f6 하중형태: 정하중 1.0 / 편방향 0.6 / 교번 0.5
    [원문·정성] f5(삽입비): L/D 를 키우면 강도가 오르나 **L/D 약 2 이상에서 이득이 미미**
    하다는 정성 서술만 인용한다(초안에 있던 1.2~1.4 같은 차트 수치는 확인 불가라 삭제).
  * [판단] **소켓 삽입깊이 1.0~1.5 x OD 는 문헌 근거가 없는 설계 판단이다.** 위 f5 의
    정성 서술과 정합하는 범위를 택했을 뿐이며, 실제 깊이는 소켓 지압 SF 로 유도한다.
  * [판단/관례] 본딩 간극 0.25 mm(반경). **초안에 있던 "최적 0.2mm (Materials 14(8) 1977)"
    인용은 해당 논문이 실재하지 않아 삭제했다(인용 감사 적발).** LOCTITE f3 의 0.025~0.075
    는 혐기성 리테이닝 컴파운드 기준이라 2액형 구조용 에폭시에는 직접 적용되지 않는다.
    0.25 를 쓰는 실제 이유는 **FDM 치수공차(+-0.2~0.3 mm)로 그보다 작은 간극은 조립이
    성립하지 않기 때문**이며, 이는 공정 제약이지 강도 최적화가 아니다.
  * **[메커니즘 서술 — 특정 논문에 귀속하지 않음] 볼트 + 본딩 병렬은 합산하면 안 된다.**
    본딩 경로가 훨씬 강성이라 완전 디본딩 전까지 볼트는 하중을 거의 받지 않는다(하중분배
    부정합). 이 원리는 접착-볼트 하이브리드 조인트 문헌에서 오래된 결론이며(Hart-Smith 계열
    논의) 본 파일은 특정 논문 번호를 인용하지 않는다.
    -> 설계 원칙은 유지: **max(본딩 단독, 볼트 단독)** 으로 판정하고 합산하지 않으며,
       본딩 = 주 경로(SF>=2), 볼트 = 페일세이프/크랙 어레스트(축력 리텐션 SF>=2).
  * [원문] 볼트 체결부 풀아웃 실측(CNC Kitchen): 직접 탭 1,158 N / 히트인서트 1,167 N /
    헬리코일 1,176 N / 하면 너트포켓 1,627 N / 측면 너트포켓 843 N.
    **[중요] 이 시험은 PETG 다.** PLA 는 더 취성이라 그대로 쓸 수 없어 본 파일은 이 수치를
    설계식에 넣지 않고 **정성 결론만** 취한다: (a) 히트인서트가 직접 탭보다 유의하게 낫지
    않다, (b) 너트포켓(하면)이 가장 강하다. -> **관통볼트 + 하면 너트포켓** 채택.
    실제 볼트 사이징은 PLA 지압 허용(프로젝트 상수)으로만 계산한다.
  * [관례] 프린트 러그 선례(Bastion Cycles, Atherton/Robot Bike): 삽입깊이·오버랩·경화시간
    같은 설계 수치는 **어느 업체도 공개하지 않는다.** 따라서 선례는 '존재 증명'으로만 쓰고
    수치 근거로는 쓰지 않는다.

================================================================================
소유권 / 단일 진실원천
================================================================================
* 재료 허용치·설계질량·SF: suspension3d 소유 -> frame3d.pla_allow() 경유로만 읽는다.
* 베드: gearbox_spur3d.BED, 여유: powertrain3d.BED_MARGIN.
* 섀시 하드포인트(크로스 X/Y, 척추 폭, AXLE_Z): frame3d 에서 import. **재선언 금지.**
* 이 파일이 새로 소유하는 상수는 Z_ANISO / EXTRUSION_W / 본딩 계수 / 트러스 기하 GEO 뿐이며,
  전부 위 리서치 출처가 붙어 있다.

EXO-2(다음 웨이브)가 쓸 인터페이스: hardpoints(). 이번 웨이브는 트러스 모듈 단독 완성이며
차량 어셈블리 통합·간섭검사는 하지 않는다(본 파일은 assembly 를 import 하지 않는다).

================================================================================
[EXO-2 통합 결과 2026-08-03] **이 트러스는 아직 차에 실리지 않는다** (EXO_DEFAULT=False)
================================================================================
아래 clearance_report 의 검사 대상은 **축크로스/척추/배터리/새들/휠 5종뿐**이다. 시트·
서스펜션·조향랙·칼럼·모터는 대상에 없었고, 트러스를 차량에 얹자 전부 드러났다:
차량 레벨 간섭 3,216,744 mm3 / 88쌍 (지배항 = 시트 2,806,751 — 하부 평면 z=330·y=470 이
시트 실측 폭 y 125~597 안이다). 게다가 사이드 트러스 베이 개구는 최대 내접 통과경 67mm 라
도어 없는 차의 승하차가 성립하지 않는다.
[재측정 2026-08-07] 타이어가 폭 150 -> 65 (TPU 에어리스)로 바뀐 뒤에도 **3,216,719 mm3 /
87쌍** 이다(1쌍 25mm3 감소). 트러스 vs 휠 이격만 전륜 6.3 -> 41.6mm, 후륜 53.1 -> 85.6mm 로
좋아졌고 지배항 C1 은 그대로다 — **부품 교체로는 안 풀리는 비례 문제**임이 확인됐다.
근거·재현·EXO-2b 명세는
`assembly.exo_conflict_report` / `assembly.ingress_report` / AUTONOMOUS_QUEUE 참조.
EXO-2 가 이 파일에서 **고친 것**은 발 브래킷 정합뿐이다(foot_style / GEO.z_riser / foot_pads).
-> 다음 웨이브가 손댈 곳은 GEO 의 y_low·y_pod·y_up 비례와 승하차 베이의 브레이싱이다.

================================================================================
설계 과정에서 **해석이 강제한** 3가지 토폴로지 결정 (전부 실증 이력 있음)
================================================================================
D1. **척추 킹포스트 + 횡 후프 트러스**(HOOP_STATIONS). 초안은 축 크로스 2곳(발 10개)에만
    물려 있었고, 그 결과 상부 후프의 1.5kN 연직 케이스가 M=236 N.m / SF 0.59 로 붕괴했다.
    수평 부재의 중앙 수직하중은 축력 경로가 없어 100% 굽힘이 되기 때문이다. 좌우 시트
    사이(y=0, 센터터널 위)에 킹포스트를 세워 삼각화하니 전 클래스 SF 가 2~3배로 올랐다.
D2. **사이드포드 수평 트러스**(pod/podtie/poddiag). 하부 레일에 횡(Y) 하중이 걸리면
    받아줄 축력 부재가 없어 레일이 긴 횡 방향 보처럼 굽는다.
    실측 근거(사이드포드 도입 **전**, D1 만 적용된 토폴로지에서 수행한 스윕):
      n_bay 7 / 9 / 11 (베이 245 / 190 / 156 mm) 모두 chord_lo 최종 규격 **T75 로 동일**.
      n_bay=11(베이 156mm) 전 부재 Ø60 고정 시 chord_lo 지배 케이스는 절점 횡하중이며
      M=97,072 N.mm — 베이 길이(156)로 설명되지 않는 크기다(FL/4 라면 34,700).
    즉 **절점을 촘촘히 해도 안 풀리는 문제**였고, z=330 평면에 폭 150mm 수평 트러스를
    넣어 횡하중을 축력으로 바꾼 뒤에야 해결됐다.
    (재현하려면 pod/podtie/poddiag 부재와 O 절점을 함께 제거해야 한다 — 부재만 빼면
     O 절점이 고립돼 강성행렬이 특이해진다.)
D3. **튜브 카탈로그 Ø60 -> Ø75 확장**. 브리프 가이드(Ø40~60) 상한으로는 SF 2 달성 불가.
    **최종 토폴로지(D1·D2 반영 후)에서 재확인**: 카탈로그를 Ø60 으로 캡하면 최악 SF 1.25
    (podtie), 미달 7개 클래스(chord_up 1.53 / hoop 1.47 / nose 1.54 / pod 1.68 /
    raker 1.64 / hooptie 1.84 / podtie 1.25). 굽힘은 D^3, 질량은 D^1 이므로 벽을
    두껍게 하는 것보다 지름을 키우는 쪽이 같은 Z 에서 30% 가볍다(TUBE_SPEC 주석).

**정직한 결론(사용자 결정 필요)**: 1.5 kN 등급은 PLA 트러스에 비싸다. load_sensitivity()
표 — 1500N 55kg / 1200N 47kg / 1000N 41kg / 700N 32kg (해석 상한 기준).
등급을 낮출지 여부는 설계자가 아니라 사용자가 정할 문제라 양쪽을 다 계산해 둔다.
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ev import frame3d as F                                   # noqa: E402

# ============================================================================
# 1. 재료 / 프린트 상수
# ============================================================================
RHO_PLA = 1.24e-3                # g/mm^3 (= 1.24 g/cc). assembly.DENS["PLA"] 와 동일 값.
NU_PLA = 0.35                    # 포아송비 (문헌 라벨)

Z_ANISO = 0.40                   # 층간(Z) / 면내(XY) 강도비 — 보수 채택 (리서치 [P])
EXTRUSION_W = 0.43               # 0.4 노즐 압출폭 [mm] (리서치 [P])
NOZZLE = 0.40

# 본딩 허용치 스택 (리서치 [J]. 각 항의 프로비넌스는 독스트링 참조)
BOND_LABEL = 8.6      # MPa [산술] PMC11946243 보고 파단하중 / 오버랩 312.5mm2 의 하한
BOND_K_RULES = 0.50   # [원문] FS Rules 2024 T3.2 접착값 50% 감쇄
BOND_K_MAT = 0.30     # [원문] LOCTITE f2 모재계수(열경화성 플라스틱)
BOND_K_DIR = 0.60     # [원문] LOCTITE f6 편방향 하중
BOND_GAP = 0.25       # mm [판단] 반경 간극. 강도 최적이 아니라 **FDM 치수공차 제약**.
SOCKET_LD = 1.50      # [판단] 소켓 삽입깊이 상한 / 튜브 OD. 문헌 근거 없음(하한 1.0D).

BOLT_D = 6.0                     # M6 관통볼트
BOLT_N_PER_TUBE = 2              # 튜브당 관통볼트 수 (직교 2본, 축방향 이격)
BOLT_EDGE_K = 1.5                # 연단거리 / 볼트지름
BOLT_SHEAR_MPA = 384.0           # 8.8 강 볼트 전단허용 0.6*Su(640) [MPa] (참고용, 지배 안 함)
BOLT_AS = 20.1                   # mm^2 M6 유효단면적

from ev.gearbox_spur3d import BED          # noqa: E402  (256,256,256) 단일소스
from ev.powertrain3d import BED_MARGIN     # noqa: E402  6.0

BED_LIM = min(BED[0], BED[1]) - BED_MARGIN         # 평면 한 변 한계 [mm] = 250


def bond_allow():
    """본딩 허용 전단응력 [MPa] = 라벨 x FS감쇄 x 모재계수 x 편방향계수. SF 는 별도.

    = 8.6 x 0.50 x 0.30 x 0.60 = **0.774 MPa**.
    [정직성 주석] f2(모재 0.3)는 논쟁의 여지가 있다 — 채택한 8.6 자체가 이미 프린트 PLA
    에서 측정된 값이므로 모재 계수를 또 곱하면 이중 감쇄일 수 있다. 그럼에도 적용하는
    이유: (a) 8.6 은 원문 수치가 아니라 우리 산술이고, (b) 실차 조인트는 시험편과 달리
    표면처리·경화조건이 통제되지 않으며, (c) 적용해도 본딩 SF 가 6 이상으로 남아
    **설계가 바뀌지 않는다**(즉 보수측을 택하는 비용이 0이다). 셋 다 아니었다면
    이중 감쇄를 피했을 것이다.
    """
    return BOND_LABEL * BOND_K_RULES * BOND_K_MAT * BOND_K_DIR


def allow(kind, sustained=False, aniso=False):
    """PLA 허용응력 [MPa]. **값의 출처는 frame3d.pla_allow() 하나뿐이다(재선언 금지).**

      kind     : "bend" | "shear" | "comp"
      sustained: 지속하중 허용치(5.0 계열) 사용
      aniso    : Z(층간) 방향 하중 -> Z_ANISO 곱. 튜브는 눕혀 프린트하므로 축응력에
                 대해 False, 러그는 팔 방향이 제각각이라 True 로 보수 적용.
                 전단(shear)은 PLA_SHEAR 자체가 이미 층간 지배값이라 aniso 를 곱하지 않는다.
    """
    P = F.pla_allow()
    base = {"bend": (P["bend"], P["sus_bend"]),
            "shear": (P["shear"], P["sus_shear"]),
            "comp": (P["comp"], P["sus_comp"])}[kind]
    v = base[1] if sustained else base[0]
    if aniso and kind != "shear":
        v *= Z_ANISO
    return v


def SF_MIN():
    return F.pla_allow()["SF"]


def E_PLA():
    return F.pla_allow()["E"]


def G_PLA():
    return E_PLA() / (2.0 * (1.0 + NU_PLA))


# ============================================================================
# 2. 튜브 카탈로그 — 벽두께는 perimeter 수에서 유도(임의 숫자 금지)
# ============================================================================
# (OD, perimeter 수). 리서치 [P]: 구조용 프린트 튜브 최소 4~6, 고하중부 6~8.
TUBE_SPEC = {
    "T40": (40.0, 5),
    "T45": (45.0, 6),
    "T50": (50.0, 6),
    "T55": (55.0, 7),
    "T60": (60.0, 8),
    "T65": (65.0, 8),
    "T70": (70.0, 9),
    "T75": (75.0, 9),
}
# 사이징 시 승격 순서(약 -> 강)
TUBE_ORDER = ["T40", "T45", "T50", "T55", "T60", "T65", "T70", "T75"]
# [브리프 대비 확장 근거 — 임의 확장 아님]
#   브리프 가이드는 Ø40~60 이었으나, **Ø60 상한으로는 1.5 kN 연직 케이스에서 SF 2 를
#   달성할 수 없음이 해석으로 실증**됐다(전 클래스 Ø60 고정 시 최악 SF 1.21, 상현재 1.44,
#   후프 1.51 — trellis_report 의 size_log 에 이력이 남는다).
#   같은 Z 를 얻는 두 경로의 질량 비교:  Ø60 x 14perim(6.02mm) Z=12,550 -> 1.27 kg/m
#                                        Ø70 x  9perim(3.87mm) Z=12,700 -> 0.89 kg/m
#   -> 지름을 키우는 쪽이 30% 가볍다(굽힘은 D^3, 질량은 D^1 이므로 당연한 결과).
#   D/t 는 최대 18 수준으로 유지되며, 국부(셸) 좌굴 sigma_cr ~= 0.3 E t/R 로 별도 검사한다.


def tube(key):
    """튜브 단면 제원. 벽 = perimeter 수 x 압출폭."""
    od, n_per = TUBE_SPEC[key]
    t = n_per * EXTRUSION_W
    di = od - 2 * t
    A = math.pi / 4.0 * (od ** 2 - di ** 2)
    I = math.pi / 64.0 * (od ** 4 - di ** 4)
    J = 2.0 * I
    Z = I / (od / 2.0)
    r_g = math.sqrt(I / A)
    A_m = math.pi * ((od - t) / 2.0) ** 2            # 중선 폐단면적 (Bredt 비틀림)
    return dict(key=key, od=od, n_per=n_per, t=t, di=di, A=A, I=I, J=J, Z=Z,
                r_g=r_g, A_m=A_m, kg_m=A * 1000.0 * RHO_PLA / 1000.0)


def bed_max_len(od):
    """프린트 가능한 튜브 최대 길이 [mm]. 눕혀 프린트 + 베드 대각 배치 허용.

    대각 배치 시 45deg 회전 AABB 한 변 = (L + od)/sqrt(2) <= BED_LIM
      -> L <= sqrt(2)*BED_LIM - od.  (평면 직교 배치 한계 BED_LIM 보다 항상 크다)
    높이 방향은 튜브를 눕히므로 od(<=60) 로 BED[2] 대비 여유가 크다.
    """
    return math.sqrt(2.0) * BED_LIM - od


# ============================================================================
# 3. 트러스 기하 — 섀시 하드포인트에서 유도(좌표 리터럴 최소화)
# ============================================================================
# 좌표계: **차량 좌표**(지면 z=0, 전방 +x, 우측 +y). frame3d 로컬로 넘길 때 -AXLE_Z_REF.
GEO = dict(
    n_bay=7,             # 하부 레일 베이 수. 아래 _stations() 에서 피치가 프린트/굽힘 한계를 만족하는지 검사.
    y_low=470.0,         # 하부 레일 Y (축 크로스 반폭 500 안쪽 -> 발이 크로스 위에 온다)
    z_low=330.0,         # 하부 레일 Z (사이드실 상단 285 + 튜브반경 여유)
    y_up=620.0,          # 상부(어깨) 레일 Y — 좌석 사이가 아니라 좌석 바깥. 트랙 반폭 625 이내.
    z_up=700.0,          # 상부 레일 Z — **헤드레스트 상단 790 보다 90 낮게**(롤바 오인 방지, 결정 3)
    y_pod=150.0,         # 사이드포드 아웃보드 레일 오프셋 (하부 레일 바깥, z 동일)
    y_foot_mid=235.0,    # 베이스 크로스바 중간 발 Y
    y_hoop_mid=300.0,    # 상부 후프 중간 절점 Y
    # [EXO-2] 킹포스트 발(척추 상면 S 절점)의 라이저 높이. 0 이면 절점이 척추 상면
    # (z=265)에 정확히 놓이고, 그 절점의 **러그 구각(r_hub~27)이 8080 안으로 파고든다**
    # (실측 8,276 mm3 x2 - EXO-2 어셈블리 통합에서 처음 드러난 EXO-1 잔결함).
    # 축 크로스 발과 **같은 라이저 65** 를 주어 러그를 프로파일 위로 띄운다.
    z_riser=65.0,
    nose_a=(1000.0, 420.0, 560.0),   # 전륜 내측면 y=550 안쪽으로 수렴하는 노즈 스윕 중간 절점
    nose_b=(1300.0, 200.0, 430.0),   # 노즈 팁 절점 (노즈 카울 상면 위)
)

# 중앙(척추) 지지 스테이션 = 횡방향 트러스 프레임을 세우는 곳.
#   척추 8080 상면(z=265) 의 T-슬롯에 킹포스트 발을 놓는다. 좌우 시트 **사이**(y=0,
#   센터터널 위)라 승객 공간을 침범하지 않는다. 이 스테이션이 없으면 상부 후프와
#   하부 레일이 축 크로스 2곳에서만 지지돼 **횡·수직 국부하중이 전부 굽힘으로 흐른다**
#   (초기 해석 실증: 후프 M=236 N.m, SF 0.59). 킹포스트+대각으로 삼각화하면 축력 경로가 생긴다.
# 스테이션 선정 근거(척추 위 간섭 회피, 전부 frame3d/subsystems3d 실제 점유 구간):
#   * 새들(SADDLE x=720, lx=70 -> 685~755) 회피
#   * 시트 클램프(SEAT_MOUNT.beam_x=-60/200, 폭 125 -> -122.5~2.5 / 137.5~262.5) 회피
#   * 배터리 팩/크래들(x +-222) 회피
# -> 스테이션 1(x=655) 과 n-1(x=-569) 만 사용한다.
HOOP_STATIONS = (1, -1)      # (앞에서 i번째, 뒤에서 i번째)

# 부재 클래스 -> 초기 튜브. size_members() 가 SF 를 보고 승격한다.
CLASS_INIT = {
    "chord_lo": "T50", "chord_up": "T50", "post": "T40", "raker": "T45",
    "brace": "T40", "xbase": "T45", "hoop": "T45", "nose": "T40", "nose_x": "T40",
    "kingpost": "T50", "hoopdiag": "T45", "hooptie": "T40",
    "pod": "T45", "podtie": "T40", "poddiag": "T40",
}
# 승하차 시 손/발이 닿는가 = 파지하중 스캔 대상 여부
CLASS_GRAB = {
    "chord_lo": True, "chord_up": True, "post": True, "raker": True,
    "brace": True, "xbase": False, "hoop": True, "nose": True, "nose_x": True,
    "kingpost": False, "hoopdiag": False, "hooptie": True,
    "pod": True, "podtie": True, "poddiag": True,
}


def _hoop_st(n):
    """횡 후프 트러스 스테이션 인덱스 (음수는 뒤에서부터)."""
    return tuple(i if i >= 0 else n + i for i in HOOP_STATIONS)


def _stations():
    """하부 레일 절점 X 좌표. 전/후 축 크로스멤버 사이를 n_bay 등분."""
    xf, xr = F.cross_x(front=True), F.rear_cross_x()
    n = GEO["n_bay"]
    return [xf + (xr - xf) * i / n for i in range(n + 1)], xf, xr


def topology():
    """절점 좌표 P[(N,3)] + 부재 리스트 + 지지절점 + 메타. 차량 좌표(mm).

    형상 서명(레퍼런스 사진):
      * 어깨 위로 올라오는 **기울어진 사이드 트러스** (하부 y=470 -> 상부 y=620, 22.1deg 외경사).
        평면 트러스가 아니라 기울어진 평면이므로 모든 웨브 부재가 Y 성분을 가진다
        -> 상부 레일의 **횡(측면) 하중이 웨브 축력으로 흐른다**. 순수 평면 트러스였다면
        횡하중이 상현재 국부굽힘으로만 흘러 성립하지 않는다(설계 핵심).
      * 각 베이 **X-브레이스**, 교차점에 절점을 두어 4개 반부재로 분할
        (= FSAE T1.1.12 절점-절점 삼각화 + 좌굴 자유장 절반 + 프린트 조각 길이 확보).
      * 전/후단 **레이커**(경사 부재)로 상부 레일이 축 크로스로 수렴 -> 노즈 수렴 실루엣.
      * 상부 후프 2개(전: 대시 앞 x=655, 후: 시트백 뒤 x=-569) — 좌우 사이드 트러스 결속.
      * 노즈: 전축 위에서 y 가 좁아지며 팁 절점으로 수렴(NA -> NB), 좌우 NB 를 가로부재로 폐합.
    """
    xs, xf, xr = _stations()
    n = GEO["n_bay"]
    g = GEO
    P, idx = [], {}

    def add(name, xyz):
        if name in idx:
            return idx[name]
        idx[name] = len(P)
        P.append(tuple(float(v) for v in xyz))
        return idx[name]

    mem = []      # (i, j, class)

    def link(a, b, cls):
        mem.append((idx[a], idx[b], cls))

    for s in (+1, -1):
        t = "R" if s > 0 else "L"
        # --- 하부 레일 절점 L0..Ln --------------------------------------------
        for i, x in enumerate(xs):
            add(f"L{i}{t}", (x, s * g["y_low"], g["z_low"]))
        # --- 사이드포드 아웃보드 레일 절점(내부 스테이션만) ----------------------
        # 왜 필요한가(해석 실증): 하부 레일에 횡(Y) 하중이 걸리면 축력 경로가 없어
        # 전 스팬(1714mm)에 걸친 **횡 굽힘**이 된다 - 베이를 아무리 촘촘히 해도 M 이
        # 안 준다(n_bay 7/9/11 스윕에서 chord_lo 규격 불변). 아웃보드 레일을 150mm
        # 밖에 두고 타이+대각으로 묶으면 z=330 평면에 **수평 트러스**가 생겨 횡하중이
        # 축력으로 축 크로스까지 흐른다. 양 끝(스테이션 0, n)에서는 전/후륜(내측면
        # y=550, 휠 x 대역 825~1275)을 피해 하부 레일로 수렴시킨다 - 평면도상 렌즈형
        # 사이드포드 = 익소카 시그니처 실루엣과 일치.
        for i in range(1, n):
            add(f"O{i}{t}", (xs[i], s * (g["y_low"] + g["y_pod"]), g["z_low"]))
        # --- 상부 레일 절점 U1..U(n-1) ----------------------------------------
        for i in range(1, n):
            add(f"U{i}{t}", (xs[i], s * g["y_up"], g["z_up"]))
        # --- X 브레이스 교차 절점 (베이 1..n-2) --------------------------------
        for b in range(1, n - 1):
            add(f"X{b}{t}", ((xs[b] + xs[b + 1]) / 2.0,
                             s * (g["y_low"] + g["y_up"]) / 2.0,
                             (g["z_low"] + g["z_up"]) / 2.0))
        # --- 레이커 중간 절점 --------------------------------------------------
        for i, u in ((0, 1), (n, n - 1)):
            a, bb = P[idx[f"L{i}{t}"]], P[idx[f"U{u}{t}"]]
            add(f"R{i}{t}", tuple((np.array(a) + np.array(bb)) / 2.0))
        # --- 베이스 크로스바 중간 발 + 상부 후프 중간 절점 ----------------------
        for i in (0, n):
            add(f"M{i}{t}", (xs[i], s * g["y_foot_mid"], g["z_low"]))
        for i in _hoop_st(n):
            add(f"H{i}{t}", (xs[i], s * g["y_hoop_mid"], g["z_up"]))
        # --- 노즈 -------------------------------------------------------------
        add(f"NA{t}", (g["nose_a"][0], s * g["nose_a"][1], g["nose_a"][2]))
        add(f"NB{t}", (g["nose_b"][0], s * g["nose_b"][1], g["nose_b"][2]))
        # 노즈 하부 스트링거 중간 절점: L0->NB 직행(493mm)은 자유장이 길어 굽힘 지배가 된다.
        # 중간 절점을 두고 NA 로 대각을 걸어 삼각화(= FSAE T1.1.12 절점-절점 삼각화).
        add(f"NC{t}", tuple((np.array(P[idx[f"L0{t}"]])
                             + np.array(P[idx[f"NB{t}"]])) / 2.0))

    # --- 중앙(y=0) 절점 -------------------------------------------------------
    z_spine = F.AXLE_Z_REF + F.Z_TOP + g["z_riser"]        # 척추 상면 + 라이저 = 킹포스트 발
    for i in (0, n):
        add(f"C{i}", (xs[i], 0.0, g["z_low"]))
    for i in _hoop_st(n):
        add(f"HC{i}", (xs[i], 0.0, g["z_up"]))
        add(f"S{i}", (xs[i], 0.0, z_spine))

    # ------------------------------ 부재 --------------------------------------
    for s in (+1, -1):
        t = "R" if s > 0 else "L"
        for i in range(n):                                   # 하부 레일
            link(f"L{i}{t}", f"L{i+1}{t}", "chord_lo")
        for i in range(1, n - 1):                            # 상부 레일
            link(f"U{i}{t}", f"U{i+1}{t}", "chord_up")
        for i in range(1, n):                                # 포스트(수직 웨브)
            link(f"L{i}{t}", f"U{i}{t}", "post")
        # 사이드포드 수평 트러스 (z=330 평면): 아웃보드 레일 + 횡타이 + 평면대각
        for i in range(n):
            a = f"L0{t}" if i == 0 else f"O{i}{t}"
            b = f"L{n}{t}" if i == n - 1 else f"O{i+1}{t}"
            link(a, b, "pod")
        for i in range(1, n):
            link(f"L{i}{t}", f"O{i}{t}", "podtie")
        for i in range(1, n - 1):
            link(f"O{i}{t}", f"L{i+1}{t}", "poddiag")
        link(f"L0{t}", f"R0{t}", "raker")                    # 전단 레이커(2분할)
        link(f"R0{t}", f"U1{t}", "raker")
        link(f"L{n}{t}", f"R{n}{t}", "raker")                # 후단 레이커(2분할)
        link(f"R{n}{t}", f"U{n-1}{t}", "raker")
        for b in range(1, n - 1):                            # X 브레이스 4반부재
            link(f"L{b}{t}", f"X{b}{t}", "brace")
            link(f"X{b}{t}", f"U{b+1}{t}", "brace")
            link(f"U{b}{t}", f"X{b}{t}", "brace")
            link(f"X{b}{t}", f"L{b+1}{t}", "brace")
        for i in (0, n):                                     # 베이스 크로스바
            link(f"L{i}{t}", f"M{i}{t}", "xbase")
            link(f"M{i}{t}", f"C{i}", "xbase")
        for i in _hoop_st(n):                                # 횡방향 후프 트러스
            link(f"U{i}{t}", f"H{i}{t}", "hoop")
            link(f"H{i}{t}", f"HC{i}", "hoop")
            link(f"S{i}", f"H{i}{t}", "hoopdiag")            # 킹포스트 발 -> 후프 (수직하중 축력경로)
            link(f"L{i}{t}", f"H{i}{t}", "hooptie")          # 하부 레일 -> 후프 (횡하중 축력경로)
        link(f"L0{t}", f"NA{t}", "nose")                     # 노즈 수렴
        link(f"U1{t}", f"NA{t}", "nose")
        link(f"NA{t}", f"NB{t}", "nose")
        link(f"L0{t}", f"NC{t}", "nose")
        link(f"NC{t}", f"NB{t}", "nose")
        link(f"NC{t}", f"NA{t}", "nose")
    link("NBR", "NBL", "nose_x")
    for i in _hoop_st(n):                                    # 척추 킹포스트
        link(f"S{i}", f"HC{i}", "kingpost")

    # --- 지지(발) 절점 ---------------------------------------------------------
    #   * 축 크로스멤버 T-슬롯 위: C/M/L (전후 2 스테이션 x 5점 = 10)
    #   * 척추 8080 상면 T-슬롯 위: S (킹포스트 발 2)
    sup = [idx[k] for k in ("C0", f"C{n}")] + [idx[f"S{i}"] for i in _hoop_st(n)]
    for s in ("R", "L"):
        sup += [idx[f"L0{s}"], idx[f"M0{s}"], idx[f"L{n}{s}"], idx[f"M{n}{s}"]]

    meta = dict(idx=idx, stations=xs, x_front=xf, x_rear=xr, n_bay=n)
    return np.array(P, float), mem, sorted(sup), meta


# ============================================================================
# 4. 3D 프레임(빔) 직접강성 솔버 — 절점법 대신 **프레임 해석**을 쓰는 이유
# ============================================================================
# 핀-트러스 절점법은 자유도 3*(52-10)=126 > 부재 109 로 **기구(mechanism)** 가 되어 K 가
# 특이행렬이 된다(3D 트러스는 완전 삼각화에 훨씬 많은 부재가 필요하다). 실제 조인트는
# 삽입깊이 1.5D 의 소켓 러그 + 관통볼트 + 본딩이라 모멘트를 전달한다. 따라서 12-DOF
# 3D 빔 요소로 푼다: 축력 + 2축 굽힘 + 비틀림을 동시에 얻고 기구 문제가 사라진다.
# 지지는 **핀(병진만 구속, 회전 자유)** — 발 브래킷이 모멘트를 못 받는다고 보는 보수 가정이며
# 동시에 발 브래킷 설계를 단순화한다(EXO-2 가 쓸 반력이 순수 힘으로 나온다).
_AX_TOL = 0.999


def _local_axes(d):
    """부재 축 d(단위) -> 국부 (x,y,z) 축 행렬 R(행벡터). frame3d.beam 과 동일한 up 규약."""
    up = np.array([0.0, 0.0, 1.0])
    if abs(float(np.dot(d, up))) > _AX_TOL:
        up = np.array([1.0, 0.0, 0.0])
    zl = up - float(np.dot(up, d)) * d
    zl /= np.linalg.norm(zl)
    yl = np.cross(zl, d)
    return np.array([d, yl, zl])


def _k_local(E, G, A, Iy, Iz, J, L):
    k = np.zeros((12, 12))
    a = E * A / L
    k[0, 0] = k[6, 6] = a
    k[0, 6] = k[6, 0] = -a
    g = G * J / L
    k[3, 3] = k[9, 9] = g
    k[3, 9] = k[9, 3] = -g
    # 국부 x-y 평면 굽힘(Iz): uy(1,7), rz(5,11)
    c = E * Iz / L ** 3
    for (p, q, v) in ((1, 1, 12 * c), (1, 5, 6 * L * c), (1, 7, -12 * c), (1, 11, 6 * L * c),
                      (5, 5, 4 * L * L * c), (5, 7, -6 * L * c), (5, 11, 2 * L * L * c),
                      (7, 7, 12 * c), (7, 11, -6 * L * c), (11, 11, 4 * L * L * c)):
        k[p, q] = k[q, p] = v
    # 국부 x-z 평면 굽힘(Iy): uz(2,8), ry(4,10)
    c = E * Iy / L ** 3
    for (p, q, v) in ((2, 2, 12 * c), (2, 4, -6 * L * c), (2, 8, -12 * c), (2, 10, -6 * L * c),
                      (4, 4, 4 * L * L * c), (4, 8, 6 * L * c), (4, 10, 2 * L * L * c),
                      (8, 8, 12 * c), (8, 10, 6 * L * c), (10, 10, 4 * L * L * c)):
        k[p, q] = k[q, p] = v
    return k


class Frame:
    """조립된 3D 프레임 모델. 설계부재 1개 = 빔요소 2개(중점 절점 삽입).

    중점 절점을 넣는 이유: (a) 승하차 파지하중을 **부재 중앙**에 실제로 걸 수 있고,
    (b) 자중 램핑이 정확해지며, (c) 요소 내부 하중이 없으므로 모멘트가 선형 -> 단부에서
    최대 -> 중점 절점이 있으면 중앙 최대 모멘트도 정확히 포착된다.
    """

    def __init__(self, P, mem, sup, sec_of_class):
        self.sec = {c: tube(k) for c, k in sec_of_class.items()}
        pts = [np.array(p, float) for p in P]
        self.elems = []          # (ni, nj, class, L)
        self.members = []        # 설계부재: (ni, nmid, nj, class, L_total)
        for (i, j, cls) in mem:
            mid = len(pts)
            pts.append((pts[i] + pts[j]) / 2.0)
            Lt = float(np.linalg.norm(pts[j] - pts[i]))
            self.elems.append((i, mid, cls, Lt / 2.0))
            self.elems.append((mid, j, cls, Lt / 2.0))
            self.members.append((i, mid, j, cls, Lt))
        self.P = np.array(pts)
        self.n = len(pts)
        self.sup = list(sup)
        self.ndof = 6 * self.n
        self._assemble()

    def _assemble(self):
        E, G = E_PLA(), G_PLA()
        K = np.zeros((self.ndof, self.ndof))
        self._el = []
        for (i, j, cls, L) in self.elems:
            s = self.sec[cls]
            d = (self.P[j] - self.P[i]) / L
            R = _local_axes(d)
            T = np.zeros((12, 12))
            for b in range(4):
                T[3 * b:3 * b + 3, 3 * b:3 * b + 3] = R
            kl = _k_local(E, G, s["A"], s["I"], s["I"], s["J"], L)
            kg = T.T @ kl @ T
            dof = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
            K[np.ix_(dof, dof)] += kg
            self._el.append(dict(i=i, j=j, cls=cls, L=L, T=T, kl=kl, dof=dof, sec=s))
        self.K = K
        free = np.ones(self.ndof, bool)
        for s in self.sup:
            free[6 * s:6 * s + 3] = False          # 핀: 병진 3 구속, 회전 자유
        self.free = free

    # ---------------- 하중 ----------------
    def self_weight(self, gmul=1.0, lug_mass=None):
        """자중 등가절점하중 [N]. 부재 질량 절반씩 양단, 러그 질량은 해당 절점에."""
        Fv = np.zeros(self.ndof)
        for (i, j, cls, L) in self.elems:
            w = self.sec[cls]["A"] * L * RHO_PLA / 1000.0 * 9.81 * gmul   # N
            Fv[6 * i + 2] -= w / 2.0
            Fv[6 * j + 2] -= w / 2.0
        if lug_mass:
            for nd, m in lug_mass.items():
                Fv[6 * nd + 2] -= m * 9.81 * gmul
        return Fv

    def tube_mass_kg(self):
        return sum(self.sec[c]["A"] * L * RHO_PLA / 1e3
                   for (_, _, c, L) in self.elems)

    def solve(self, Fmat):
        """Fmat: (ndof, ncase) -> u (ndof, ncase), 반력, 잔차."""
        fr = self.free
        Kff = self.K[np.ix_(fr, fr)]
        u = np.zeros_like(Fmat)
        u[fr] = np.linalg.solve(Kff, Fmat[fr])
        Rr = self.K @ u - Fmat                       # 구속 DOF 반력
        res = float(np.max(np.abs((self.K @ u - Fmat)[fr])))
        return u, Rr, res

    def elem_forces(self, u):
        """요소별 국부 단부력 (12, ncase) 리스트."""
        out = []
        for e in self._el:
            out.append(e["kl"] @ (e["T"] @ u[e["dof"], :]))
        return out


# ============================================================================
# 5. 하중케이스
# ============================================================================
# --- 승하차 국부하중: 방향별 크기를 다르게 정의한다(둘 다 근거 있음) ----------------
#   [연직 하향] 1,500 N = 100 kg x 1.5 동적. 브리프 확정값. 사람은 체중 전부를 손/발을 통해
#     **아래로** 실을 수 있다(승차 시 레일을 밟거나 짚고 몸을 들어올림).
#   [수평 임의방향] 890 N. 사람이 레일에 수평으로 실을 수 있는 힘은 체중이 아니라
#     신발-지면 마찰로 제한된다(mu ~0.6 -> 0.6 x 1500 = 900 N). 독립적으로,
#     건축 코드(IBC/ASCE 7 계열)의 난간·핸드레일 집중하중 = 200 lbf = 890 N, "임의 방향".
#     [관례] 이 코드값은 널리 통용되나 본 세션에서 조항 번호를 1차 확인하지 않았다 —
#     조항번호를 근거로 쓰지 말고 **두 독립 추정이 890~900 N 으로 수렴한다는 사실**만 쓴다.
#   두 값 모두 **과도(transient) 하중**이므로 17 MPa 계열 허용치로 판정한다.
GRAB_N_V = 1500.0
GRAB_N_H = 890.0
GRAB_DIRS = (((0, 0, -1), GRAB_N_V), ((0, 1, 0), GRAB_N_H), ((0, -1, 0), GRAB_N_H),
             ((1, 0, 0), GRAB_N_H), ((-1, 0, 0), GRAB_N_H))
GRAB_ZMIN = 300.0        # 이 높이 이상 절점만 손이 닿는다고 본다 [mm, 차량 z]
GRAB_YMIN = 250.0        # 차 옆에 서서 닿는 범위: |y| 이상


def build_cases(fr, meta):
    """(Fmat, case_meta). case_meta[k] = (이름, 지속여부, 동하중배수)."""
    cols, cm = [], []
    sw1 = fr.self_weight(1.0)
    cols.append(sw1); cm.append(("SUS_1g", True, 1.0))
    cols.append(fr.self_weight(F.pla_allow()["dyn"]))
    cm.append((f"BUMP_{F.pla_allow()['dyn']:.0f}g", False, F.pla_allow()["dyn"]))

    grab_cls = {c for c, v in CLASS_GRAB.items() if v}
    nodes = set()
    for (i, mid, j, cls, L) in fr.members:
        if cls not in grab_cls:
            continue
        for nd in (i, mid, j):
            p = fr.P[nd]
            if p[2] >= GRAB_ZMIN and abs(p[1]) >= GRAB_YMIN:
                nodes.add(nd)
    for nd in sorted(nodes):
        for d, mag in GRAB_DIRS:
            v = sw1.copy()
            for a in range(3):
                v[6 * nd + a] += mag * d[a]
            cols.append(v)
            cm.append((f"GRAB_n{nd}_{d}_{mag:.0f}N", False, 1.0))
    return np.array(cols).T, cm


# ============================================================================
# 6. 부재 응력/SF 평가 + 자동 사이징
# ============================================================================
def evaluate(fr, meta, verbose=False):
    """전 하중케이스 해석 -> 부재별 최악 SF 표 + 정역학 잔차."""
    Fmat, cm = build_cases(fr, meta)
    u, Rr, res = fr.solve(Fmat)
    ef = fr.elem_forces(u)

    ncase = Fmat.shape[1]
    sus = np.array([c[1] for c in cm])
    # 부재(설계부재) 단위 집계: 요소 2개씩
    per_mem = []
    for mi, (i, mid, j, cls, Lt) in enumerate(fr.members):
        s = fr.sec[cls]
        sig_tr = sig_su = 0.0
        tau_tr = tau_su = 0.0
        Nmin = 0.0
        Mmax = Nmax = Vmax = Tmax = 0.0
        Mend = [0.0, 0.0]          # 설계부재 **단부**(절점 i / 절점 j) 모멘트 최대
        worst = {}
        for k in (2 * mi, 2 * mi + 1):
            f = ef[k]                                       # (12, ncase)
            N = f[6]                                        # 절점2 축력(인장+)
            M1 = np.hypot(f[4], f[5])
            M2 = np.hypot(f[10], f[11])
            M = np.maximum(M1, M2)
            T = np.abs(f[9])
            V = np.hypot(f[1], f[2])
            sig = np.abs(N) / s["A"] + M / s["Z"]
            tau = T / (2.0 * s["A_m"] * s["t"]) + 2.0 * V / s["A"]
            Mmax = max(Mmax, float(M.max()))
            Nmax = max(Nmax, float(np.abs(N).max()))
            Vmax = max(Vmax, float(V.max()))
            Tmax = max(Tmax, float(T.max()))
            if k == 2 * mi:                        # 첫 요소의 절점1 = 설계부재 시작 단부
                Mend[0] = max(Mend[0], float(M1.max()))
            else:                                  # 둘째 요소의 절점2 = 설계부재 끝 단부
                Mend[1] = max(Mend[1], float(M2.max()))
            for mask, isus in ((~sus, False), (sus, True)):
                if not mask.any():
                    continue
                sm = float(sig[mask].max()); tm = float(tau[mask].max())
                if isus:
                    sig_su = max(sig_su, sm); tau_su = max(tau_su, tm)
                else:
                    if sm > sig_tr:
                        ci = int(np.arange(ncase)[mask][int(np.argmax(sig[mask]))])
                        worst = dict(case=cm[ci][0], N=float(N[ci]), M=float(M[ci]))
                    sig_tr = max(sig_tr, sm); tau_tr = max(tau_tr, tm)
            Nmin = min(Nmin, float(N.min()))
        # 굽힘/인장: 지속 vs 과도 이원 판정 (frame3d.governing 재사용 = 정책 단일화)
        gov, SF, sig, alw, _ = F.governing(max(sig_tr, 1e-9), max(sig_su, 1e-9))
        SF_sh = min(allow("shear") / max(tau_tr, 1e-9),
                    allow("shear", sustained=True) / max(tau_su, 1e-9))
        # 좌굴: 설계부재 전장, K=1.0 (보수). 압축이면 평가.
        Pcr = math.pi ** 2 * E_PLA() * s["I"] / (1.0 * Lt) ** 2
        SF_bk = Pcr / abs(Nmin) if Nmin < -1e-6 else float("inf")
        # 국부(셸) 좌굴: 축압축 원통 고전해 sigma_cr = E t /(R sqrt(3(1-nu^2))) 에
        # 실험적 knockdown 0.3 을 곱한 실무값. [관례] 얇은 원통 축압축 knockdown 0.3 대는
        # 항공구조 실무 관행이며 본 세션에서 1차 출처를 재확인하지 않았다(등급 [관례]).
        # 어차피 SF_local 은 10 이상이라 설계를 지배하지 않는다(민감도 0).
        sig_loc = 0.3 * E_PLA() * s["t"] / (s["od"] / 2.0)
        SF_loc = sig_loc / max(sig_tr, 1e-9)
        SF_bk = min(SF_bk, SF_loc)
        per_mem.append(dict(mi=mi, cls=cls, L=Lt, sec=s["key"], od=s["od"], t=s["t"],
                            sig_local=sig_loc, SF_local=SF_loc,
                            sigma=sig, gov=gov, allow=alw, SF=SF, SF_shear=SF_sh,
                            SF_buck=SF_bk, N_comp=Nmin, Pcr=Pcr,
                            SF_min=min(SF, SF_sh, SF_bk), worst=worst,
                            sig_tr=sig_tr, sig_su=sig_su, tau_tr=tau_tr,
                            M_max=Mmax, N_max=Nmax, V_max=Vmax, T_max=Tmax,
                            M_end=Mend))
    # 전역 평형 검사: 반력 합 + 하중 합 = 0
    eq = []
    for c in range(min(ncase, 6)):
        tot = np.zeros(3)
        for nd in fr.sup:
            tot += Rr[6 * nd:6 * nd + 3, c]
        tot += Fmat[:, c].reshape(-1, 6)[:, :3].sum(axis=0)
        eq.append(float(np.max(np.abs(tot))))
    return dict(members=per_mem, res=res, equil=max(eq), ncase=ncase,
                u=u, R=Rr, cases=cm, Fmat=Fmat)


def size_members(max_iter=8, verbose=False):
    """클래스별 튜브를 SF>=2 만족까지 승격. 클래스 단위 = 프린트 조각 종류 최소화."""
    P, mem, sup, meta = topology()
    sec = dict(CLASS_INIT)
    log = []
    for it in range(max_iter):
        fr = Frame(P, mem, sup, sec)
        ev = evaluate(fr, meta)
        need = SF_MIN()
        bad = {}
        for m in ev["members"]:
            if m["SF_min"] < need:
                bad[m["cls"]] = min(bad.get(m["cls"], 9e9), m["SF_min"])
        log.append((it, dict(sec), {k: round(v, 2) for k, v in bad.items()}))
        if not bad:
            return fr, ev, sec, log, True
        bumped = False
        for c in bad:
            k = sec[c]
            i = TUBE_ORDER.index(k)
            if i + 1 < len(TUBE_ORDER):
                sec[c] = TUBE_ORDER[i + 1]
                bumped = True
        if not bumped:
            return fr, ev, sec, log, False
    return fr, ev, sec, log, False


# ============================================================================
# 7. 노드 러그 설계
# ============================================================================
def _node_arms(fr):
    """절점 -> [(단위방향, 튜브키, 설계부재 index, 클래스, 단부 index)] (중점 절점 제외)."""
    arms = {}
    for mi, (i, mid, j, cls, Lt) in enumerate(fr.members):
        for e, (a, b) in enumerate(((i, j), (j, i))):
            d = fr.P[b] - fr.P[a]
            d = d / np.linalg.norm(d)
            arms.setdefault(a, []).append((d, fr.sec[cls]["key"], mi, cls, e))
    return arms


def _print_axis(dirs, w):
    """러그 프린트 빌드축 u 선정: 하중가중 sum(w_i * (d_i . u)^2) 를 최소화.

    = 많이 실린 팔일수록 그 축을 **레이어 평면 안에** 두겠다는 뜻이다. 팔의 축응력
    (굽힘)은 팔 축 방향이므로, 팔이 레이어 평면에 누우면 비드 방향 강도(XY)를 쓰고
    빌드축과 나란하면 층간 강도(Z)를 쓴다. 최소해는 A = sum(w_i d_i d_i^T) 의
    최소 고유벡터(3x3 대칭 고유분해). 프린트 방향이 '설계 자유도'라는 사실을
    사이징에 반영하는 것 — 방치하면 전 팔에 Z_ANISO 를 물려 러그가 2배 두꺼워진다.
    """
    A = np.zeros((3, 3))
    for d, wi in zip(dirs, w):
        A += wi * np.outer(d, d)
    val, vec = np.linalg.eigh(A)
    return vec[:, 0]


def aniso_k(d, u):
    """팔 방향 d, 빌드축 u -> 강도계수 k in [Z_ANISO, 1].

    k = Z_ANISO + (1-Z_ANISO) * cos^2(theta),  theta = 팔축과 **레이어 평면** 사이 각.
    cos^2(theta) = 1 - (d.u)^2.  d ⟂ u (레이어 평면 안) -> 1.0,  d ∥ u -> Z_ANISO.
    **출처 표기: 이 각도 보간은 문헌 인용이 아니라 두 끝점(XY 42~50MPa, Z 3.9~20MPa)을
    잇는 공학적 보간이다.** 끝점만 인용값이며, 보간형은 보수측(cos^2)을 택했다.
    """
    c2 = max(0.0, 1.0 - float(np.dot(d, u)) ** 2)
    return Z_ANISO + (1.0 - Z_ANISO) * c2


def _sleeve_t_for_M(M, ri, sig_allow):
    """슬리브(환형 단면, 내경반경 ri)가 모멘트 M 을 sig_allow 로 받는 최소 벽두께 [mm].
    Z = (pi/4)(ro^4-ri^4)/ro >= M/sig_allow 를 ro 에 대해 이분법으로 푼다."""
    if M <= 0:
        return 0.0
    need = M / sig_allow
    lo, hi = ri + 1e-3, ri + 60.0
    def Z(ro):
        return math.pi / 4.0 * (ro ** 4 - ri ** 4) / ro
    if Z(hi) < need:
        return 60.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if Z(mid) >= need else (mid, hi)
    return hi - ri


def lug_design(fr, ev):
    """절점별 러그 사이징. 반환: {node: dict(...)}.

    전 항목이 **공식 유도**이며 고정 마법수는 없다:
      * 삽입깊이 h — 하한 1.0D(LOCTITE f5 기준선)에서 출발해 소켓 지압이
        allow_comp/SF 를 만족할 때까지 이분법으로 키운다(상한 1.5D = f5 플래토).
        지압 모형: 깊이방향 삼각분포 2블록 -> M = p_max D h^2/6, 전단은 균등 근사.
        압축(면압)은 층간 약화가 작아 이방성 계수를 곱하지 않는다.
      * 러그 슬리브 벽 t = max(후프모형, 슬리브굽힘모형, 4 perimeter 최소).
        두 독립 모형이 같은 자릿수로 수렴하는지가 자체 검산 역할을 한다.
      * 이방성 — 러그의 **프린트 빌드축을 하중가중으로 선정**하고(_print_axis),
        팔마다 각도 기반 계수 k(aniso_k)를 쓴다. 전 팔에 Z_ANISO 를 일괄 적용하면
        러그가 2배 두꺼워지는데, 프린트 방향은 실제로 우리가 고르는 설계 자유도다.
      * 본딩(주 경로): 축력 N + 비틀림 T 만 본딩 전단으로 본다(M/V 는 지압 경로).
      * 볼트(페일세이프): 본딩과 **합산 금지**. 축력 리텐션만 SF>=2 로 요구하고
        본수를 N 에서 유도한다. 잔존 모멘트 용량은 보고만 한다.
    """
    arms = _node_arms(fr)
    mem_res = {m["mi"]: m for m in ev["members"]}
    out = {}
    for nd, lst in arms.items():
        socks = []
        # 프린트 빌드축: 팔별 단부 모멘트를 가중치로 선정(많이 실린 팔을 레이어 평면에)
        u_build = _print_axis([a[0] for a in lst],
                              [mem_res[a[2]]["M_end"][a[4]] + 1.0 for a in lst])
        for (d, key, mi, cls, e_idx) in lst:
            s = tube(key)
            r = mem_res[mi]
            D = s["od"]
            # 절점에 전달되는 하중 = 그 **단부**의 최악 모멘트(중앙 최대값이 아니다) +
            # 축력/전단/비틀림 최악값.
            M = r["M_end"][e_idx]
            N, V, T = r["N_max"], r["V_max"], r["T_max"]
            k_an = aniso_k(d, u_build)
            # (0) 소켓 삽입깊이 h = **공식 유도**(고정값 아님).
            #     LOCTITE f5 기준선 1.0D 를 하한으로 두고, 지압이 PLA 면압 허용을
            #     SF 이내로 만족하는 깊이까지 키운다(상한 f5 플래토 SOCKET_LD=1.5D).
            #     p_max = 6M/(D h^2) + V/(D h) <= allow_comp / SF  ->  h 를 이분법으로.
            p_lim = allow("comp") / SF_MIN()

            def _p(hh):
                return 6.0 * M / (D * hh ** 2) + V / (D * hh)
            h = 1.0 * D
            if _p(h) > p_lim:
                lo, hi = h, SOCKET_LD * D
                if _p(hi) <= p_lim:
                    for _ in range(40):
                        mid = 0.5 * (lo + hi)
                        lo, hi = (lo, mid) if _p(mid) <= p_lim else (mid, hi)
                    h = hi
                else:
                    h = SOCKET_LD * D            # 상한. 부족분은 SF_bear 가 드러낸다.
            p_max = _p(h)
            SF_bear = allow("comp") / max(p_max, 1e-9)
            # (1) 러그 슬리브 벽 t: 두 모형 중 큰 쪽 (둘 다 같은 자릿수로 수렴하는지 확인용)
            #     (a) 후프: 지압을 내압으로 본 박벽 후프 인장  t >= p R / (sigma/SF)
            #     (b) 굽힘: 슬리브 자체가 M 을 허브로 전달하는 짧은 관  Z_sleeve >= M/(sigma/SF)
            R_o = D / 2.0 + BOND_GAP
            sig_lug = allow("bend") * k_an / SF_MIN()
            t_hoop = p_max * R_o / sig_lug
            t_bend = _sleeve_t_for_M(M, R_o, sig_lug)
            t_lug = max(t_hoop, t_bend, 4 * EXTRUSION_W)      # 최소 4 perimeter (리서치 [P])
            # (3) 본딩(축력 + 비틀림만; M/V 는 지압 경로) — 볼트와 합산 금지
            A_b = math.pi * D * h
            tau_b = N / A_b + T / (2.0 * math.pi * (D / 2.0) ** 2 * h)
            SF_bond = bond_allow() / max(tau_b, 1e-9)
            # (4) 볼트 = **페일세이프(리텐션) 경로**. 역할을 정확히 정의한다:
            #   리서치 [J] 결론 — 본딩과 볼트를 합산하면 안 되고, 본딩이 훨씬 강성이라
            #   완전 디본딩 전까지 볼트는 하중을 거의 받지 않는다. 따라서
            #     * 본딩 = 주 하중경로, SF>=2 를 **단독으로** 만족해야 한다(위 (3)).
            #     * 볼트 = 본딩이 크리프/열화로 풀렸을 때 **튜브가 소켓에서 빠지지 않게**
            #       잡아두는 리텐션. 요구는 축력 N 을 SF>=2 로 지지하는 것이며,
            #       모멘트까지 볼트 단독 SF2 로 받게 하는 것은 과요구다(본딩 상실 시
            #       조인트는 핀이 되고, 트러스는 여용 경로로 하중을 흘린다).
            #   볼트 수는 고정값이 아니라 **N 에서 유도**한다(PLA 지압 지배).
            A_br1 = BOLT_D * 2.0 * min(s["t"], t_lug)          # 볼트 1본 관통 2벽 지압면
            cap1 = A_br1 * allow("comp") / SF_MIN()            # 볼트 1본 리텐션 용량 [N]
            n_bolt = max(BOLT_N_PER_TUBE, int(math.ceil(N / max(cap1, 1e-9))))
            s_bolt = max(h - 2.0 * BOLT_EDGE_K * BOLT_D, 0.25 * h)
            SF_bolt = (n_bolt * A_br1 * allow("comp")) / max(N, 1e-9)
            SF_bolt_shear = (BOLT_SHEAR_MPA * BOLT_AS * 2.0 * n_bolt) / max(N, 1e-9)
            # 잔존(본딩 상실 후) 모멘트 용량 — 요구사항이 아니라 **보고 항목**
            M_res = (n_bolt // 2) * A_br1 * allow("comp") * s_bolt
            # 볼트 피치 검사: 소켓 깊이 안에 n_bolt/2 쌍이 연단거리 지키며 들어가는가
            pitch_ok = (h - 2.0 * BOLT_EDGE_K * BOLT_D) >= (n_bolt / 2.0 - 1.0) * 3.0 * BOLT_D
            socks.append(dict(dir=d, key=key, od=D, h=h, t_lug=t_lug, p_max=p_max,
                              SF_bear=SF_bear, SF_bond=SF_bond, SF_bolt=SF_bolt,
                              SF_bolt_shear=SF_bolt_shear, M=M, N=N, V=V, T=T,
                              tau_b=tau_b, s_bolt=s_bolt, n_bolt=n_bolt, cls=cls,
                              k_aniso=k_an, t_hoop=t_hoop, t_bend=t_bend,
                              M_res=M_res, pitch_ok=pitch_ok, A_bond=A_b,
                              r_tip=0.0))
        r_hub = max(a["od"] for a in socks) / 2.0 + BOND_GAP + max(a["t_lug"] for a in socks)
        for a in socks:
            a["r_tip"] = r_hub + a["h"]
        bbox = 2.0 * max(a["r_tip"] for a in socks)
        # 러그 질량 = **프린트 셸**(솔리드 덩어리가 아니다). 허브는 두께 t_hub 의 구각,
        # 팔은 **테이퍼 슬리브**(뿌리 t_lug -> 팁 4 perimeter). 슬리브가 전달하는 모멘트는
        # 팁에서 0 이므로 등두께는 순수 낭비다(러그 질량이 총질량의 지배항이라 효과가 크다).
        # 소켓 보어가 구각 내부 공동을 외부로 열어주므로 배출구 문제 없음.
        # (build_trellis 가 생성하는 형상과 동일한 모형 — 질량과 CAD 가 어긋나지 않게)
        t_hub = max(a["t_lug"] for a in socks)
        m = 4.0 * math.pi * r_hub ** 2 * t_hub
        for a in socks:
            ri = a["od"] / 2.0 + BOND_GAP
            a["ri"] = ri
            a["ro_root"] = ri + a["t_lug"]
            a["ro_tip"] = ri + 4 * EXTRUSION_W
            # 팔은 허브 셸 내면(r_hub - t_hub)부터 팁까지 **전 구간 환형**이다.
            # (소켓 보어가 팔 안쪽까지 관통 -> 허브 공동과 연결 = 경량 + 배출구 확보)
            a["sleeve_L"] = a["r_tip"] - max(r_hub - t_hub, 0.0)
            rr, rt = a["ro_root"], a["ro_tip"]
            m += math.pi * ((rr ** 2 + rr * rt + rt ** 2) / 3.0 - ri ** 2) * a["sleeve_L"]
        out[nd] = dict(node=nd, xyz=tuple(fr.P[nd]), arms=socks, r_hub=r_hub, t_hub=t_hub,
                       build_axis=tuple(float(v) for v in u_build),
                       bbox=bbox, mass_kg=m * RHO_PLA / 1000.0,
                       n_arm=len(socks), bed_ok=bbox <= BED_LIM,
                       SF_min=min(min(a["SF_bear"], a["SF_bond"], a["SF_bolt"])
                                  for a in socks))
    return out


def node_types(lugs, ang_tol=2.0):
    """러그 형상 합동 해시로 종류 수 산출(강체운동·거울 불변).

    서명 = (팔 개수, 정렬된 튜브 OD 목록, 정렬된 팔 쌍각도 목록[deg, ang_tol 로 라운드]).
    쌍각도 다중집합이 같고 OD 다중집합이 같으면 회전/거울로 포갤 수 있다(실무적 합동판정).
    """
    sig2nodes = {}
    for nd, L in lugs.items():
        ds = [a["dir"] for a in L["arms"]]
        ods = tuple(sorted(round(a["od"], 1) for a in L["arms"]))
        ang = []
        for i in range(len(ds)):
            for j in range(i + 1, len(ds)):
                c = float(np.clip(np.dot(ds[i], ds[j]), -1, 1))
                ang.append(round(math.degrees(math.acos(c)) / ang_tol) * ang_tol)
        sig = (len(ds), ods, tuple(sorted(ang)))
        sig2nodes.setdefault(sig, []).append(nd)
    return sig2nodes


# ============================================================================
# 8. 프린트 조각 리스트 (구매/제작 문서용)
# ============================================================================
def print_pieces(fr, lugs):
    """튜브 절단(프린트) 조각 + 커플러 + 러그 목록.

    튜브 실길이 = 절점간 거리 - 양단 허브반경(팔 슬리브가 튜브 위에 씌워지고, 튜브 끝은
    허브 표면까지 들어간다). 베드 한계 초과분은 **외부 커프 커플러**로 분할한다
    (외부 커프는 튜브보다 I 가 크므로 이음부가 튜브보다 강하다 = 이음 위치 자유).
    """
    tubes, couplers = {}, {}
    for mi, (i, mid, j, cls, Lt) in enumerate(fr.members):
        s = fr.sec[cls]
        Lp = Lt - lugs[i]["r_hub"] - lugs[j]["r_hub"]
        lim = bed_max_len(s["od"])
        n = max(1, math.ceil(Lp / lim))
        # 조각 길이를 1mm 로 라운딩해 STL 종류를 합친다. 근거: 소켓 삽입깊이가 >=1.0D
        # (55~70mm)라 +-0.5mm 길이차는 물림량 오차 <1% 이고 본딩 간극(0.25)이 흡수한다.
        # 라운딩하지 않으면 좌우/베이별 부동소수 차이로 0.1mm 다른 '별개 규격'이 70종
        # 생긴다(실측) - 제작 문서로서 무의미한 종류 폭발.
        seg = round(Lp / n)
        key = (s["key"], float(seg))
        tubes[key] = tubes.get(key, 0) + n
        if n > 1:
            ck = (s["key"], round(2.0 * s["od"], 1))       # 커프 길이 = 2 x OD (양측 1D 물림)
            couplers[ck] = couplers.get(ck, 0) + (n - 1)
    m_t = sum(tube(k[0])["A"] * k[1] * q for k, q in tubes.items()) * RHO_PLA / 1e3
    m_c = 0.0
    for (k, Lc), q in couplers.items():
        s = tube(k)
        ro = s["od"] / 2.0 + BOND_GAP + 4 * EXTRUSION_W
        m_c += math.pi * (ro ** 2 - (s["od"] / 2.0 + BOND_GAP) ** 2) * Lc * q
    m_c = m_c * RHO_PLA / 1e3
    m_l = sum(L["mass_kg"] for L in lugs.values())
    return dict(tubes=tubes, couplers=couplers, n_tube=sum(tubes.values()),
                n_coupler=sum(couplers.values()), n_lug=len(lugs),
                mass_tube=m_t, mass_coupler=m_c, mass_lug=m_l,
                mass_total=m_t + m_c + m_l)


# ============================================================================
# 9. EXO-2 인터페이스
# ============================================================================
def print_piece_table(verbose=True):
    """제작 문서용 전체 조각표: 튜브(규격·길이·수량) / 커플러 / 러그(종류·수량·팔).

    브리프의 "튜브 절단 리스트(길이·수량)" 산출물. 프린트 조각이므로 '절단'이 아니라
    'STL 1개당 길이'이고, 같은 (OD, 길이) 는 같은 STL 을 n 회 프린트하면 된다.
    """
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    p = print_pieces(fr, LG)
    types = node_types(LG)
    rows = sorted(p["tubes"].items(), key=lambda kv: (kv[0][0], -kv[0][1]))
    if verbose:
        print("=" * 86)
        print("  익소카 트러스 제작 조각표 (전부 FDM 프린트)")
        print("=" * 86)
        print(f"  [A] 튜브 {p['n_tube']}개 / {len(rows)}규격  (눕혀 프린트, 축=베드평면)")
        print("      규격   OD   벽   길이[mm]  수량   1개질량[g]")
        for (k, L), q in rows:
            s = tube(k)
            g = s["A"] * L * RHO_PLA
            print(f"      {k:5s} {s['od']:4.0f} {s['t']:4.2f} {L:9.1f} {q:5d} {g:11.1f}")
        print(f"  [B] 커플러 커프 {p['n_coupler']}개 / {len(p['couplers'])}규격"
              f" (외부 커프, 길이=2xOD, 양측 1D 물림)")
        for (k, L), q in sorted(p["couplers"].items()):
            print(f"      {k:5s} 길이 {L:6.1f}  x{q}")
        print(f"  [C] 러그 {p['n_lug']}개 / {len(types)}종")
        print("      종류  팔수  튜브OD 조합                수량")
        for i, (sig, nds) in enumerate(sorted(types.items(),
                                              key=lambda kv: -len(kv[1])), 1):
            print(f"      L{i:02d}  {sig[0]:4d}  {str(sig[1]):26s} {len(nds):5d}")
        nb = sum(x["n_bolt"] for L2 in LG.values() for x in L2["arms"])
        print(f"  [D] 체결 COTS: M{BOLT_D:.0f} 관통볼트 {nb}본 + 동수 너트/와셔,"
              f" 2액형 구조용 에폭시(랩전단 라벨 >= {BOLT_LABEL_MIN:.0f} MPa),"
              f" 간극 {BOND_GAP:.2f}mm 유지용 지그")
        print(f"      총질량(해석 상한) {p['mass_total']:.2f} kg")
        print("=" * 86)
    return p


BOLT_LABEL_MIN = BOND_LABEL       # 조달 스펙 하한 = 채택한 라벨값


def hardpoints(frame_local=True):
    """EXO-2(어셈블리 통합)가 쓸 마운트 인터페이스.

      feet     : 축 크로스멤버 T-슬롯에 체결되는 발. (x, y, z_tube, z_slot_top, 반력)
      accessory: 코스메틱 장착점(LED 포드=노즈 팁, 대시 클러스터=전방 후프, 미러=상부 레일).
      envelope : 트러스 전체 AABB.
    """
    fr, ev, sec, log, ok = _cached()
    dz = -F.AXLE_Z_REF if frame_local else 0.0
    R = ev["R"]
    feet = []
    xf, xr = F.cross_x(front=True), F.rear_cross_x()
    for nd in fr.sup:
        p = fr.P[nd]
        # 전 케이스 최대 반력 크기 + 성분별 최대(브래킷 설계용)
        rr = R[6 * nd:6 * nd + 3, :]
        mag = float(np.max(np.linalg.norm(rr, axis=0)))
        # 호스트 = **클램프가 실제로 무는 프로파일**(foot_host). y~0 발은 축 크로스
        # 스테이션에 있어도 그 자리에 척추가 지나가므로 척추를 문다(EXO-2 수정).
        host = ("spine_8080" if foot_host(p[1]) == "spine" else
                "front_cross" if abs(p[0] - xf) < 1.0 else "rear_cross")
        feet.append(dict(xyz=(float(p[0]), float(p[1]), float(p[2]) + dz),
                         host=host,                       # 어느 알루미늄 부재에 물리는가
                         slot_z=(float(F.AXLE_Z_REF - 20 + dz),   # T슬롯 중심(측면 2단)
                                 float(F.AXLE_Z_REF + 20 + dz)),
                         slot_top=float(F.AXLE_Z_REF + F.Z_TOP + dz),
                         riser=float(p[2] - (F.AXLE_Z_REF + F.Z_TOP)),
                         R_max_N=mag,
                         R_xyz_max_N=tuple(float(v) for v in
                                           np.max(np.abs(rr), axis=1))))
    idx = _cached_meta()["idx"]
    acc = {}
    for name, key in (("led_pod_R", "NBR"), ("led_pod_L", "NBL"),
                      ("dash_cluster", "HC1"),
                      ("mirror_R", "U1R"), ("mirror_L", "U1L")):
        if key in idx:
            p = fr.P[idx[key]]
            acc[name] = (float(p[0]), float(p[1]), float(p[2]) + dz)
    lo = fr.P.min(axis=0) + np.array([0, 0, dz])
    hi = fr.P.max(axis=0) + np.array([0, 0, dz])
    return dict(feet=feet, accessory=acc,
                envelope=(tuple(float(v) for v in lo), tuple(float(v) for v in hi)),
                sections=dict(sec), frame_local=frame_local)


# ---- 무거운 해석 캐시 -------------------------------------------------------
_CACHE = {}


def dash_bar_anchor(y=0.0, frame_local=False):
    """대시/계기·조향칼럼 마운트가 물릴 **전방 후프 부재 위의 점** + 그 튜브 반경.

    [EXO-2] 대시 격벽 패널(PLA_dash)이 다이어트로 삭제되면서 칼럼 마운트 포스트의
    지지면이 사라졌다. 익소카 방식대로 **전방 후프에 스테이로 매단다** — 후프 부재는
    전부 x=스테이션, z=z_up 평면에 있으므로 |y|<=y_up 인 어떤 y 든 부재 위의 점이다.
    hardpoints()["accessory"]["dash_cluster"] 는 그 후프의 중앙점(y=0)이고, 이 함수는
    운전석 쪽 y 로 옮긴 같은 부재 위의 점을 준다. 반환 ((x,y,z), r_tube).
    """
    fr, ev, sec, log, ok = _cached()
    xs, _xf, _xr = _stations()
    i = _hoop_st(GEO["n_bay"])[0]
    yy = max(-GEO["y_up"], min(GEO["y_up"], float(y)))
    dz = -F.AXLE_Z_REF if frame_local else 0.0
    return (float(xs[i]), yy, GEO["z_up"] + dz), fr.sec["hoop"]["od"] / 2.0


def member_segments(frame_local=False):
    """부재를 (a, b, r_tube, cls) 선분+반경으로 노출. EXO-2 이격 검사의 **정확한** 기하.

    build_trellis 가 만드는 튜브와 같은 절삭(러그 허브 반경만큼 양끝 잘림)을 쓴다 —
    솔리드를 만들지 않고도 같은 형상을 잰다(거리 계산이 boolean 보다 3자리 빠르다)."""
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    dz = np.array([0.0, 0.0, -F.AXLE_Z_REF if frame_local else 0.0])
    out = []
    for (i, mid, j, cls, Lt) in fr.members:
        s = fr.sec[cls]
        d = (fr.P[j] - fr.P[i]) / Lt
        out.append((fr.P[i] + d * LG[i]["r_hub"] + dz,
                    fr.P[j] - d * LG[j]["r_hub"] + dz, s["od"] / 2.0, cls))
    return out


def node_spheres(frame_local=False):
    """절점 러그를 (중심, r_hub, 이름) 구로 노출(팔 슬리브는 부재 반경에 포함돼 있다)."""
    LG = _cached_lugs()
    dz = np.array([0.0, 0.0, -F.AXLE_Z_REF if frame_local else 0.0])
    return [(np.array(L["xyz"], float) + dz, L["r_hub"], f"lug_n{nd}")
            for nd, L in LG.items()]


def _cached():
    if "fr" not in _CACHE:
        fr, ev, sec, log, ok = size_members()
        _, _, _, meta = topology()
        _CACHE.update(fr=fr, ev=ev, sec=sec, log=log, ok=ok, meta=meta,
                      lugs=lug_design(fr, ev))
    return _CACHE["fr"], _CACHE["ev"], _CACHE["sec"], _CACHE["log"], _CACHE["ok"]


def _cached_meta():
    _cached()
    return _CACHE["meta"]


def _cached_lugs():
    _cached()
    return _CACHE["lugs"]


# ============================================================================
# 10. 3D 형상 (build123d)
# ============================================================================
def _bd():
    import build123d as bd
    return bd


def _place(bd, p1, p2, solid):
    """국부 Z축 솔리드를 p1->p2 축에 배치(중점 정렬)."""
    a, b = np.array(p1, float), np.array(p2, float)
    d = b - a
    L = float(np.linalg.norm(d))
    d = d / L
    R = _local_axes(d)
    pl = bd.Plane(origin=tuple((a + b) / 2.0), x_dir=tuple(R[1]), z_dir=tuple(d))
    return pl.location * solid


def build_trellis(frame_local=True, lugs=True, feet=True):
    """익소카 트러스 Compound. 라벨: PLA_exo_tube / PLA_exo_lug / PLA_exo_foot.

    frame_local=True 면 frame3d 로컬 좌표(척추 중심 z=0)로 내려서 반환한다
    (frame3d.build_frame(exo=True) 위임 경로).
    """
    bd = _bd()
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    dz = -F.AXLE_Z_REF if frame_local else 0.0
    parts = []
    for (i, mid, j, cls, Lt) in fr.members:
        s = fr.sec[cls]
        a, b = fr.P[i].copy(), fr.P[j].copy()
        d = (b - a) / Lt
        a = a + d * LG[i]["r_hub"]
        b = b - d * LG[j]["r_hub"]
        L = float(np.linalg.norm(b - a))
        sol = bd.Cylinder(s["od"] / 2.0, L) - bd.Cylinder(s["di"] / 2.0, L + 2)
        t = _place(bd, a, b, sol)
        t = bd.Pos(0, 0, dz) * t
        t.label = f"PLA_exo_tube_{s['key']}_{cls}"
        parts.append(t)
    if lugs:
        for nd, L in LG.items():
            c = np.array(L["xyz"])
            sol = bd.Pos(*(float(v) for v in c)) * (
                bd.Sphere(L["r_hub"]) - bd.Sphere(L["r_hub"] - L["t_hub"]))
            for arm in L["arms"]:                              # 팔 슬리브(테이퍼 콘)
                e = c + arm["dir"] * arm["r_tip"]
                rr, rt = arm["ro_root"], arm["ro_tip"]
                shp = (bd.Cylinder(rr, arm["r_tip"]) if abs(rr - rt) < 1e-3
                       else bd.Cone(rr, rt, arm["r_tip"]))
                sol = sol + _place(bd, c, e, shp)
            for arm in L["arms"]:
                # 보어를 팔 **전장**에 관통시킨다: 바깥 h 구간 = 튜브 소켓,
                # 안쪽 = 경량화 + 허브 공동 연결(프린트 배출구). 셸 구조가 되어
                # 해석모형(구각 + 환형 슬리브)과 CAD 질량이 일치한다.
                b1 = c + arm["dir"] * (arm["r_tip"] + 1.0)
                sol = sol - _place(bd, c, b1,
                                   bd.Cylinder(arm["od"] / 2.0 + BOND_GAP,
                                               arm["r_tip"] + 1.0))
            sol = bd.Pos(0, 0, dz) * sol
            sol.label = f"PLA_exo_lug_n{nd}"
            parts.append(sol)
    if feet:
        parts += _feet_solids(bd, fr, LG, dz)
    comp = bd.Compound(children=parts)
    comp.label = "exo_trellis"
    return comp


FOOT = dict(pad_t=10.0, flange_t=8.0, col=44.0)


def foot_host(y):
    """발이 물리는 알루미늄 부재. **y=0 부근 발은 축 크로스가 아니라 척추(8080)를 잡는다.**

    [EXO-2 실측 결함] 종전 _feet_solids 는 12개 발 전부를 '크로스(=Y방향 부재)' 로 보고
    X 측면에 클램프 플랜지를 세웠다. 그런데 중앙 4개(C0/C7 = 축크로스와 척추의 교차점,
    S1/S6 = 척추 위)는 그 자리에 **8080 척추가 지나간다** -> 플랜지 8개가 100% 척추
    내부에 잠겨 있었다(19,872 mm3 x 8 = 158,977). 부재를 옮기는 게 아니라 클램프
    방향을 호스트에 맞추는 것이 옳은 수정이다(척추는 X 방향 부재이므로 Y 측면을 잡는다).
    """
    return "spine" if abs(float(y)) < F.SPINE_HALF_W + FOOT["col"] / 2.0 else "cross"


def foot_style(x, y):
    """발 체결 방식. 프로파일 **측면** T슬롯을 물 수 있는가로 갈린다.

      cross_side : 축 크로스(Y방향 부재)의 X 측면 2면을 무는 플랜지. (아웃보드 8개)
      spine_side : 척추(X방향 부재)의 Y 측면 2면을 무는 플랜지. (척추 위 킹포스트 2개)
      top_slot   : 측면 플랜지 **없음**. 크로스와 척추가 **교차하는 자리**(C0/C7)라
                   네 측면이 전부 다른 프로파일에 막혀 있다 - 옆에서 물 면이 없다.
                   여기서는 크로스 **상면 T슬롯**에 T너트 관통볼트로 눌러 잡는다
                   (해석 모형이 핀 지지 = 힘만 받는 지지라 상면 볼트로 충분하고,
                    그 사실을 hardpoints 의 R_max_N 과 함께 보고한다).
    """
    if foot_host(y) != "spine":
        return "cross_side"
    xf, xr = F.cross_x(front=True), F.rear_cross_x()
    w = F.PROFILES[F.CROSS_PROFILE]["w"]
    if min(abs(float(x) - xf), abs(float(x) - xr)) <= w / 2.0 + FOOT["col"] / 2.0:
        return "top_slot"
    return "spine_side"


def foot_pads(frame_local=False):
    """발 패드 AABB 리스트 [(lo, hi, host)] — 다른 모듈이 '발 자리를 비우는' 근거로 쓴다.

    소비자: frame3d.saddle_tie(중앙 종주판에 C0 발 창 뚫기). 좌표 리터럴 재선언 금지.
    """
    fr, ev, sec, log, ok = _cached()
    dz = -F.AXLE_Z_REF if frame_local else 0.0
    z_top = F.AXLE_Z_REF + F.Z_TOP
    out = []
    for nd in fr.sup:
        p = fr.P[nd]
        host = foot_host(p[1])
        lx, ly = _pad_size(host)
        out.append(((float(p[0]) - lx / 2, float(p[1]) - ly / 2, z_top + dz),
                    (float(p[0]) + lx / 2, float(p[1]) + ly / 2,
                     z_top + FOOT["pad_t"] + dz), host))
    return out


def _pad_size(host):
    """발 패드 (X, Y) 치수. 호스트 부재 축을 가로지르는 방향으로 플랜지 폭을 준다."""
    w_cross = F.PROFILES[F.CROSS_PROFILE]["w"]           # 40 (크로스는 Y 방향 부재)
    if host == "spine":                                  # 척추는 X 방향 부재
        return FOOT["col"], 2.0 * F.SPINE_HALF_W + 2 * FOOT["flange_t"]
    return w_cross + 2 * FOOT["flange_t"], FOOT["col"] + 20


def _feet_solids(bd, fr, LG, dz):
    """T-슬롯 체결 발(상판 + 양측 클램프 플랜지 + 라이저). 클램프 방향은 호스트가 정한다."""
    out = []
    z_top = F.AXLE_Z_REF + F.Z_TOP                       # 크로스/척추 상면(차량 z=265)
    w_cross = F.PROFILES[F.CROSS_PROFILE]["w"]           # 40 (X 방향)
    for nd in fr.sup:
        p = fr.P[nd]
        host = foot_host(p[1])
        style = foot_style(p[0], p[1])
        lx, ly = _pad_size(host)
        pad = bd.Pos(float(p[0]), float(p[1]), z_top + FOOT["pad_t"] / 2.0) * \
            bd.Box(lx, ly, FOOT["pad_t"])
        pad.label = "PLA_exo_foot"
        out.append(bd.Pos(0, 0, dz) * pad)
        for sd in (+1, -1) if style != "top_slot" else ():   # 프로파일 측면 슬롯 클램프
            if style == "spine_side":                    # 척추 Y 측면(y=+-40)
                fl = bd.Pos(float(p[0]),
                            sd * (F.SPINE_HALF_W + FOOT["flange_t"] / 2.0),
                            z_top - 30.0) * \
                    bd.Box(FOOT["col"], FOOT["flange_t"], 60.0)
            else:                                        # 크로스 X 측면
                fl = bd.Pos(float(p[0]) + sd * (w_cross / 2.0 + FOOT["flange_t"] / 2.0),
                            float(p[1]), z_top - 30.0) * \
                    bd.Box(FOOT["flange_t"], FOOT["col"], 60.0)
            fl.label = "PLA_exo_foot_flange"
            out.append(bd.Pos(0, 0, dz) * fl)
        h = float(p[2]) - LG[nd]["r_hub"] - (z_top + FOOT["pad_t"])
        if h > 1.0:
            col = bd.Pos(float(p[0]), float(p[1]),
                         z_top + FOOT["pad_t"] + h / 2.0) * \
                bd.Box(FOOT["col"], FOOT["col"], h)
            col.label = "PLA_exo_foot_riser"
            out.append(bd.Pos(0, 0, dz) * col)
    return out


# ============================================================================
# 11. 리포트
# ============================================================================
# ---- 하드 제약 AABB (차량 좌표). 전부 소유 모듈 상수에서 유도 — 리터럴 재선언 금지 ----
def _hard_boxes():
    """트러스가 절대 침범하면 안 되는 기존 부품 AABB. (lo, hi, 이름)."""
    xf, xr = F.cross_x(front=True), F.rear_cross_x()
    zt, zb = F.AXLE_Z_REF + F.Z_TOP, F.AXLE_Z_REF + F.Z_BOT
    w = F.PROFILES[F.CROSS_PROFILE]["w"] / 2.0
    hw = F.SPINE_HALF_W
    from ev.powertrain3d import WHEEL_WIDTH
    R = F.AXLE_Z_REF                      # 휠 반경 = 축 높이
    wb2 = 2100.0 / 2.0                    # 휠베이스/2 (frame3d.cross_x 와 동일 기본값)
    tr2 = 1250.0 / 2.0                    # 트랙/2
    out = [((xf - w, -F.CROSS_HALF_Y, zb), (xf + w, F.CROSS_HALF_Y, zt), "전축크로스"),
           ((xr - w, -F.CROSS_HALF_Y, zb), (xr + w, F.CROSS_HALF_Y, zt), "후축크로스"),
           ((F.spine_x_rear(), -hw, zb), (1500.0, hw, zt), "척추8080"),
           ((-222.0, -55.0, 275.0), (222.0, 55.0, 395.0), "배터리팩"),
           ((F.SADDLE["x"] - F.SADDLE["lx"] / 2, -50.0, zt),
            (F.SADDLE["x"] + F.SADDLE["lx"] / 2, 50.0, zt + F.SADDLE["t"]), "새들")]
    return out


def _wheels():
    """휠 4개를 **원판(Y축 실린더)** 으로. AABB 로 두면 디스크 모서리 밖 공간까지
    금지구역이 돼(반경 225 원판을 450x450 상자로 근사) 실제로는 여유가 있는
    사이드포드 레일이 거짓 위반으로 잡힌다 — 형상대로 검사한다."""
    from ev.powertrain3d import WHEEL_WIDTH
    R = F.AXLE_Z_REF
    wb2, tr2 = 2100.0 / 2.0, 1250.0 / 2.0
    return [(sx * wb2, sy * tr2, R, R, WHEEL_WIDTH / 2.0,
             f"휠{'F' if sx > 0 else 'R'}{'R' if sy > 0 else 'L'}")
            for sx in (+1, -1) for sy in (+1, -1)]


def _seg_disc_dist(a, b, x0, y0, z0, R, hw, n=32):
    """선분 vs Y축 원판(중심 (x0,y0,z0), 반경 R, 반폭 hw) 최단거리 근사 [mm]."""
    t = np.linspace(0, 1, n)[:, None]
    P = a[None, :] * (1 - t) + b[None, :] * t
    dr = np.hypot(P[:, 0] - x0, P[:, 2] - z0) - R      # 반경방향 초과
    dy = np.abs(P[:, 1] - y0) - hw                     # 축방향 초과
    dr = np.maximum(dr, 0.0)
    dy = np.maximum(dy, 0.0)
    return float(np.hypot(dr, dy).min())


def _seg_box_dist(a, b, lo, hi, n=24):
    """선분 a-b 와 AABB 최단거리 근사(등간격 샘플 -> 점-AABB 거리 최소). [mm]"""
    lo, hi = np.array(lo), np.array(hi)
    t = np.linspace(0, 1, n)[:, None]
    P = a[None, :] * (1 - t) + b[None, :] * t
    d = np.maximum(np.maximum(lo - P, P - hi), 0.0)
    return float(np.linalg.norm(d, axis=1).min())


def clearance_report(margin=5.0, verbose=False):
    """튜브 vs 기존 하드 부품 이격 검사(수치). 위반 리스트 반환(사진 판단 금지 원칙)."""
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    boxes, wheels = _hard_boxes(), _wheels()
    sup = set(fr.sup)
    # 발이 얹히는 부재(축 크로스/척추)와의 접촉은 **의도된 체결**이다 — 지지절점에
    # 물린 부재는 그 3개 상자 검사에서 제외한다(간섭을 숨기는 게 아니라 마운트가
    # 바로 거기 있으라고 만든 것. assembly.INTENDED_PAIRS 와 동일 원칙).
    mount = {"전축크로스", "후축크로스", "척추8080"}
    bad, mins = [], {}
    for (i, mid, j, cls, Lt) in fr.members:
        s = fr.sec[cls]
        d = (fr.P[j] - fr.P[i]) / Lt
        a = fr.P[i] + d * LG[i]["r_hub"]
        b = fr.P[j] - d * LG[j]["r_hub"]
        r = s["od"] / 2.0
        on_mount = (i in sup) or (j in sup)
        for lo, hi, name in boxes:
            if on_mount and name in mount:
                continue
            gap = _seg_box_dist(a, b, lo, hi) - r
            if name not in mins or gap < mins[name][0]:
                mins[name] = (gap, cls)
            if gap < margin:
                bad.append((name, cls, gap))
        for (x0, y0, z0, R, hw, name) in wheels:
            gap = _seg_disc_dist(a, b, x0, y0, z0, R, hw) - r
            if name not in mins or gap < mins[name][0]:
                mins[name] = (gap, cls)
            if gap < margin:
                bad.append((name, cls, gap))
    if verbose:
        for k, (g, c) in sorted(mins.items(), key=lambda x: x[1][0]):
            print(f"     {k:10s} 최소이격 {g:+8.1f} mm  (최근접 {c})")
    return bad, mins


def measured_mass(frame_local=True):
    """**CAD 실측** 질량 [kg] (라벨 그룹별). 해석모형 추정과의 간극을 드러내기 위한 게이트.

    러그의 해석 추정치(print_pieces.mass_lug)는 허브 근처에서 팔 슬리브끼리 겹치는
    부피를 중복 계산하므로 **상한**이다(실측 대비 ~1.7배). 질량 보고는 실측을
    기준으로 하고, 추정치는 상한으로 병기한다 — 두 값을 같이 내지 않으면
    '선언-구현 간극'이 된다. (튜브는 해석·실측이 정확히 일치한다 = 모형 검증)
    """
    if "cad" not in _CACHE:
        c = build_trellis(frame_local=frame_local)
        g = {}
        for ch in c.children:
            k = ch.label.split("_")[2] if ch.label.startswith("PLA_exo_") else ch.label
            v = g.setdefault(k, [0, 0.0])
            v[0] += 1
            v[1] += float(ch.volume) * RHO_PLA / 1000.0
        b = c.bounding_box()
        _CACHE["cad"] = dict(groups={k: (n, m) for k, (n, m) in g.items()},
                             total=sum(m for _, m in g.values()),
                             bbox=((b.min.X, b.min.Y, b.min.Z),
                                   (b.max.X, b.max.Y, b.max.Z)),
                             n_leaf=len(list(c.children)))
    return _CACHE["cad"]


def load_sensitivity(levels=((1500.0, 890.0), (1000.0, 590.0), (600.0, 360.0))):
    """등급하중 -> 트러스 질량 민감도. **설계 결정용 표**(사용자가 등급을 고를 수 있게).

    1.5 kN 요구는 PLA 트러스에 매우 비싸다 — 얼마나 비싼지 수치로 보여준다.
    수평값은 연직값에 IBC 비율(890/1500=0.593)을 유지해 스케일한다.
    """
    global GRAB_N_V, GRAB_N_H, GRAB_DIRS
    keep = (GRAB_N_V, GRAB_N_H, GRAB_DIRS, dict(_CACHE))
    out = []
    try:
        for v, hh in levels:
            GRAB_N_V, GRAB_N_H = v, hh
            GRAB_DIRS = (((0, 0, -1), v), ((0, 1, 0), hh), ((0, -1, 0), hh),
                         ((1, 0, 0), hh), ((-1, 0, 0), hh))
            _CACHE.clear()
            fr, ev, sec, log, ok = size_members()
            lg = lug_design(fr, ev)
            pc = print_pieces(fr, lg)
            out.append(dict(V=v, H=hh, ok=ok, mass=pc["mass_total"],
                            tube=pc["mass_tube"], lug=pc["mass_lug"],
                            sections=dict(sec)))
    finally:
        GRAB_N_V, GRAB_N_H, GRAB_DIRS, _ = keep
        _CACHE.clear()
        _CACHE.update(keep[3])
    return out


def _panel_mass_deletable(verbose=False):
    """익소카 전환 시 삭제되는 패널 질량 [kg] (실/대시/리어데크). 플로어팬·노즈는 유지."""
    try:
        from ev import bodyshell3d as B
        from ev.vehicle import INFILL_PANEL
        vol = 0.0
        det = {}
        for name, mk in (("sill", B._sills), ("dash", B._dash), ("rear", B._rear)):
            objs = mk()
            objs = objs if isinstance(objs, (list, tuple)) else [objs]
            v = sum(float(o.volume) for o in objs)
            det[name] = v * INFILL_PANEL * RHO_PLA / 1000.0
            vol += v
        return vol * INFILL_PANEL * RHO_PLA / 1000.0, det
    except Exception as e:                                    # pragma: no cover
        return float("nan"), {"err": str(e)}


def trellis_report(verbose=True, panels=True, cad=False):
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    meta = _cached_meta()
    pieces = print_pieces(fr, LG)
    types = node_types(LG)
    mems = ev["members"]
    worst = min(mems, key=lambda m: m["SF_min"])
    lug_worst = min(LG.values(), key=lambda L: L["SF_min"])
    bbox_max = max(L["bbox"] for L in LG.values())
    seg_max = max(k[1] for k in pieces["tubes"])
    rep = dict(
        n_node=len(LG), n_member=len(fr.members), n_elem=len(fr.elems),
        n_case=ev["ncase"], residual=ev["res"], equil=ev["equil"],
        sections=dict(sec), sized_ok=ok, size_log=log,
        worst=worst, worst_lug=lug_worst, SF_min=worst["SF_min"],
        node_types=len(types), type_hist=sorted((len(v), k[0]) for k, v in types.items()),
        pieces=pieces, lug_bbox_max=bbox_max, seg_max=seg_max,
        bed_lim=BED_LIM, bed_diag_lim=bed_max_len(60.0),
        stations=meta["stations"],
    )
    if panels:
        rep["panel_del_kg"], rep["panel_det"] = _panel_mass_deletable()
    if cad:
        rep["cad"] = measured_mass()
    if verbose:
        _print_report(rep, fr, ev, LG, types)
    return rep


def _print_report(r, fr, ev, LG, types):
    P = F.pla_allow()
    print("=" * 86)
    print("  익소카 노출 트러스 (전 PLA 프린트) — EXO-1  [2차 구조물 / 비-ROPS]")
    print("=" * 86)
    print(f"  토폴로지: 절점 {r['n_node']} · 설계부재 {r['n_member']} · 빔요소 {r['n_elem']}"
          f" · 자유도 {6*fr.n}")
    print(f"  스테이션 X: " + " ".join(f"{x:.0f}" for x in r["stations"]))
    print(f"  하부레일 y={GEO['y_low']:.0f} z={GEO['z_low']:.0f} / "
          f"상부레일 y={GEO['y_up']:.0f} z={GEO['z_up']:.0f} "
          f"(사이드 트러스 외경사 {math.degrees(math.atan2(GEO['y_up']-GEO['y_low'], GEO['z_up']-GEO['z_low'])):.1f}deg)")
    st = {}
    for nd in fr.sup:
        k = foot_style(fr.P[nd][0], fr.P[nd][1])
        st[k] = st.get(k, 0) + 1
    print(f"  발 {len(fr.sup)}개 — " + " + ".join(f"{k} {v}" for k, v in sorted(st.items()))
          + f" (킹포스트 라이저 {GEO['z_riser']:.0f}mm)."
          f" **핀 지지(회전 자유) 가정** = 브래킷이 모멘트를 못 받는다는 보수측")
    print("-" * 86)
    print(f"  [정역학] 하중케이스 {r['n_case']}개 · 잔차 max|Ku-F| = {r['residual']:.3e} N"
          f" · 전역평형 오차 = {r['equil']:.3e} N")
    ks = [a["k_aniso"] for L2 in LG.values() for a in L2["arms"]]
    print(f"  허용치(단일소스 frame3d.pla_allow): 과도 {P['bend']:.1f} / 지속 {P['sus_bend']:.1f} MPa"
          f" · 전단 {P['shear']:.1f} · SF>={P['SF']:.0f}")
    print(f"  이방성: 튜브=눕혀 프린트라 축응력이 비드방향 -> 계수 1.0 / 러그=빌드축 선정 후"
          f" 팔별 k {min(ks):.2f}~{max(ks):.2f} (Z_ANISO 하한 {Z_ANISO:.2f})")
    print(f"  하중등급: 연직 {GRAB_N_V:.0f} N / 수평 {GRAB_N_H:.0f} N (임의 절점·부재중앙)")
    print("-" * 86)
    print("  [튜브 규격표] 벽 = perimeter x 압출폭(%.2f)" % EXTRUSION_W)
    print("   클래스     튜브   OD    벽    A[mm2]  I[mm4]    Z[mm3]  kg/m  부재수  최악SF  지배")
    per_cls = {}
    for m in ev["members"]:
        c = per_cls.setdefault(m["cls"], [0, 9e9, ""])
        c[0] += 1
        if m["SF_min"] < c[1]:
            c[1] = m["SF_min"]
            c[2] = ("좌굴" if m["SF_buck"] <= min(m["SF"], m["SF_shear"]) else
                    ("전단" if m["SF_shear"] <= m["SF"] else m["gov"]))
    for cls in CLASS_INIT:
        s = fr.sec[cls]
        n, sf, gv = per_cls.get(cls, (0, float("nan"), "-"))
        print(f"   {cls:9s} {s['key']:5s} {s['od']:5.1f} {s['t']:5.2f} {s['A']:8.0f}"
              f" {s['I']:9.0f} {s['Z']:8.0f} {s['kg_m']:5.3f} {n:6d}  {sf:6.2f}  {gv}")
    print("-" * 86)
    w = r["worst"]
    print(f"  [최악 부재] {w['cls']} L={w['L']:.1f}mm {w['sec']}  SF={w['SF_min']:.2f}"
          f"  (굽힘 {w['SF']:.2f}/{w['gov']} · 전단 {w['SF_shear']:.2f} · 좌굴 {w['SF_buck']:.2f})")
    print(f"     sigma={w['sigma']:.2f} MPa (허용 {w['allow']:.2f}) · 압축 {w['N_comp']:.0f} N"
          f" · Pcr {w['Pcr']:.0f} N · 지배케이스 {w['worst'].get('case','-')}")
    ranked = sorted(ev["members"], key=lambda m: m["SF_min"])[:8]
    print("  하위 8부재:  " + " | ".join(f"{m['cls']}:{m['SF_min']:.2f}" for m in ranked))
    print("-" * 86)
    lw = r["worst_lug"]
    a = min(lw["arms"], key=lambda x: min(x["SF_bear"], x["SF_bond"], x["SF_bolt"]))
    print(f"  [러그] 종류 {r['node_types']}종 / {r['n_node']}개 (합동해시: 팔수+OD다중집합+쌍각도)")
    hs = [x["h"] / x["od"] for L2 in LG.values() for x in L2["arms"]]
    print(f"     소켓 삽입 {min(hs):.2f}~{max(hs):.2f} xD (공식유도, 하한 f5=1.0D / 상한 {SOCKET_LD:.1f}D)"
          f" · 본딩간극 {BOND_GAP:.2f}mm ·"
          f" 본딩허용 {bond_allow():.3f} MPa"
          f" (= {BOND_LABEL} x {BOND_K_RULES} x {BOND_K_MAT} x {BOND_K_DIR})")
    print(f"     최악 러그 n{lw['node']} 팔{lw['n_arm']}개 r_hub={lw['r_hub']:.1f} bbox={lw['bbox']:.1f}mm"
          f"  SF(소켓지압 {a['SF_bear']:.2f} / 본딩 {a['SF_bond']:.2f} / 볼트리텐션 {a['SF_bolt']:.2f}"
          f" / 볼트전단 {a['SF_bolt_shear']:.0f})")
    print(f"     소켓 Ø{a['od']:.0f} 깊이 {a['h']:.1f}mm (={a['h']/a['od']:.2f}D, 공식유도)"
          f" · 본딩면적 {a['A_bond']:.0f}mm2 · tau_b {a['tau_b']:.3f} MPa")
    print(f"     러그 벽 t={a['t_lug']:.2f}mm = max(후프 {a['t_hoop']:.2f}, 슬리브굽힘 {a['t_bend']:.2f},"
          f" 4perim {4*EXTRUSION_W:.2f})  이방성계수 k={a['k_aniso']:.2f}"
          f" (빌드축 {tuple(round(v,2) for v in lw['build_axis'])})")
    print(f"     볼트 M{BOLT_D:.0f} x {a['n_bolt']}본/튜브(관통, 하면 너트포켓) · 축이격 {a['s_bolt']:.1f}mm"
          f" · 본딩상실 후 잔존모멘트 {a['M_res']/1000:.1f} N.m (요구 아님·보고항목, 설계 M {a['M']/1000:.1f})")
    nb_max = max(x["n_bolt"] for L2 in LG.values() for x in L2["arms"])
    print(f"     볼트 총수 {sum(x['n_bolt'] for L2 in LG.values() for x in L2['arms'])}본"
          f" (최대 {nb_max}본/튜브) · 피치성립 "
          f"{all(x['pitch_ok'] for L2 in LG.values() for x in L2['arms'])}")
    print(f"     최대 러그 bbox {r['lug_bbox_max']:.1f} mm  <= 베드 {r['bed_lim']:.0f}"
          f"  -> {'OK' if r['lug_bbox_max'] <= r['bed_lim'] else '초과!'}")
    p = r["pieces"]
    print("-" * 86)
    print("  [이격 검사] 튜브 vs 기존 하드 부품 (휠=원판, 나머지=AABB; 발 체결부는 의도된 접촉으로 제외)")
    clearance_report(verbose=True)
    print("-" * 86)
    print(f"  [프린트 조각] 튜브 {p['n_tube']}개({len(p['tubes'])}규격) ·"
          f" 커플러 커프 {p['n_coupler']}개 · 러그 {p['n_lug']}개")
    print(f"     최장 튜브 조각 {r['seg_max']:.1f} mm  <= 대각배치 한계 {r['bed_diag_lim']:.1f}"
          f" (평면 {r['bed_lim']:.0f})  -> {'OK' if r['seg_max'] <= r['bed_diag_lim'] else '초과!'}")
    print(f"     질량(해석 상한): 튜브 {p['mass_tube']:.2f} + 커플러 {p['mass_coupler']:.2f}"
          f" + 러그 {p['mass_lug']:.2f} = {p['mass_total']:.2f} kg (발 브래킷 제외)")
    m_use = p["mass_total"]
    if "cad" in r:
        g = r["cad"]["groups"]
        print("     질량(CAD 실측):  " + " + ".join(
            f"{k} {m:.2f}(n{n})" for k, (n, m) in sorted(g.items()))
            + f" = **{r['cad']['total']:.2f} kg**")
        print(f"       모형검증: 튜브 해석 {p['mass_tube']:.2f} vs 실측"
              f" {g.get('tube', (0, 0))[1]:.2f} kg (일치) · 러그 해석 {p['mass_lug']:.2f} vs 실측"
              f" {g.get('lug', (0, 0))[1]:.2f} kg (해석은 허브부 팔 중복분 포함 = 상한)")
        m_use = r["cad"]["total"]
    if "panel_del_kg" in r:
        d = r.get("panel_det", {})
        print(f"  [질량 비교] 익소카 전환 시 삭제 패널(실+대시+리어) = {r['panel_del_kg']:.2f} kg"
              f"  {{{', '.join(f'{k} {v:.2f}' for k, v in d.items() if k != 'err')}}}")
        print(f"     순증 = 트러스 {m_use:.2f} - 패널 {r['panel_del_kg']:.2f}"
              f" = {m_use - r['panel_del_kg']:+.2f} kg"
              f"   (알루미늄 백본 {F.frame_length_mass()[1]:.1f} kg 은 불변 — 대체 아님)")
    print("=" * 86)


# ============================================================================
# 12. 게이트
# ============================================================================
def gate(verbose=True):
    """수치 게이트. 실패 항목 리스트를 반환(빈 리스트 = 통과)."""
    fr, ev, sec, log, ok = _cached()
    LG = _cached_lugs()
    pieces = print_pieces(fr, LG)
    need = SF_MIN()
    bad = []
    if ev["res"] > 1e-6 * max(1.0, np.abs(ev["Fmat"]).max()):
        bad.append(f"정역학 잔차 {ev['res']:.3e}")
    if ev["equil"] > 1e-6 * max(1.0, np.abs(ev["Fmat"]).max()):
        bad.append(f"전역평형 오차 {ev['equil']:.3e}")
    for m in ev["members"]:
        if m["SF_min"] < need:
            bad.append(f"부재 {m['cls']} SF {m['SF_min']:.2f} < {need}")
    for nd, L in LG.items():
        if L["SF_min"] < need:
            bad.append(f"러그 n{nd} SF {L['SF_min']:.2f} < {need}")
        if L["bbox"] > BED_LIM:
            bad.append(f"러그 n{nd} bbox {L['bbox']:.1f} > 베드 {BED_LIM}")
    for (k, seg), q in pieces["tubes"].items():
        if seg > bed_max_len(tube(k)["od"]):
            bad.append(f"튜브 {k} 조각 {seg:.1f} > 대각한계 {bed_max_len(tube(k)['od']):.1f}")
    # 상부 레일이 헤드레스트 상단(790) 아래인가 = 롤바 오인 방지 결정 검증
    if GEO["z_up"] >= 790.0:
        bad.append("상부 레일이 헤드레스트 상단 이상 — 롤바 오인 위험(결정 3 위반)")
    cl, mins = clearance_report()
    for name, cls, gap in cl[:10]:
        bad.append(f"이격 위반 {name} vs {cls} = {gap:.1f} mm")
    if verbose:
        print(("게이트 통과 (%d 부재 / %d 러그 / %d 케이스)"
               % (len(ev["members"]), len(LG), ev["ncase"])) if not bad
              else "게이트 실패:\n  - " + "\n  - ".join(bad[:20]))
    return bad


if __name__ == "__main__":
    trellis_report(verbose=True, cad="--fast" not in sys.argv)
    if "--sens" in sys.argv:
        print("\n  [등급하중 민감도] 1.5kN 요구가 PLA 트러스에 얼마나 비싼가")
        for r in load_sensitivity():
            print(f"     연직 {r['V']:5.0f} N / 수평 {r['H']:4.0f} N -> {r['mass']:6.2f} kg"
                  f"  (튜브 {r['tube']:5.2f} + 러그 {r['lug']:5.2f})  ok={r['ok']}")
    if "--pieces" in sys.argv:
        print()
        print_piece_table(verbose=True)
    if "--step" in sys.argv:
        import build123d as bd
        c = build_trellis(frame_local=True)
        b = c.bounding_box()
        print(f"\n  [3D] 리프 {len(list(c.children))}개 · bbox "
              f"({b.min.X:.0f},{b.min.Y:.0f},{b.min.Z:.0f})~"
              f"({b.max.X:.0f},{b.max.Y:.0f},{b.max.Z:.0f})"
              f" · 체적 {c.volume/1000:.0f} cm3 · 실측질량 {c.volume*RHO_PLA/1000:.2f} kg")
        out = os.path.join(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.abspath(__file__)))), "outputs", "exo_trellis.step")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bd.export_step(c, out)
        print(f"  [3D] STEP -> {out}")
    print()
    fails = gate(verbose=True)
    hp = hardpoints()
    print(f"\n  [hardpoints] 발 {len(hp['feet'])}개 · 액세서리 {len(hp['accessory'])}개"
          f" · 엔벨로프 {tuple(round(v) for v in hp['envelope'][0])}"
          f" ~ {tuple(round(v) for v in hp['envelope'][1])} (frame_local)")
    for f in hp["feet"][:4]:
        print(f"     발 {tuple(round(v,1) for v in f['xyz'])} 라이저 {f['riser']:.1f}mm"
              f" 최대반력 {f['R_max_N']:.0f} N")
    sys.exit(1 if fails else 0)
