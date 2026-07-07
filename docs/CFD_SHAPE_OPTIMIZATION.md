# CFD 수준 "완벽한 외형"을 위한 방법 — 자료조사 및 정리

목표: 지금의 저충실도(VLM+NeuralFoil) 외형을, **CFD가 실제로 잡아주는 완벽한 외형**
(필렛·접합부·박리 제어·면적법칙 등)으로 끌어올리려면 무엇이 필요한지 조사·정리.

> 결론 먼저: CFD로 "완벽한 외형"을 얻는 정식 경로는 **RANS CFD + adjoint 형상 최적화**다.
> 기술적으로 확립돼 있으나 **메시·계산량·전문성** 비용이 크다. 랩탑에서는 2D·소규모까지,
> 전기체 형상 최적화는 **HPC/클라우드 + 수일~수주**가 현실이다. 그래서 실무는 대개
> **① 개념설계(지금 도구)로 형상 확정 → ② CFD는 소수 검증/국부 최적화**로 쓴다.

---

## 1. "완벽한 외형"이란 — CFD가 실제로 잡아주는 것

VLM/패널법이 **못 보는** 것, 즉 CFD라야 잡히는 것:

- **접합부 간섭항력**(wing–fuselage junction): 2차 유동·말굽와류·후연 박리
- **필렛/스트레이크 효과**: 접합부 와류 강도를 **50–70% 저감** 가능
- **면적법칙(area-rule)**: 날개 LE 부근 동체 단면 축소·TE 부근 확대가 항력 저감 —
  "정면적 축소보다 2차유동 완화가 더 중요"
- **국부 박리·천이·후류**, 실속 거동, 압축성 충격파(고속)

(출처: [Wing–Fuselage Intersection Min. Interference Drag, MDPI Aerospace 2025](https://www.mdpi.com/2226-4310/12/5/369),
[CFD of wing-body junction](https://www.researchgate.net/publication/319184852))

---

## 2. 왜 지금 도구로는 안 되나 (요약)

| 방법 | 물리 | 필렛/접합부 | 비용 |
|---|---|---|---|
| VLM(AVL)·패널 | 비점성 포텐셜류 | ❌ | 초 |
| XFOIL | 2D 점성(패널+BL) | ❌(2D) | 초 |
| **RANS CFD** | **3D 점성 Navier-Stokes** | **✅** | 시간~일 |

필렛은 3D 점성 접합부 현상 → **RANS가 유일**.

---

## 3. CFD 전체 워크플로우

```
[CAD 외형(STEP/STL)]  ← 지금 solid.py가 생성
     │
[표면 준비/치유]  (누수 없는 watertight STL)
     │
[볼륨 메시 생성]  ← 최난관
   경계층(prism/hex) + 원방(farfield) 20~30 시위
     │
[RANS 솔버]  SU2 / OpenFOAM
   난류모델 SA 또는 k-ω SST, 수렴까지 수천 iter
     │
[후처리]  CL/CD/Cp/유선, 박리·와류 확인 (ParaView)
     │
[형상 최적화 루프]  adjoint 민감도 → FFD 변형 → 재해석 (반복)
```

---

## 4. CFD 기반 형상 최적화 (핵심: adjoint + FFD)

무차별 파라미터 스윕은 설계변수 수에 비례해 폭발한다. 정석은 **adjoint**:

- **Adjoint의 힘**: 목적함수(예: CD)의 **모든 설계변수에 대한 기울기**를 —
  설계변수가 수백~수천 개라도 — **유동해석 1회 수준의 추가비용**으로 계산.
- **SU2 파이프라인** (오픈소스 표준):
  1. **FFD(Free-Form Deformation)** 상자로 형상 파라미터화(B-스플라인 제어점)
  2. `SU2_CFD` 유동해석 → `SU2_CFD_AD`(이산 adjoint, 자동미분)로 민감도
  3. `SU2_DOT`로 설계변수에 민감도 투영, `SU2_DEF`로 메시 변형
  4. **BFGS** 최적화기로 형상 갱신 → 수렴까지 반복
- 접합부 최적화는 **CAD 기반 파라미터화 + 이동 교차선(moving intersection)**까지 필요

(출처: [Efficient Design w/ Discrete Adjoint in SU2](https://www.researchgate.net/publication/303902856),
[2D Grad-based Shape Opt w/ FFD in SU2](https://jst.vn/index.php/ssad/article/view/1037),
[Wing-body junction CAD-based optimisation](https://www.sciencedirect.com/science/article/abs/pii/S1270963816312330))

---

## 5. 필렛/접합부 최적화 — 구체적 방법 (사용자 관심사)

정식 절차:
1. 전기체(날개+동체) 3D RANS 메시 — **접합부 경계층 정밀 해상** 필수
2. 목적함수 = 순항 CD(간섭항력 포함), 제약 = 양력·용적
3. 접합부/필렛 표면을 FFD 또는 RBF 메시 모핑으로 파라미터화
4. adjoint 민감도로 필렛 반경·필렛 종단면·동체 단면적 분포를 최적화
5. 검증: 접합부 와류·후연 박리 감소 확인

**알려진 설계 지침**(계산 없이도 유용):
- 필렛/페어링 추가 → 접합부 와류 **50–70%↓**
- **동체 단면: 날개 LE에서 축소, TE에서 확대**(국부 면적법칙)

(출처: [Glider fuselage-wing junction opt w/ RBF morphing](https://www.researchgate.net/publication/309529923),
[MDPI Aerospace 2025](https://www.mdpi.com/2226-4310/12/5/369))

---

## 6. 요구사항의 현실 (메시·계산량)

**경계층 해상(y+)이 비용을 좌우**:
- **wall-resolved(y+≈1)**: 벽까지 완전 해상, 경계층 내 **10–15셀**, SA 난류모델 적합.
  y+30 대비 벽면 간격 **~30배 세밀** → 셀 수 급증
- **wall-function(y+ 30–300)**: 근사, 셀 수 대폭↓, 정밀도↓

**규모 감(자동차 외부공력 사례, 항공기도 유사 규모)**:
| 방식 | 셀 수 | 런타임 |
|---|---|---|
| wall-function | 20–40 M | 8–16 h @ 96코어 |
| wall-resolved | 500 M–2 B | 수일~수주 |
- 전기체 wall-resolved는 wall-function 대비 **10–50배 셀**
- 표면: 유동방향 **~100셀/부품**이 통상

→ **1회 해석도 무거운데, 최적화는 그 수십 배.** 랩탑 단독으로 전기체 형상 최적화는 비현실적.

(출처: [RANS best practices review](https://www.researchgate.net/publication/337756101),
[LEAP: y+ & wall functions](https://www.leapaust.com.au/blog/cfd/tips-tricks-turbulence-wall-functions-and-y-requirements/))

---

## 7. 도구 선택

| 용도 | 도구 | 비고 |
|---|---|---|
| 솔버(외부공력·최적화) | **SU2** | adjoint 형상최적화 내장, 비정형 메시 |
| 솔버(범용) | **OpenFOAM** | 강력하나 워크플로우 분절(메싱·후처리 별도), TCO 높음 |
| 메싱 | snappyHexMesh(OF) / gmsh / Pointwise(상용) | snappyHexMesh는 STL+배경메시 필요 |
| 후처리 | ParaView | |
| 2D 에어포일 | SU2 2D RANS | 랩탑서 현실적 |

(출처: [Open source CFD 비교](https://www.resolvedanalytics.com/theflux/comparing-cfd-software-part-2-open-source-cfd-software-packages),
[snappyHexMesh 문서](https://www.openfoam.com/documentation/user-guide/4-mesh-generation-and-conversion/4.4-mesh-generation-with-the-snappyhexmesh-utility))

---

## 8. 스마트 대안 — ML 대체모델 (권장 검토)

브루트포스 CFD 대신 **ML 서로게이트**가 급부상. 이 프로젝트는 이미 **NeuralFoil**
(XFOIL 학습 신경망)을 쓰는데, 3D 버전이 이 방향이다:
- **CFD 데이터셋으로 학습한 신경망**이 형상→항력을 즉시 예측 → 최적화 루프에 넣어도 빠름
- 사례: DrivAerML·AhmedML(자동차 RANS 데이터셋), BlendedNet++(BWB 항공기 역설계),
  TripOptimizer(Triplane VAE로 3D 형상 최적화)
- 장점: 추론 밀리초, 미분가능 → 최적화 친화. 단점: 학습 데이터 범위 밖은 부정확

(출처: [DrivAerML](https://arxiv.org/pdf/2408.11969), [BlendedNet++](https://arxiv.org/pdf/2512.03280),
[TripOptimizer](https://arxiv.org/pdf/2509.12224))

---

## 9. 이 프로젝트를 위한 현실적 단계 로드맵

**원칙: 개념설계로 형상 확정 → CFD는 검증/국부 최적화에 국한.**

| 단계 | 내용 | 랩탑 현실성 |
|---|---|---|
| C0 | 지금(VLM+XFOIL+AVL)로 형상·크기 확정 | ✅ 완료 |
| **C1** | **2D 에어포일 RANS**(SU2, gmsh 메시) — 진짜 CFD 검증 | ⚠️ 가능(내 작업 수시간·리스크) |
| C2 | **3D 날개 단독 RANS** 1회 — 유도/점성 항력 정밀 | ⚠️ 무겁게 가능(수시간, 메싱 난이도↑) |
| C3 | **전기체 RANS 1회**(필렛 유/무 비교) — 간섭항력 실측 | ❌ 랩탑 한계(메싱·수렴 리스크 큼) |
| C4 | **adjoint 형상 최적화**(필렛·접합부) | ❌ HPC/클라우드 + 수일~수주 |
| ALT | **ML 서로게이트** 학습/이용 | 🔬 연구성, 데이터 필요 |

**권장**:
- "진짜 CFD를 돌렸다"는 실체가 목적 → **C1(2D RANS)**부터. (SU2 다운로드는 사용자 보안승인 필요)
- 필렛 간섭항력이 **정말** 중요 → **C3 1회 비교**를 클라우드(예: AWS/GCP HPC 인스턴스)에서.
- 형상 최적화를 반복하고 싶다 → **C4는 클라우드 HPC 전제** 또는 **ML 서로게이트 연구**.
- 대부분의 소형 UAV는 **C0에서 확정한 외형 + 8절의 설계지침(필렛·면적법칙)** 적용으로 충분.

---

## 10. 요약

- **완벽 외형 = RANS CFD + adjoint(FFD) 형상 최적화.** 기술은 확립, 병목은 **메시·계산량**.
- 필렛/접합부는 **3D 점성 현상** → CFD만 정확. 다만 **설계지침(필렛 추가, LE 축소·TE 확대)**은
  계산 없이도 적용 가능.
- 랩탑 단독은 **2D~소규모 검증**까지. 전기체 형상 최적화는 **HPC/클라우드/수일** 또는 **ML 대체**.
- 이 프로젝트 권장: **개념설계로 확정 → CFD는 소수 검증**. 반복 최적화가 필요하면 클라우드/ML.
