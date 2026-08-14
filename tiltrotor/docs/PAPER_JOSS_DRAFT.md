# JOSS 논문 드래프트 (정직판) — Top-10 #3 준비물

> Journal of Open Source Software 투고용 초안. JOSS는 **코드 자체를 피어리뷰**하는 무료 저널
> (250-1000단어 소프트웨어 논문 + 리뷰어가 설치·실행·테스트 검증) — 7009B 기술검토 인자를
> $0으로 L3에 올리는 경로. 아래 수치는 **전부 이 리포에서 실측된 값**(각 출처 파일 명기).
>
> ⚠️ 기존 `paper_draft.md`(리포 루트)의 결과 수치("연료효율 15% 향상, 중량 8% 감소, 예측오차
> 5% 이내")는 **이 툴에서 나온 적 없는 날조값** — 그대로 투고 금지. 본 드래프트로 대체 권장.

---

## Summary (영문 투고용 골격)

**tiltrotor-designer**: an integrated conceptual/preliminary design tool for small electric
quad-tiltrotor UAVs. A single `generate.py` run produces a multidisciplinary-optimized
design with manufacturing outputs (STEP/STL/BOM/drawings/flight-controller parameters)
and a NASA-STD-7009B credibility statement attached to every result.

Disciplines: VLM+NeuralFoil/XFOIL aero, BEMT+momentum rotor with Pitt-Peters dynamic
inflow, literature-grounded hover download w/ fountain (Felker/Potsdam), JSBSim 6-DOF,
MIL-STD-1797A cruise + ADS-33E hover handling qualities, whirl flutter (3 models),
modal p-k flutter, CalculiX FEM (solid/shell/buckling), CLT/Tsai-Wu composites,
rainflow+Miner PLA fatigue, Dryden continuous turbulence, CG/loading envelope,
mission-coupled battery electro-thermal, conversion corridor, Sobol + multi-fidelity
MFMC UQ, model-form uncertainty bands, RBDO reliability optimization.

## Statement of need

Open conceptual-design tools rarely carry their own V&V evidence. This tool's
distinguishing feature is a built-in credibility framework: formal code verification,
a curated public-data validation campaign, and honest epistemic-uncertainty reporting,
per NASA-STD-7009B / Oberkampf-Roy practice.

## Verification & validation evidence (실측값 — 리뷰어 재현 가능)

| 증거 | 값 | 재현 명령 |
|---|---|---|
| MMS 코드검증 (빔 FEM) | 관측차수 2.01/2.00/2.00 (예상 ~2), 절점 초수렴 <1e-10 | `tests/test_mms_beam.py` |
| 해석적 검증 스위트 | CLT 불변량 1e-12, 훨적분 2차수렴, BEMT 극한 | `tests/test_verification_suite.py` |
| 호버 FM 곡선 검증 | 5데이터셋 38점, 31/38 in ±0.05 (표-정확 JVX 17/17, 평균 -0.9%) | `validation/validate_hover_curve.py` |
| AGARD 445.6 플러터 | 저마하 2점 측정 V*가 무튜닝 예측 밴드 INSIDE, 주파수 ~1Hz | `validation/validate_agard445.py` |
| 검증 도메인 경계 | 고피치 COTS 프롭 정적 무효(+0.42 FM) 명시 | `validation/validate_uiuc_props.py` |
| MFMC 다충실도 UQ | NeuralFoil↔XFOIL ρ=0.998, 분산저감 76× | `tests/test_mfmc.py` |
| 블라인드 홀드아웃 | 검증/보정 분리 프로토콜 시행 | `docs/BLIND_HOLDOUT_PROTOCOL.md` |
| 신뢰성 자기평가 | 7009B CAS ~2.9/4, Validation 2/4 하드캡 명시 | `docs/VV_CREDIBILITY.md` |

## 투고 전 남은 작업 (체크리스트)

- [ ] 영문 paper.md (JOSS 형식: summary, statement of need, ~600단어) + paper.bib
- [ ] 설치 문서 정비: 클린 환경 `pip install` 경로 + AVL/XFOIL/Docker 선택의존 명시
- [ ] 예제 노트북/스크립트 1개 (리뷰어 10분 재현용: fast 모드 + 검증 스크립트)
- [ ] LICENSE 확인, CONTRIBUTING.md, 이슈 템플릿
- [ ] 저자·ORCID·아카이브(Zenodo DOI) 준비
- [ ] JOSS 제출 (https://joss.theoj.org) — 리뷰는 GitHub 이슈로 공개 진행, 수주-수개월

## 정직한 한계 문구 (논문에 그대로)

"The tool is validated at NASA-STD-7009B Level 2 (representative systems); its
predictions for any as-yet-unflown vehicle carry quantified but irreducible
extrapolation uncertainty until physical test. Validation domain boundaries
(e.g., static performance of high-pitch commercial propellers) are explicitly
declared where the models do not apply."
