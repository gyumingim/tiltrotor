# 로터 호버 다운로드 — 액추에이터 디스크 CFD (부분완료, 정직 기록)

호버에서 프로프로터 후류가 날개 위를 때려 **다운로드**(추력 손실)를 만든다. 툴은 이걸
상수 1.05(≈5%)로 근사한다. 이 케이스는 그걸 **물리 기반**(OpenFOAM 액추에이터 디스크)으로
재려는 시도다. **상태: 부분완료 — 정직히 기록.**

## 셋업 (`cfd/openfoam/rotor/`)
- 도메인: 날개 단면 위에 얇은 원통 cellZone(디스크). `topoSet`으로 존 생성.
- 디스크 = **고정 운동량원**(`fvOptions`의 `vectorSemiImplicitSource`, `U (0 0 -12.924)`)
  → 호버 추력을 아래로. simpleFoam(kOmegaSST)로 정상해. 디스크 OFF 토글로 기준 케이스.
- 설계값 반영: MTOW 6.46 kg, 로터 R 0.28 m, 로터 4개.

## 결과 (수렴한 disk-ON 1 케이스)
- simpleFoam 수렴(750 it, `End`). 날개 패치 수직력(다운로드) **총 z = −8.54 N**
  (압력 −8.535, 점성 −0.005 → 거의 전부 압력항 = 후류 동압).

## 정직한 한계 — 미완결
- **disk-OFF 기준 + 오프셋 스윕(d=0/0.20/0.30)** 비교연구가 중단됨(`offset_results.txt`에
  `STUDY_START`만 기록). 따라서 **다운로드 분율(= 다운로드/디스크추력)을 확정하지 못함** —
  기준 없는 절대 8.54 N만으론 툴의 1.05 인자와 정량 비교 불가.
- 단면 날개가 후류 전폭에 직접 노출된 배치라 실제(부분 노출)보다 **다운로드 과대** 소지.
- 정상해(simpleFoam)는 호버 재순환·비정상 후류를 평균화 — 다운로드 상한 성격.

## 완결하려면 (재현/후속)
```
cd cfd/openfoam/rotor && ./Allrun                       # disk-ON
foamDictionary -entry disk/active -set false constant/fvOptions
./Allrun                                                # disk-OFF 기준
# 다운로드 = (disk-ON 날개 z힘) − (disk-OFF 날개 z힘), 디스크추력으로 정규화
```
디스크 추력은 존 부피×원천으로 산정하거나 `actuationDiskSource`(Froude)로 교체해 직접 읽기.
결론적으로 **디스크 CFD 파이프라인은 구축·1케이스 수렴까지 완료**, 정량 다운로드 인자는 후속.
