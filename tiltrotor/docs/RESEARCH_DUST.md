# 조사: DUST 실행가능성 — GO (Docker 경로) — Top-10 #6

> 2026-07-19 Sonnet 정찰 보존본. 목적: 전환 코리도(PIRT 유일 ●●● 갭) 교차검증용 중충실도 VPM.

## 결론: GO — Docker Desktop 경로 (~1-2h 셋업)

- **리포**: https://public.gitlab.polimi.it/DAER/dust (GitHub 미러 없음), **MIT 라이선스**,
  최신 릴리스 **0.8.2-b (2026-05)**. 인용 논문: Tugnoli et al., AST 115:106804 (2021).
- **Windows 네이티브 미지원**(문서·CMake에 언급 0) — 프리빌드는 Ubuntu 20.04/22.04만.
  경로 비교: **Docker(자체 이미지, 1-2h, 권장)** > WSL2(1-2h, 커뮤니티 검증) >> MSYS2(1-3일, 미검증).
- **의존성**: gfortran, CMake, LAPACK/OpenBLAS, **HDF5 필수**, **CGNS 필수**(수동 CGNS_INC/LIB
  케시변수 — 주 마찰점), OpenMP. preCICE는 MBDyn 커플링에만(우리 불필요).
- **표준 입력**: Fortran namelist .in 4종(dust_pre/dust/dust_post/References) + C81 익형표 또는
  CGNS 메시. **로터 예제 = examples/robin**(NASA ROBIN 헬기: CGNS 동체 + 4엽 lifting-line,
  rot_rate 209 rad/s 처방). 틸트로터 예제는 없음 — robin+simple_wings 패턴 조립.
- **핵심 확인: MBDyn 불필요** — Standalone Mode가 처방 강체운동 지원(`mult_type=rotor`,
  collective/cyclic, from_file 시간이력) = 나셀틸트+RPM 스케줄 네이티브.
- **폴백**: VSPAERO(OpenVSP 동봉, Windows 네이티브) — PROP_BLADE 비정상 회전날개 가능하나
  평판후류 VLM이라 다중로터-날개 상호작용 충실도는 DUST(VPM) 아래. NASA 평가(NTRS 20210017397)
  혼재 정확도.

## 실행 계획 (진행 중)

1. ✅ `cfd/dust/Dockerfile` — **이미지 빌드 성공**(dust:0.8.2b; Docker Desktop 데몬 기동 필요했음).
2. ✅ 스모크 `simple_wings`: **PRE/SOLVE/POST 전부 OK**, h5 결과+하중 .dat 생성 — 파이프라인 관통.
3. ✅ 검증 `examples/robin`: PRE OK, 로터 솔버 정상 진행 확인(443/840스텝 @ ~1.2s/step,
   4엽 비정상 선형계 안정 해결) — **전체 840스텝+post 완주 확인**(solve/post 로그 'DUST end'/'POSTPROCESSOR end',
   cfd/dust/robin_out/). 설치 검증 완료. 후속: post 하중 vs ROBIN 발표 데이터 정량 대조 +
   자체 로터+틸팅날개 케이스(전환 코리도 교차검증 — 후속 세션 레시피는 §실행계획 4).
4. 본게임: 우리 기체 로터+틸팅날개 케이스(References.in 처방 틸트 스케줄) → 전환 코리도
   CLmax손실/다운로드 교차검증

갭: 최소 gfortran 버전 미문서, 지원은 학술 페이스(이슈 트래커/코디네이터 메일).
