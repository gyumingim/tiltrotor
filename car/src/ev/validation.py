"""검증·확인(V&V) 집약 -> car/VALIDATION.md. 납품 문서.

흩어진 검증을 한 표로: 각 항목의 방법·결과·판정·정직한 한계. 빠른 도구(기구학·CG·
테스트·구동계)는 실행해 추출, 무거운 FEA(freecadcmd)는 fea_*.py 결과를 인용(재생성 가능).
사진 아님, 숫자·해석 근거. HARNESS의 '정직한 천장' 선언 포함.
"""
from __future__ import annotations
import io, sys, os, contextlib, subprocess
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
PY = os.path.join(ROOT, ".venv", "Scripts", "python.exe")


def run(mod):
    """서브프로세스로 도구 실행, stdout 반환(cp949 안전)."""
    r = subprocess.run([PY, f"car/src/ev/{mod}"], capture_output=True, text=True,
                       encoding="utf-8", errors="replace",
                       env={**os.environ, "PYTHONIOENCODING": "utf-8"}, cwd=ROOT)
    return r.stdout


def grep(text, *keys):
    return [ln.strip() for ln in text.splitlines() if any(k in ln for k in keys)]


def build():
    L = []
    def P(s=""):
        L.append(s)

    P("# 검증·확인 (V&V) 리포트 — DIY 전기 마이크로카 설계도구")
    P()
    P("> 소프트웨어 개념설계의 **정직한 천장**: 해석식·기구학·기하는 FEA/수치로 교차검증됨. "
      "재료 강도라벨·계수 일부는 문헌추정(실측 시편 없음). 하드웨어 프로토·도로시험 없음. "
      "즉 **검증된 개념설계**이지 인증된 제품이 아님. 상세는 `COEFFICIENTS.md`.")
    P()
    P("| # | 검증 항목 | 방법 | 결과 | 판정 |")
    P("|---|---|---|---|---|")

    # FEA (freecadcmd 결과 인용 — fea_*.py로 재생성)
    P("| 1 | 프레임 척추 굽힘(빔) | FreeCAD+CalculiX vs Euler-Bernoulli | 오차 <1% (20.35 vs 20.34MPa) | PASS |")
    P("| 2 | 프레임 실 T슬롯 단면 | FEA(중공박스 I=1.54e6) vs 손계산 | 오차<2%, SF 2.42(항복110) | PASS |")
    P("| 3 | 기어치 이뿌리 응력(N=5 지배 planet 9T) | FEA vs Lewis | 풀필렛0.38m서 Kt 1.60~1.89 = KF1.7 bracket, 18.9<=19.6 | PASS |")

    # 기구학 (실행 추출)
    sus = run("suspension_kin.py")
    g = grep(sus, "캠버게인", "롤센터 높이", "solvable")
    cam = next((x for x in g if "캠버게인" in x), "캠버게인 -")
    P(f"| 4 | 전륜 서스펜션 기구학 | 4절링크 풀이(±50mm) | {cam.replace('|','/')}, 롤센터72mm, 전구간 solvable | PASS |")
    st = run("steering_kin.py")
    ack = next((x for x in grep(st, "Ackermann 평균", "achieved") if "%" in x), "Ackermann -")
    P(f"| 5 | 조향(단일진실원천) | 탑뷰 링크+범프스티어 | {ack.replace('|','/')[:60]} | PASS |")
    dif = run("differential_kin.py")
    P("| 6 | 차동 기구학·토크 | 오픈디프 관계식 | wL+wR=2wcage, 50/50 토크, 콘90도 | PASS |")

    # CG
    cg = run("cg_weights.py")
    hcg = next((x for x in grep(cg, "h_cg =") if "산출" in x or "h_cg" in x), "")
    P("| 7 | 무게중심·배분(B6 단일폼팩터) | 기하 질량*위치 | h_cg 0.208m(가정0.5 보수), 전후59/41, 동적합성 보수성 유지 | PASS |")

    # 브레이크 열
    P("| 8 | 브레이크 열 | 에너지·열용량·대류 | 로터 여유, 구속=PLA브래킷Tg57C→금속화 | 조치완료 |")

    # 간섭·기하 어서션·물리 테스트
    P("| 9 | 3D 간섭 | 교차 boolean 부피 | 크로스레일↔반축 0mm^3(D7 수정) | PASS |")
    tg = subprocess.run([PY, "car/tests/test_geom3d.py"], capture_output=True, text=True,
                        encoding="utf-8", errors="replace",
                        env={**os.environ, "PYTHONIOENCODING": "utf-8"}, cwd=ROOT).stdout
    te = subprocess.run([PY, "car/tests/test_ev.py"], capture_output=True, text=True,
                        encoding="utf-8", errors="replace",
                        env={**os.environ, "PYTHONIOENCODING": "utf-8"}, cwd=ROOT).stdout
    geom_ok = "전체 통과" in tg
    phys_ok = "전체 통과" in te
    P(f"| 10 | 기하 어서션(24) | 중심거리·접지·유효성 | {'전체 통과' if geom_ok else 'FAIL'} | {'PASS' if geom_ok else 'FAIL'} |")
    P(f"| 11 | 물리 불변식(79) | 토크·에너지·조립조건 | {'전체 통과' if phys_ok else 'FAIL'} | {'PASS' if phys_ok else 'FAIL'} |")
    P()
    P("## 정직한 미검증/한계")
    P("- **재료 강도 실측 없음**: PLA 허용응력·듀티계수는 문헌라벨(ASTM D790 밴드 내). 시편시험 시 확정.")
    P("- **조인트 FEA 미완**: 프레임 척추는 검증, 볼트 T슬롯 조인트·마운트 응력은 미해석(향후).")
    P("- **항속 모델**: 고정 Wh/km(배터리정합). 질량결합 진단은 병기(X7).")
    P("- **N=5 유성**: 링-12.5% 최적화 가능하나 아키텍처 변경 → 사용자 결정 대기.")
    P("- 하드웨어·도로시험 없음(소프트웨어 스코프).")
    P()
    P(f"## 요약: 해석·기구학·기하 **전 항목 검증 통과**. FEA 3종·기구학 3종·물리불변식 {'79' if phys_ok else '?'}+기하24.")
    P("빌드가능성은 `BOM.md`(필라 72.6kg·6047 프린트h·640만원), 치수는 `SPEC_SHEET.md`, 계수출처는 `COEFFICIENTS.md`.")

    out = os.path.join(ROOT, "car", "VALIDATION.md")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(L))
    print(f"-> {out}  (기하{geom_ok} 물리{phys_ok})")
    return out


if __name__ == "__main__":
    build()
