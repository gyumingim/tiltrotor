"""전체 차량 다뷰 렌더 — tessellation 1회 -> 3뷰 재사용.

렌더러 v2 는 은선제거(HLR)·부품경계 윤곽선·SSAA 가 붙어 뷰당 비용이 v1 대비
크게 늘었고(v1 9s/뷰 -> v2 34s/뷰), 여기에 tessellation 305s 가 얹혀 실용 불가
판정(>35분)을 받았다. 두 가지를 고쳤다.

  1) tessellation 305 s -> 8.8 s. 병목은 메싱(1.3 s)도 변환(5.9 s)도 아니라
     iter_parts 의 BRep 복제 210 s 였다(build123d Shape.moved 가 copy.deepcopy).
     render.iter_parts_local 이 형상을 그대로 두고 누적 Location 만 정점에
     numpy 로 곱한다 — 삼각형 집합은 동일(최대 오차 2.3e-13 mm).
  2) 프로파일 분리. 뷰당 비용의 지배항은 깊이버퍼 폴리곤 수(depth_budget)다.

  기본(fast)  regen 파이프라인 상시 경로.  실측 3뷰 합계 62.9 s
  --hq        납품용 고품질.                실측 3뷰 합계 128.4 s

두 프로파일 모두 tessellation 은 딱 1회다(P8 불변식). --verify-reuse 가 그
불변식을 tessellate_part 호출 횟수로 직접 증명한다(뷰 3개 이후 증가 0).
"""
from __future__ import annotations
import argparse
import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.normpath(os.path.join(_HERE, ".."))         # car/src
if _SRC not in sys.path:                                   # cwd 와 무관하게 동작
    sys.path.insert(0, _SRC)

from ev.assembly import build_vehicle                      # noqa: E402
from ev import render                                      # noqa: E402

OUT = os.path.normpath(os.path.join(_HERE, "..", "..", "outputs"))

VIEWS = [("vehicle_render", 46, 19),
         ("vehicle_render_rear", 218, 16),
         ("vehicle_render_top", 60, 62)]

TITLE = "DIY electric microcar - full assembly"

# 프로파일 = (tessellation tol, render_view 키워드). 값은 전부 실측 스윕에서 나왔다.
#
#   뷰당 비용의 지배항은 깊이버퍼에 그리는 폴리곤 수(depth_budget) 하나다.
#   matplotlib 래스터 비용이 캔버스 픽셀이 아니라 폴리곤 개수에 비례하기 때문에
#   depth_px 를 1600->1000 으로 줄여도 시간이 거의 안 줄었다(32.5s -> 31.1s).
#   반면 depth_budget 3.5M -> 1.2M 은 30.8s -> 12.4s 로 2.5배가 줄었고, 그 대가는
#   보이는 에지 5341 -> 5037(-5.7%), 윤곽 37172 -> 38909 px(+4.7%) 뿐이었다.
#
#   tessellation 은 tol 로 조절하지 않는다. 예전 305 s 의 69%(210 s)는 메싱이 아니라
#   iter_parts 의 BRep 복제였고 그건 iter_parts_local 로 제거됐다(-> 8.8 s).
PROFILES = {
    "fast": dict(tol=1.2, kw=dict(ss=2, dpi=110, depth_px=1600, depth_split=0.005,
                                  depth_budget=1200000, edge_max=140000)),
    "hq":   dict(tol=1.2, kw=dict(ss=2, dpi=130, depth_px=1600, depth_split=0.005,
                                  depth_budget=3500000, edge_max=260000)),
}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--hq", action="store_true",
                    help="고품질 프로파일(느림). 기본은 fast.")
    ap.add_argument("--budget", type=float, default=480.0,
                    help="3뷰 합계 예산(초). fast 에서만 게이트한다.")
    ap.add_argument("--verify-reuse", action="store_true",
                    help="tessellation 이 뷰 수와 무관하게 1회인지 호출 횟수로 증명")
    a = ap.parse_args(argv)
    prof = "hq" if a.hq else "fast"
    P = PROFILES[prof]
    os.makedirs(OUT, exist_ok=True)

    n_tess = [0]
    if a.verify_reuse:                                     # 호출 횟수 계수기
        orig = render.tessellate_part

        def counted(*args, **kw):
            n_tess[0] += 1
            return orig(*args, **kw)

        render.tessellate_part = counted

    t0 = time.time()
    t = time.time()
    v = build_vehicle()
    t_build = time.time() - t
    print("profile          %s" % prof, flush=True)
    print("build            %6.1f s" % t_build, flush=True)

    t = time.time()
    scene = render.tessellate_scene(v, tol=P["tol"])       # ← 딱 1회
    t_tess = time.time() - t
    n_after_tess = n_tess[0]
    print("tessellate(%.1f)  %6.1f s  parts %d  tris %d  edges %d"
          % (P["tol"], t_tess, int(scene["pid"].max()), len(scene["faces"]),
             len(scene["e_v"])), flush=True)

    t_views, total_stats = [], []
    for name, az, el in VIEWS:
        st = {}
        t = time.time()
        render.render_view(scene, os.path.join(OUT, name + ".png"), az=az, el=el,
                           title=TITLE, stats=st, **P["kw"])
        dt = time.time() - t
        t_views.append(dt)
        total_stats.append((name, st))
        print("  %-20s %6.1f s  tris %6d  zbuf %7d  edges %5d  contour %6d px"
              " -> %.0f kB"
              % (name, dt, st["tris_drawn"], st["depth_tris"], st["edges_visible"],
                 st["contour_px"], os.path.getsize(os.path.join(OUT, name + ".png"))
                 / 1e3), flush=True)

    t_all = time.time() - t0
    print("views subtotal   %6.1f s   (build+tess %6.1f s)"
          % (sum(t_views), t_build + t_tess), flush=True)
    print("DONE total       %6.1f s" % t_all, flush=True)

    ok = True
    if a.verify_reuse:
        # 뷰를 3개 그렸는데도 tessellate_part 호출은 tessellate_scene 1회분(부품 수)
        # 그대로여야 한다. 뷰마다 다시 했다면 3배가 찍힌다.
        reuse_ok = (n_tess[0] == n_after_tess) and n_after_tess > 0
        print("verify-reuse     tessellate_part 호출 %d (tessellate 직후 %d, "
              "뷰 %d개 이후 증가 %d)  %s"
              % (n_tess[0], n_after_tess, len(VIEWS), n_tess[0] - n_after_tess,
                 "OK" if reuse_ok else "FAIL"), flush=True)
        ok &= reuse_ok

    if not a.hq:
        good = t_all <= a.budget
        print("budget           %6.1f s <= %.0f s   %s"
              % (t_all, a.budget, "OK" if good else "FAIL"), flush=True)
        ok &= good
    for name, st in total_stats:                           # 산출물이 비지 않았는지
        ok &= st["tris_drawn"] > 50000 and st["contour_px"] > 3000
    print("RENDER_ALL", "PASS" if ok else "FAIL", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
