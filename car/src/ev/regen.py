"""원커맨드 전체 재생성 파이프라인 + 해시 매니페스트 (스테일 산출물 원천 차단).

    python car/src/ev/regen.py            # 전체(느린 차량 3뷰 포함)
    python car/src/ev/regen.py --fast     # 차량 3뷰만 재사용(해시는 그대로 기록)
    python car/src/ev/regen.py --skip renders
    python car/src/ev/regen.py --strict   # 스테일이 하나라도 남으면 사이트 빌드 실패
    python car/src/ev/regen.py --list

왜 있는가
---------
납품 사이트(design_onepager.html)에 **구버전 렌더가 섞여 들어갔다.** 원인은 재생성이
'사람이 기억해야 하는 체크리스트'였기 때문이다 — 어떤 그림은 어느 세션의 임시
스크립트가 찍고 사라졌고(dimensions_sheet.png, herringbone_render.png), 어떤 그림은
모듈 __main__ 에만 있었고(suspension), 어떤 그림은 하드코딩된 옛 설계로 찍혔다
(render_planetary.py: sun15/planet43/ring101 = 현 derive() 와 무관).

그래서 이 파일이 **전 산출물의 유일한 생성 경로**다. 매 산출물마다
  {sha256, bytes, generated_at, step}
를 car/outputs/manifest.json 에 기록하고, onepager.py 는 임베드 직전에 그 해시를
다시 계산해 일치하는 그림만 싣는다. 불일치/미등록이면 그림을 빼고 "재생성 필요"를
그 자리에 표시한다 — 사이트가 조용히 옛 그림을 보여주는 경로가 없어진다.

--fast 도 '조용히' 넘어가지 않는다: 재사용한 파일도 반드시 해시해서 reused=true 로
기록한다(파일이 사라졌거나 손상됐으면 그 자리에서 실패).
"""
from __future__ import annotations

import argparse
import datetime as _dt
import hashlib
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
CAR = os.path.join(ROOT, "car")
OUT = os.path.join(CAR, "outputs")
SRC = os.path.join(CAR, "src")
MANIFEST = os.path.join(OUT, "manifest.json")

_VENV = os.path.join(ROOT, ".venv", "Scripts", "python.exe")
PY = _VENV if os.path.exists(_VENV) else sys.executable


def _env():
    e = dict(os.environ)
    e["PYTHONIOENCODING"] = "utf-8"
    e["PYTHONUTF8"] = "1"
    e["PYTHONPATH"] = SRC + os.pathsep + e.get("PYTHONPATH", "")
    e["MPLBACKEND"] = "Agg"
    return e


def say(msg=""):
    """cp949 콘솔에서도 죽지 않는 출력(대체문자로 낮춰 찍는다)."""
    enc = getattr(sys.stdout, "encoding", None) or "utf-8"
    try:
        sys.stdout.write(msg + "\n")
    except UnicodeEncodeError:
        sys.stdout.write(msg.encode(enc, "replace").decode(enc, "replace") + "\n")
    sys.stdout.flush()


# ============================================================ 컴포넌트 렌더 정의
# 예전엔 이 목록이 모듈 __main__ · 임시 스크립트 · 사람 기억에 흩어져 있었다.
# 여기가 유일한 정의다. 형상 인자는 전부 derive() 에서 가져온다(재선언 금지).
COMPONENT_RENDERS = {
    "powertrain_render.png": dict(
        title="코액셜 e-액슬 — 모터 → 2단 감속 → 차동", az=52, el=18, tol=1.0),
    "planetary_render.png": dict(
        title="감속기 최종단 — 인볼류트 sun · planet · ring", az=-60, el=64, tol=0.6),
    "herringbone_render.png": dict(
        title="헤링본(이중 헬리컬) 맞물림 — 축추력 상쇄", az=38, el=22, tol=0.5),
    "differential_step_render.png": dict(
        title="개방형 차동 — 직선베벨 side/spider", az=52, el=18, tol=0.5),
    "frame_render.png": dict(
        title="백본 공간 프레임 + 마운트 4종", az=46, el=22, tol=0.8),
    "suspension_render.png": dict(
        title="전륜 코너 — A암 + 코일오버 + 너클 + 쇼크타워", az=52, el=18, tol=0.8),
    "steering_render.png": dict(
        title="랙 & 피니언 조향 — 타이로드 · 로드엔드 · 마운트", az=60, el=22, tol=0.5),
    "battery_render.png": dict(
        title="COTS 48V 30Ah 팩(구매품) + PLA 크래들", az=50, el=22, tol=0.8),
    "wheel_render.png": dict(
        title="벌집 비공기압 휠 — TPU 벌집 + 트레드 + PLA 바디", az=-55, el=26, tol=0.8),
    "bodyshell_render.png": dict(
        title="바디셸 — 플로어팬 · 사이드실 · 노즈 · 리어", az=48, el=20, tol=0.8),
}
# corner_render.png 는 의도적으로 제외한다: corner3d.corner_module 은 METAL_brake_rotor
# 와 METAL_caliper 를 만드는데, 이 둘은 세션 확정결정 1(회생제동 주제동 + PLA 주차
# 드럼, 로터·캘리퍼 삭제)로 설계에서 빠졌다. 재생성하면 '없는 부품' 그림이 되고,
# 재생성 안 하면 스테일이다 -> 사이트에서 도려낸다(onepager 에서도 제거).


def _planetary_derive(D):
    """유성 형상 3D(gears3d)가 쓰는 유성 스키마를 확보한다.

    derive() 기본 감속기가 스퍼로 바뀌면(결정3) stages 에 Zs/Zp/Zr 가 없다. 그 경우
    reducer="planetary" 로 명시 호출해 레거시 유성 유도를 받아온다. 그것도 안 되면
    호출부가 KeyError 로 죽는다 — 조용히 옛 잇수로 그리지 않는다(그게 스테일이다)."""
    d = D.derive()
    if d.get("stages") and "Zs" in d["stages"][0]:
        return d
    try:
        d2 = D.derive(reducer="planetary")
        if d2.get("stages") and "Zs" in d2["stages"][0]:
            return d2
    except TypeError:
        pass
    return d


def _build_component(key):
    """key -> build123d Compound. 치수는 전부 derive()/모듈 유도값(재선언 금지)."""
    import build123d as bd
    from ev import driveline_pla as D

    if key == "powertrain_render.png":
        # powertrain3d 는 e-액슬을 로컬 Z 축으로 쌓는다(차동 z=0). 차량에서는
        # assembly 가 눕혀 Y(횡배치)로 놓는다. 단품 렌더도 차량과 같은 자세로
        # 보여야 사람이 읽을 수 있다(세워 놓으면 세로로 길쭉해 제목까지 잘린다).
        from ev.powertrain3d import build_powertrain
        return bd.Rot(-90, 0, 0) * build_powertrain()[0]    # +Z -> +Y

    if key == "planetary_render.png":
        from ev.gears3d import build_planetary
        d = _planetary_derive(D)
        s = d["stages"][-1]
        return build_planetary(s["m"], s["Zs"], s["Zp"], s["Zr"],
                               d["n_planet"], s["width"],
                               sun_bore=16.0, herringbone=True,
                               shift_p=s.get("shift_p", 0.0))

    if key == "herringbone_render.png":
        # 맞물린 헤링본 한 쌍만 잘라 보여준다 - V자 치형이 보이게.
        # 스퍼 감속기면 그 단의 피니언/기어, 유성이면 sun/planet 을 쓴다.
        from ev.gears3d import herringbone_gear
        s = D.derive()["stages"][-1]
        m, x = s["m"], s.get("shift_p", 0.0) or 0.0
        if s.get("Zs") is not None:
            z1, z2, b1, b2 = s["Zs"], s["Zp"], 16.0, 8.0
        else:
            z1 = s.get("z_pinion") or s.get("z1")
            z2 = s.get("z_gear") or s.get("z2")
            b1, b2 = 16.0, 20.0
        a = s.get("a") or m * (z1 + z2) / 2
        g1 = herringbone_gear(m, z1, s["width"], beta_deg=-20.0, bore=b1, shift=-x)
        g1.label = "PLA_pinion"
        psi = (0.0 if z2 % 2 else 180.0 / z2)
        g2 = bd.Pos(a, 0, 0) * (bd.Rot(0, 0, psi) *
                                herringbone_gear(m, z2, s["width"],
                                                 beta_deg=+20.0, bore=b2, shift=+x))
        g2.label = "PLA_gear"
        return bd.Compound(children=[g1, g2])

    if key == "differential_step_render.png":
        from ev.differential3d import build_differential
        d = D.derive()
        return build_differential(m=d["m_diff"], z_side=d["Z_side"],
                                  z_spider=d["Z_spider"], n_spider=d["n_spider"])

    if key == "frame_render.png":
        from ev.frame3d import build_frame
        return build_frame()

    if key == "suspension_render.png":
        from ev.suspension3d import front_corner
        return bd.Compound(children=[front_corner(+1), front_corner(-1)])

    if key == "steering_render.png":
        from ev.subsystems3d import steering_rack
        return steering_rack()

    if key == "battery_render.png":
        from ev.subsystems3d import battery_pack, pack_cradle
        return bd.Compound(children=list(battery_pack().children) + list(pack_cradle()))

    if key == "wheel_render.png":
        import contextlib as _c
        import io as _io
        from wheel.wheel_model import build_wheel
        with _c.redirect_stdout(_io.StringIO()):
            comp, _info = build_wheel()
        return comp

    if key == "bodyshell_render.png":
        from ev.bodyshell3d import build_body
        return build_body()

    raise KeyError(key)


def render_component(key):
    """자기호출 모드(--render): 한 컴포넌트를 빌드 -> ev.render 로 PNG."""
    sys.path.insert(0, SRC)
    import matplotlib
    matplotlib.use("Agg")
    # 제목 한글 두부(□□□) 방지. `import matplotlib.font_manager` 를 명시해야 한다 —
    # matplotlib 만 import 하면 font_manager 속성이 없어 AttributeError 가 나고,
    # 그걸 except 로 삼키면 조용히 DejaVu(한글 글리프 없음)로 떨어진다(실제로 그랬다).
    import matplotlib.font_manager as _fm
    fams = []
    for f in ("Malgun Gothic", "NanumGothic", "DejaVu Sans"):
        try:                                               # findfont 는 없으면 raise
            _fm.findfont(f, fallback_to_default=False)
            fams.append(f)
        except Exception:
            pass
    if fams:
        matplotlib.rcParams["font.family"] = fams          # 글리프 단위 폴백 체인
    matplotlib.rcParams["axes.unicode_minus"] = False
    from ev.render import render

    spec = COMPONENT_RENDERS[key]
    t0 = time.time()
    comp = _build_component(key)
    t1 = time.time()
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, key)
    render(comp, path, az=spec["az"], el=spec["el"], tol=spec["tol"],
           title=spec["title"])
    say("  build %.1fs  render %.1fs  -> %s (%d bytes)"
        % (t1 - t0, time.time() - t1, key, os.path.getsize(path)))


# ==================================================================== 매니페스트
def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def rel(path):
    return os.path.relpath(os.path.abspath(path), ROOT).replace("\\", "/")


def git_head():
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, timeout=20).stdout.strip() or "unknown"
    except Exception:
        return "unknown"


def design_fingerprint():
    """derive() 반환 dict 의 repr 해시. 설계 파라미터가 바뀌면 지문이 바뀐다.

    시그니처가 세션 중 바뀌어도 죽지 않게 기본값 호출만 시도하고, 실패하면
    사유를 지문 자리에 남긴다(조용한 성공보다 시끄러운 미상이 낫다)."""
    sys.path.insert(0, SRC)
    try:
        from ev import driveline_pla as D
        try:
            d = D.derive()
        except TypeError as e:                       # kwargs 불일치 -> 위치인자 최소호출
            try:
                d = D.derive(32.0)
            except Exception:
                return "unavailable:TypeError:%s" % (str(e)[:60],)
        return hashlib.sha256(repr(d).encode("utf-8")).hexdigest()
    except Exception as e:
        return "unavailable:%s:%s" % (type(e).__name__, str(e)[:60])


class Manifest:
    def __init__(self, fast):
        self.data = {
            "run": {
                "run_started": _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                "git_head": git_head(),
                "design_fingerprint": design_fingerprint(),
                "fast": bool(fast),
                "generator": "car/src/ev/regen.py",
            },
            "artifacts": {},
        }

    def record(self, paths, step, reused=False):
        """산출물을 해시해 등록. 없으면 예외(= 그 단계 실패)."""
        rec = []
        for p in paths:
            ap = p if os.path.isabs(p) else os.path.join(ROOT, p)
            if not os.path.exists(ap):
                raise FileNotFoundError("산출물 없음: %s" % rel(ap))
            entry = {
                "sha256": sha256(ap),
                "bytes": os.path.getsize(ap),
                "generated_at": _dt.datetime.fromtimestamp(
                    os.path.getmtime(ap)).astimezone().isoformat(timespec="seconds"),
                "step": step,
            }
            if reused:
                entry["reused"] = True          # 조용한 재사용 금지: 항상 표기
            self.data["artifacts"][rel(ap)] = entry
            rec.append(rel(ap))
        self.write()
        return rec

    def write(self):
        os.makedirs(OUT, exist_ok=True)
        tmp = MANIFEST + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, ensure_ascii=False, indent=1, sort_keys=False)
        os.replace(tmp, MANIFEST)


# ========================================================================= 단계
# ---- 격리(quarantine): 상류 변경으로 깨진 걸 '아는' 단계 -------------------
# 규칙: 격리해도 **실행은 한다**(고쳐지면 저절로 초록으로 돌아온다). 실패해도 전체
# 런을 죽이지 않되, (a) 요약표에 QUAR 로 크게 남기고 (b) 산출물을 매니페스트에
# 기록하지 않는다. 그래서 납품 사이트는 그 문서를 '스테일'로 표시한다 —
# 파이프라인은 초록인데 사이트는 조용한, 그런 상태는 만들지 않는다.
QUARANTINE = {
    # (2026-07-31) spec_sheet 격리 해제: 스퍼 스키마로 전면 재작성됨.
}


class Step:
    def __init__(self, name, argv, artifacts, desc="", optional=False, fastskip=False):
        self.name = name
        self.argv = argv                # None -> 파이썬 내부 처리(viewer)
        self.artifacts = artifacts      # ROOT 상대경로 목록
        self.desc = desc
        self.optional = optional
        self.fastskip = fastskip


def _steps(strict=False, fast=False):
    S = []
    # 맨 앞에 둔다: build123d/OCC 를 전혀 임포트하지 않는 AST 전용 게이트라 1초 안에
    # 끝나고, 상수 중복·폐기값 잔존 같은 결함을 **무거운 3D 단계가 돌기 전에** 알려준다.
    S.append(Step("pdg", ["car/src/ev/pdg/gate.py"],
                  ["car/PDG.md", "car/outputs/pdg_report.json",
                   "car/outputs/graph.json"], "설계 그래프 게이트"))
    S.append(Step("spec_sheet", ["car/src/ev/spec_sheet.py"], ["car/SPEC_SHEET.md"],
                  "전 치수 덤프"))
    S.append(Step("bom", ["car/src/ev/bom.py"], ["car/BOM.md"], "부품·원가"))
    # validation.py 는 requirements.json -> VALIDATION.md 제너레이터다(경로 불변).
    # --strict : 증거 포인터 파손·스키마 위반·검사 실패가 있으면 exit 1 -> 이 단계가
    #            FAIL 로 뜨고 VALIDATION.md 가 매니페스트에 안 실린다(사이트가 스테일
    #            표시). 즉 regen --strict 가 요구사항 게이트까지 함께 조인다.
    # --reuse  : --fast 일 때만. 3D 기하 스위트(약 13분)·차량 리포트를 매번 다시 돌리면
    #            'fast' 가 아니게 된다. 재사용분은 문서에 실행시각과 함께 '재사용'으로
    #            표시되므로 조용히 넘어가지 않는다.
    S.append(Step("validation",
                  ["car/src/ev/validation.py"]
                  + (["--strict"] if strict else []) + (["--reuse"] if fast else []),
                  ["car/VALIDATION.md"], "요구사항 추적 매트릭스(V&V)"))
    S.append(Step("dimensions_sheet", ["car/src/ev/dimensions_sheet.py"],
                  ["car/outputs/dimensions_sheet.png"], "치수 포스터"))
    S.append(Step("renders_vehicle", ["car/src/ev/render_all.py"],
                  ["car/outputs/vehicle_render.png",
                   "car/outputs/vehicle_render_rear.png",
                   "car/outputs/vehicle_render_top.png"],
                  "차량 3뷰(느림)", fastskip=True))
    for key in COMPONENT_RENDERS:
        S.append(Step("render:" + key[:-len("_render.png")],
                      ["car/src/ev/regen.py", "--render", key],
                      ["car/outputs/" + key], "컴포넌트 렌더"))
    S.append(Step("viewer", None, [], "인터랙티브 3D 뷰어(있으면)", optional=True))
    S.append(Step("onepager",
                  ["car/src/ev/onepager.py"] + (["--strict"] if strict else []),
                  ["car/outputs/design_onepager.html"], "납품 사이트(매니페스트 검사)"))
    return S


ALIASES = {"renders": ["renders_vehicle", "render:"],
           "components": ["render:"],
           "docs": ["spec_sheet", "bom", "validation"]}


def _skipped(name, skips):
    for s in skips:
        for pat in ALIASES.get(s, [s]):
            if name == pat or name.startswith(pat):
                return True
    return False


def run_viewer(man):
    """car/src/ev/viewer.py (다른 에이전트 소유) 로 인터랙티브 3D 뷰를 굽는다.

    viewer.py 가 아직 없으면 exit 3 -> optional SKIP. 있으면:
      1) 무인자 export 함수(export_all/build/main/write_viewer)가 있으면 그걸 우선.
      2) 없으면 이쪽에서 차량 어셈블리를 만들어 viewer_html/viewer_fragment 호출.
         - viewer_vehicle.html          : 단독 실행 문서(iframe/링크용)
         - viewer_vehicle_fragment.html : onepager 가 '그대로 인라인'할 블록
           (onepager 가 형상을 다시 빌드하지 않아도 자족 페이지가 되게)
    끝나면 car/outputs/viewer*.html 을 산출물로 집는다. 전 구간 try 로 감싼다 —
    뷰어가 없거나 API 가 바뀌어도 파이프라인 전체는 계속 간다.
    """
    code = r'''
import glob, os, sys, traceback
sys.path.insert(0, r"%s")
OUT = r"%s"
try:
    from ev import viewer
except Exception as e:
    print("SKIP viewer.py 없음/임포트 실패 (%%s)" %% e)
    raise SystemExit(3)

done = []
for fn in ("export_all", "build", "main", "write_viewer"):
    f = getattr(viewer, fn, None)
    if not callable(f):
        continue
    try:
        f(); done.append(fn); break
    except TypeError as e:
        print("  %%s() 무인자 호출 불가 -> 건너뜀 (%%s)" %% (fn, e))
    except Exception:
        traceback.print_exc()

if not done:
    try:
        from ev.assembly import build_vehicle
        comp = build_vehicle()
        st = {}
        # 메시는 **한 번만** 굽는다. viewer_html() 을 따로 부르면 같은 차량을
        # 두 번 tessellate 하게 된다(각 수 분). fragment 를 만들고 그 둘레에
        # 단독 문서 껍데기를 씌우는 게 같은 결과에 절반 비용이다.
        title = "KIT-mu1 - 3D interactive view"
        frag = viewer.viewer_fragment(comp, tol=2.0, max_mb=8, stats=st)
        pf = os.path.join(OUT, "viewer_vehicle_fragment.html")
        open(pf, "w", encoding="utf-8").write(frag)
        print("  viewer_fragment -> viewer_vehicle_fragment.html (%%d bytes) stats=%%s"
              %% (len(frag.encode("utf-8")), {k: st[k] for k in list(st)[:4]}))
        doc = ('<!doctype html>\n<html lang="ko"><head><meta charset="utf-8">\n'
               '<meta name="viewport" content="width=device-width,initial-scale=1">\n'
               '<title>' + title + '</title>\n<style>body{margin:0;padding:18px;'
               'background:#f6f7f9;font:14px/1.5 -apple-system,Segoe UI,Roboto,'
               'sans-serif;color:#20242b}h1{font-size:17px;margin:0 0 12px}</style>'
               '</head>\n<body><h1>' + title + '</h1>\n' + frag + '\n</body></html>\n')
        p = os.path.join(OUT, "viewer_vehicle.html")
        open(p, "w", encoding="utf-8").write(doc)
        print("  -> viewer_vehicle.html (%%d bytes)" %% len(doc.encode("utf-8")))
        done.append("viewer_fragment+html")
    except Exception:
        traceback.print_exc()

print("viewer exports:", done or "(없음)")
for p in sorted(glob.glob(os.path.join(OUT, "viewer*.html"))):
    print("ARTIFACT", os.path.basename(p))
''' % (SRC, OUT)
    r = subprocess.run([PY, "-c", code], cwd=ROOT, env=_env(), capture_output=True,
                       text=True, encoding="utf-8", errors="replace")
    out = (r.stdout or "") + (r.stderr or "")
    for line in out.splitlines():
        if line.strip():
            say("  " + line.rstrip())
    arts = ["car/outputs/" + l.split(None, 1)[1].strip()
            for l in out.splitlines() if l.startswith("ARTIFACT ")]
    return r.returncode, arts


# ========================================================================= main
def main():
    ap = argparse.ArgumentParser(description="전체 재생성 + 해시 매니페스트")
    ap.add_argument("--fast", action="store_true",
                    help="느린 차량 3뷰 렌더는 재사용(해시는 reused=true 로 기록)")
    ap.add_argument("--skip", action="append", default=[],
                    help="건너뛸 단계(쉼표 구분). 별칭: renders / components / docs")
    ap.add_argument("--strict", action="store_true",
                    help="onepager 를 --strict 로: 스테일 이미지가 하나라도 있으면 실패")
    ap.add_argument("--list", action="store_true", help="단계 목록만 출력")
    ap.add_argument("--render", metavar="KEY", help="(내부) 컴포넌트 렌더 1개 실행")
    a = ap.parse_args()

    if a.render:
        render_component(a.render)
        return 0

    steps = _steps(a.strict, a.fast)
    if a.list:
        for s in steps:
            say("%-28s %-14s %s" % (s.name, s.desc, ", ".join(s.artifacts) or "-"))
        return 0

    skips = [x.strip() for s in a.skip for x in s.split(",") if x.strip()]
    man = Manifest(a.fast)
    say("=" * 78)
    say("재생성 파이프라인  python=%s" % rel(PY))
    say("  git=%s  지문=%s" % (man.data["run"]["git_head"][:10],
                             man.data["run"]["design_fingerprint"][:16]))
    say("  모드=%s  skip=%s" % ("fast(차량3뷰 재사용)" if a.fast else "full",
                               ",".join(skips) or "-"))
    say("=" * 78)

    results, failed, quarantined = [], [], []
    t_all = time.time()
    for s in steps:
        skip = _skipped(s.name, skips)
        reuse = (a.fast and s.fastskip) and not skip
        t0 = time.time()
        status, arts = "OK", []

        if skip:
            status = "SKIP"
            try:
                arts = man.record(s.artifacts, s.name, reused=True)
            except FileNotFoundError as e:
                status, arts = "FAIL", []
                failed.append((s.name, str(e)))
        elif reuse:
            say("\n[%s] %s — 재사용(--fast)" % (s.name, s.desc))
            status = "REUSE"
            try:
                arts = man.record(s.artifacts, s.name, reused=True)
                for p in arts:
                    e = man.data["artifacts"][p]
                    say("  재사용 %s  %s  %d bytes" % (os.path.basename(p),
                                                    e["generated_at"], e["bytes"]))
            except FileNotFoundError as e:
                status = "FAIL"
                failed.append((s.name, "재사용할 파일이 없다: %s" % e))
        elif s.name == "viewer":
            say("\n[%s] %s" % (s.name, s.desc))
            rc, found = run_viewer(man)
            if rc == 3 or not found:
                status = "SKIP"
            elif rc != 0:
                status = "FAIL"
                failed.append((s.name, "viewer exit=%d" % rc))
            else:
                try:
                    arts = man.record(found, s.name)
                except FileNotFoundError as e:
                    status = "FAIL"
                    failed.append((s.name, str(e)))
        else:
            say("\n[%s] %s" % (s.name, s.desc))
            r = subprocess.run([PY] + s.argv, cwd=ROOT, env=_env(),
                               capture_output=True, text=True, encoding="utf-8",
                               errors="replace")
            tail = [l for l in (r.stdout or "").splitlines() if l.strip()][-4:]
            for l in tail:
                say("  " + l.rstrip())
            if r.returncode != 0:
                err = [l for l in (r.stderr or "").splitlines() if l.strip()][-6:]
                for l in err:
                    say("  ! " + l.rstrip())
                why = QUARANTINE.get(s.name)
                if why:
                    # 알려진 상류 파손: 런은 계속하되 산출물은 매니페스트에 넣지
                    # 않는다 -> onepager 가 그 문서를 스테일로 표시한다.
                    status = "QUAR"
                    quarantined.append((s.name, why))
                    say("  [격리] %s" % why)
                    say("  [격리] 산출물 미기록 -> 사이트에 '재생성 필요'로 표시된다")
                else:
                    status = "FAIL"
                    failed.append((s.name, "exit=%d" % r.returncode))
            else:
                try:
                    arts = man.record(s.artifacts, s.name)
                except FileNotFoundError as e:
                    status = "FAIL"
                    failed.append((s.name, str(e)))
        results.append((s.name, round(time.time() - t0, 1), status, arts))

    man.data["run"]["finished_at"] = _dt.datetime.now().astimezone().isoformat(timespec="seconds")
    man.data["run"]["elapsed_s"] = round(time.time() - t_all, 1)
    man.data["run"]["failed_steps"] = [n for n, _ in failed]
    man.data["run"]["quarantined_steps"] = {n: why for n, why in quarantined}
    man.write()

    say("\n" + "=" * 78)
    say("%-28s %8s  %-6s %s" % ("단계", "초", "상태", "산출물"))
    say("-" * 78)
    for name, secs, status, arts in results:
        first = os.path.basename(arts[0]) if arts else "-"
        extra = ("  (+%d)" % (len(arts) - 1)) if len(arts) > 1 else ""
        say("%-28s %8.1f  %-6s %s%s" % (name, secs, status, first, extra))
    say("-" * 78)
    say("합계 %.1fs · 산출물 %d개 · 매니페스트 %s"
        % (time.time() - t_all, len(man.data["artifacts"]), rel(MANIFEST)))
    if quarantined:
        say("격리 %d개 (런은 통과 — 사이트에는 '재생성 필요'로 노출된다):" % len(quarantined))
        for n, why in quarantined:
            say("  ~ %s: %s" % (n, why))
    if failed:
        say("실패 %d개:" % len(failed))
        for n, why in failed:
            say("  - %s: %s" % (n, why))
    say("=" * 78)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.path.insert(0, SRC)
    sys.exit(main())
