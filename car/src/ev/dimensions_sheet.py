"""치수 종합 포스터 -> car/outputs/dimensions_sheet.png (현재 derive()/vehicle 수치로 재생성).

예전 dimensions_sheet.png 은 **생성기가 저장소에 없었다** — 어느 세션의 임시 스크립트가
찍고 사라진 그림이라, 설계가 바뀌어도 갱신될 방법이 없었다(= 스테일 이미지의 원인 중 하나).
이 모듈이 그 그림을 파이프라인 산출물로 정식화한다: 수치는 전부

  * ev.driveline_pla.derive()   (구동계 단일진실원천)
  * ev.vehicle.design_report()  (차량 성능/질량/조향/배터리)

에서 **실행 시점에** 읽는다. 하드코딩된 치수 0.

감속기 표는 키 방어적으로 그린다: 스퍼(pairs/z1/z2) 키가 있으면 스퍼로, 없으면 현재
유성 키(Zs/Zp/Zr)로 그린다 — G1(스퍼 전환)이 derive() 스키마를 바꿔도 깨지지 않는다.
"""
from __future__ import annotations
import contextlib
import datetime as _dt
import io
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
OUT = os.path.join(ROOT, "car", "outputs")
sys.path.insert(0, os.path.join(ROOT, "car", "src"))

# ---- 다크 팔레트(기존 시트와 동일 계열) -------------------------------------
BG = "#14130f"
PANEL = "#1e1c17"
EDGE = "#3a352c"
INK = "#ece8e0"
DIM = "#9a9385"
ACCENT = "#e07440"
OK = "#5cc98a"

# 한글 폰트 체인. `import matplotlib.font_manager` 를 명시해야 한다(matplotlib 만
# import 하면 속성이 없어 AttributeError -> 조용히 두부(□□□)로 떨어진다).
import matplotlib.font_manager as _fm

_FAMS = []
for _f in ("Malgun Gothic", "NanumGothic", "DejaVu Sans"):
    try:
        _fm.findfont(_f, fallback_to_default=False)
        _FAMS.append(_f)
    except Exception:
        pass
if _FAMS:
    matplotlib.rcParams["font.family"] = _FAMS
matplotlib.rcParams["axes.unicode_minus"] = False


# ---------------------------------------------------------------- 데이터 수집
def collect():
    """derive() + design_report() 를 실제로 실행해 수치 dict 를 만든다."""
    from ev import driveline_pla as D
    from ev import vehicle as V

    try:
        des = D.derive()
    except TypeError:                       # 시그니처가 바뀌면 기본값으로 재시도
        des = D.derive()

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rep = V.design_report(V.Vehicle())
    return des, rep


def _fmt(x, nd=1, unit=""):
    try:
        return f"{float(x):.{nd}f}{unit}"
    except Exception:
        return "-"


def _z(d, *keys):
    """스키마가 바뀌어도(유성 Zs/Zp/Zr <-> 스퍼 z_pinion/z_gear) 잇수를 집어낸다."""
    for k in keys:
        if d.get(k) is not None:
            return d[k]
    return "-"


def _fam(s):
    """숫자칸은 등폭(정렬), 한글 섞인 칸은 본문 폰트(등폭엔 한글 글리프가 없다)."""
    try:
        str(s).encode("ascii")
        return "monospace"
    except UnicodeEncodeError:
        return _FAMS[0] if _FAMS else "sans-serif"


# ---------------------------------------------------------------- 그리기 헬퍼
def panel(fig, x, y, w, h, title):
    fig.patches.append(FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0.004,rounding_size=0.010",
        transform=fig.transFigure, facecolor=PANEL, edgecolor=EDGE, linewidth=1.0,
        zorder=1))
    fig.text(x + 0.014, y + h - 0.036, title, color=ACCENT, fontsize=11.5,
             fontweight="bold", zorder=3, va="center")
    return x + 0.014, y + h - 0.075


def rows(fig, x, y, items, dy=0.030, kw=0.52, fs=10.2):
    """(라벨, 값) 목록을 두 칼럼(라벨 좌 / 값 우측정렬)으로."""
    for k, v in items:
        fig.text(x, y, str(k), color=DIM, fontsize=fs, va="center", zorder=3)
        fig.text(x + kw, y, str(v), color=INK, fontsize=fs, va="center",
                 ha="right", zorder=3, family=_fam(v))
        y -= dy
    return y


def table(fig, x, y, head, body, colw, dy=0.029, fs=9.6, span=None):
    for c, w in zip(head, colw):
        fig.text(x + w, y, c, color=DIM, fontsize=8.6, va="center", zorder=3,
                 fontweight="bold")
    y -= 0.012
    span = colw[-1] + 0.06 if span is None else span   # 패널 밖으로 새지 않게 명시
    fig.lines.append(plt.Line2D([x, x + span], [y, y], transform=fig.transFigure,
                                color=EDGE, linewidth=1.0, zorder=2))
    y -= 0.020
    for r in body:
        for c, w in zip(r, colw):
            fig.text(x + w, y, str(c), color=INK, fontsize=fs, va="center", zorder=3,
                     family=_fam(c))
        y -= dy
    return y


# ---------------------------------------------------------------------- 빌드
def build(path=None):
    des, rep = collect()
    v = rep["vehicle"]
    mb, rl, br, st, bat, pf = (rep["mass"], rep["roadload"], rep["brakes"],
                               rep["steering"], rep["battery"], rep["performance"])

    stages = des.get("stages") or []
    n_planet = des.get("n_planet")
    reducer = des.get("reducer", "planetary" if n_planet else "spur")

    fig = plt.figure(figsize=(16.0, 10.0), dpi=115)
    fig.patch.set_facecolor(BG)

    # ---- 헤더 ----
    fig.text(0.030, 0.955, "KIT-μ1  치수 종합 시트", color=INK, fontsize=25,
             fontweight="bold", va="center")
    fig.text(0.030, 0.918,
             "모터 토크 하나에서 공식으로 산출된 전 치수 — 이 그림은 실행 시점 derive()/design_report() 값이다",
             color=DIM, fontsize=11, va="center")
    stamp = _dt.datetime.now().strftime("%Y-%m-%d %H:%M")
    fig.text(0.970, 0.955, stamp, color=ACCENT, fontsize=11, va="center", ha="right",
             family="monospace")
    fig.text(0.970, 0.918, "car/src/ev/dimensions_sheet.py", color=DIM, fontsize=9,
             va="center", ha="right", family="monospace")
    fig.lines.append(plt.Line2D([0.030, 0.970], [0.897, 0.897], transform=fig.transFigure,
                                color=EDGE, linewidth=1.2))

    # ---- 상단 KPI 스트립 ----
    kpis = [
        (_fmt(pf.get("v_top_kmh"), 0), "km/h 최고속"),
        (_fmt(des.get("i_act"), 2) + ":1", "총 감속비"),
        (_fmt(bat.get("pack_kWh"), 1), "kWh 팩"),
        (_fmt(mb.get("total_with_driver"), 0), "kg 총중량"),
        (_fmt(des.get("T_wheel"), 0), "N·m 바퀴당"),
        (_fmt(pf.get("range_km"), 0), "km 항속"),
    ]
    x0, w = 0.030, 0.940 / len(kpis)
    for i, (val, lab) in enumerate(kpis):
        cx = x0 + w * i
        fig.patches.append(FancyBboxPatch(
            (cx, 0.800), w - 0.010, 0.078,
            boxstyle="round,pad=0.003,rounding_size=0.008",
            transform=fig.transFigure, facecolor=PANEL, edgecolor=EDGE, linewidth=1.0))
        fig.text(cx + 0.014, 0.852, val, color=ACCENT if i == 0 else INK, fontsize=18,
                 fontweight="bold", va="center", zorder=3)
        fig.text(cx + 0.014, 0.820, lab, color=DIM, fontsize=9, va="center", zorder=3)

    # ---- 좌: 입력 + 차량 제원 ----
    px, py = panel(fig, 0.030, 0.540, 0.298, 0.238, "01  입력 · 차량 제원")
    rows(fig, px, py, [
        ("모터 토크 / 회전수", f"{_fmt(des.get('motor_torque'), 1)} N·m @ {_fmt(des.get('motor_rpm'), 0)} rpm"),
        ("전장 × 전폭", f"{_fmt(getattr(v, 'length_m', None), 2)} × {_fmt(getattr(v, 'width_m', None), 2)} m"),
        ("휠베이스 / 트랙", f"{_fmt(st.get('wheelbase_m'), 2)} / {_fmt(st.get('track_m'), 2)} m"),
        ("휠 지름", f"D{_fmt(des.get('wheel_dia'), 0)} mm"),
        ("공차 / 운전자 포함", f"{_fmt(mb.get('curb'), 0)} / {_fmt(mb.get('total_with_driver'), 0)} kg"),
        ("좌석 / 구동", f"{getattr(v, 'n_seat', 2)}인 · 후륜"),
    ], kw=0.268)

    # ---- 중: 감속기 단별 ----
    px, py = panel(fig, 0.351, 0.540, 0.298, 0.238,
                   f"02  감속기 ({reducer}, {len(stages)}단)")
    if stages and "Zs" in (stages[0] or {}):
        head = ["단", "m", "sun/pl/ring", "i", "링 D", "b"]
        colw = [0.000, 0.040, 0.090, 0.200, 0.238, 0.278]
        body = [[i + 1, _fmt(s.get("m"), 2), f"{s.get('Zs')}/{s.get('Zp')}/{s.get('Zr')}",
                 _fmt(s.get("i"), 2), _fmt(s.get("ring_dia") or (s.get("m", 0) * s.get("Zr", 0)), 0),
                 _fmt(s.get("width"), 0)] for i, s in enumerate(stages)]
        table(fig, px, py, head, colw=colw, body=body, span=0.270)
        yy = py - 0.030 * (len(body) + 1) - 0.020
        fig.text(px, yy, f"유성 {n_planet}개 분담 · 조립 (Zs+Zr)%N=0 · 전위 x="
                         + "/".join(_fmt(s.get("shift_p", 0.0), 2) for s in stages),
                 color=DIM, fontsize=8.8, va="center", zorder=3)
    elif stages:                                   # 스퍼(평행축) 스키마
        head = ["단", "m", "피니언/기어", "i", "a", "b"]
        colw = [0.000, 0.040, 0.090, 0.200, 0.238, 0.278]
        body = [[i + 1, _fmt(s.get("m"), 2),
                 f"{_z(s, 'z_pinion', 'z1', 'Z1')}/{_z(s, 'z_gear', 'z2', 'Z2')}",
                 _fmt(s.get("i"), 2),
                 _fmt(s.get("a") or s.get("center_dist"), 1),
                 _fmt(s.get("width"), 0)] for i, s in enumerate(stages)]
        table(fig, px, py, head, colw=colw, body=body, span=0.270)
        yy = py - 0.030 * (len(body) + 1) - 0.020
        bl = "/".join(_fmt(s.get("backlash"), 2) for s in stages)
        fig.text(px, yy, f"a=중심거리 · b=이폭 · 모듈정책 {des.get('module_policy', '-')} "
                         f"(스텝 {_fmt(des.get('module_step'), 2)}) · 백래시 {bl} mm",
                 color=DIM, fontsize=8.8, va="center", zorder=3)
    else:
        fig.text(px, py, "derive() 가 stages 를 반환하지 않음", color=ACCENT, fontsize=10,
                 va="center", zorder=3)

    # ---- 우: 토크 사슬 ----
    px, py = panel(fig, 0.672, 0.540, 0.298, 0.238, "03  토크 · 허용응력")
    torque_rows = [
        ("설계 입력 토크 T_in", f"{_fmt(des.get('T_in'), 1)} N·m"),
        ("출력(바퀴 총) T_out", f"{_fmt(des.get('T_out'), 1)} N·m"),
        ("바퀴당 T_wheel", f"{_fmt(des.get('T_wheel'), 1)} N·m"),
    ]
    if des.get("T_cap") is not None:                 # 트랙션 캡(결정2)이 있으면 표기
        torque_rows.append(("트랙션 캡 T_cap / 지배",
                            f"{_fmt(des.get('T_cap'), 0)} N·m · {des.get('torque_governed_by', '-')}"))
    else:
        torque_rows.append(("바퀴 수요 / 트랙션 한계",
                            f"{_fmt(rl.get('T_demand_axle'), 0)} / {_fmt(rl.get('T_traction_axle'), 0)} N·m"))
    torque_rows += [
        ("허용 굽힘 / 메시 허용", f"{_fmt(des.get('sigma_bend'), 1)} / {_fmt(des.get('sigma_lim'), 1)} MPa"),
        ("허용 전단", f"{_fmt(des.get('tau_shear'), 1)} MPa"),
    ]
    rows(fig, px, py, torque_rows, kw=0.268)

    # ---- 하좌: 차동 ----
    px, py = panel(fig, 0.030, 0.286, 0.298, 0.238, "04  차동 (직선베벨)")
    m_df = des.get("m_diff")
    zs, zp = des.get("Z_side"), des.get("Z_spider")
    rows(fig, px, py, [
        ("모듈 m", _fmt(m_df, 2)),
        ("사이드 / 스파이더 잇수", f"{zs} / {zp}"),
        ("사이드 피치원 D", f"{_fmt((m_df or 0) * (zs or 0), 0)} mm"),
        ("스파이더 피치원 D", f"{_fmt((m_df or 0) * (zp or 0), 0)} mm"),
        ("스파이더 개수", str(des.get("n_spider", "-"))),
        ("이폭 과잉률", _fmt(des.get("over_diff"), 2)),
    ], kw=0.268)

    # ---- 하중: 성능 ----
    px, py = panel(fig, 0.351, 0.286, 0.298, 0.238, "05  성능 · 제동 · 조향")
    rows(fig, px, py, [
        ("최고속 / 0-40", f"{_fmt(pf.get('v_top_kmh'), 0)} km/h / {_fmt(pf.get('accel_0_top_s'), 1)} s"),
        ("최대 등판", f"{_fmt(pf.get('grade_max_pct'), 0)} %"),
        ("순항 전력 / 등판 전력", f"{_fmt(rl.get('P_cruise_kW'), 2)} / {_fmt(rl.get('P_grade_kW'), 2)} kW"),
        ("정지거리 @{}g".format(_fmt(br.get("decel_g"), 1)), f"{_fmt(br.get('stop_dist_m'), 1)} m"),
        ("애커먼 안/밖", f"{_fmt(st.get('inner_deg'), 0)} / {_fmt(st.get('outer_deg'), 0)} deg"),
        ("회전 반경", f"{_fmt(st.get('turn_radius_m'), 1)} m"),
    ], kw=0.268)

    # ---- 하우: 배터리 · 질량 ----
    px, py = panel(fig, 0.672, 0.286, 0.298, 0.238, "06  배터리 · 질량 배분")
    rows(fig, px, py, [
        # B7: 전압은 vehicle.battery(=COTS_PACK) 에서 받는다. 72 V 리터럴은 R2 개정 전 값이었다.
        ("팩", f"{_fmt(bat.get('pack_kWh'), 2)} kWh · {_fmt(bat.get('V_sys'), 0)} V · "
               f"{_fmt(bat.get('Ah'), 0)} Ah x{bat.get('n_packs', 1)}"),
        ("팩 질량 (COTS)", f"{_fmt(bat.get('mass_LFP_kg'), 1)} kg"),
        ("프레임 / 배터리", f"{_fmt(mb.get('frame'), 0)} / {_fmt(mb.get('battery'), 0)} kg"),
        ("휠 / 모터 / 구동계", f"{_fmt(mb.get('wheels'), 0)} / {_fmt(mb.get('motor'), 0)} / {_fmt(mb.get('driveline'), 0)} kg"),
        ("서스·조향·제동", f"{_fmt(mb.get('susp_steer_brake'), 0)} kg"),
        ("시트·바디·배선", f"{_fmt(mb.get('seats_body_wiring'), 0)} kg"),
    ], kw=0.268)

    # ---- 최하단: 기어 형상 상세 표 ----
    px, py = panel(fig, 0.030, 0.045, 0.940, 0.223, "07  기어 형상 상세 (mm · d=피치 / d_a=이끝 / d_f=이뿌리)")
    head = ["기어", "z", "m", "d", "d_a", "d_f", "b", "비고"]
    colw = [0.000, 0.078, 0.128, 0.185, 0.250, 0.315, 0.375, 0.415]
    body = []
    for i, s in enumerate(stages):
        m = s.get("m") or 0.0
        x = s.get("shift_p", 0.0) or 0.0
        if s.get("Zs") is not None:                        # 유성
            members = (("sun", s.get("Zs"), -x, ""), ("planet", s.get("Zp"), +x, ""),
                       ("ring", s.get("Zr"), +x, ""))
        else:                                              # 스퍼(평행축)
            bl = s.get("backlash")
            note = ("백래시 " + _fmt(bl, 2)) if bl is not None else ""
            members = ((("pinion"), _z(s, "z_pinion", "z1"), 0.0, note),
                       (("gear"), _z(s, "z_gear", "z2"), 0.0, note))
        for tag, z, sh, note in members:
            if z is None or z == "-":
                continue
            d = m * z
            if tag == "ring":
                da, df = d - 2 * m * (1 - sh), d + 2 * 1.25 * m
            else:
                da, df = d + 2 * m * (1 + sh), d - 2 * 1.25 * m + 2 * m * sh
            body.append([f"{i+1}단 {tag}", z, _fmt(m, 2), _fmt(d, 1), _fmt(da, 1),
                         _fmt(df, 1), _fmt(s.get("width"), 0),
                         note or (("전위 x=" + _fmt(sh, 2)) if abs(sh) > 1e-9 else "")])
    if m_df and zs and zp:
        for tag, z in (("차동 side", zs), ("차동 spider", zp)):
            d = m_df * z
            body.append([tag, z, _fmt(m_df, 2), _fmt(d, 1), _fmt(d + 2 * m_df, 1),
                         _fmt(d - 2.5 * m_df, 1), "-", "직선베벨"])
    # 두 칼럼으로 접어 패널 안에 확실히 들어가게 한다(넘침 = 스테일만큼 나쁜 산출물).
    half = (len(body) + 1) // 2
    table(fig, px, py, head, colw=colw, body=body[:half], dy=0.0235, fs=9.2, span=0.455)
    if body[half:]:
        table(fig, px + 0.480, py, head, colw=colw, body=body[half:], dy=0.0235, fs=9.2, span=0.435)

    fig.text(0.030, 0.018,
             "전 수치 = ev.driveline_pla.derive() + ev.vehicle.design_report() 실행 결과. "
             "하드코딩 없음 — 입력을 바꾸고 regen.py 를 돌리면 이 시트가 함께 갱신된다.",
             color=DIM, fontsize=8.8, va="center")

    os.makedirs(OUT, exist_ok=True)
    path = path or os.path.join(OUT, "dimensions_sheet.png")
    fig.savefig(path, facecolor=BG, bbox_inches="tight", pad_inches=0.25)
    plt.close(fig)
    print("wrote %s (%d bytes)" % (path, os.path.getsize(path)))
    print("stages %d  reducer=%s  i_act=%s  rows=%d"
          % (len(stages), reducer, _fmt(des.get("i_act"), 2), len(body)))
    return path


if __name__ == "__main__":
    build()
