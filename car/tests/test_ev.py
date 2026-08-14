"""EV 설계도구 검증 스위트 — 물리·기하 불변식 자동 검사 (비판 자아 자동화).

Run: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/tests/test_ev.py
전 서브시스템의 공식 결과가 물리적으로 말이 되는지, 기하 조건이 지켜지는지 검증.
"""
import io, math, contextlib, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from ev.gears3d import valid_planetary, make
from ev import driveline_pla as dl
from ev import vehicle as veh

FAIL = []


def chk(cond, msg):
    print(("PASS " if cond else "FAIL ") + msg)
    if not cond:
        FAIL.append(msg)


# ---------- 유성 기하/조립 ----------
def test_planetary_conditions():
    # N=5 는 프로젝트 기본(승인설계). 유성이 많을수록 무충돌 조건이 고비율을 막으므로
    # '목표비 근접'은 그 N 에서 기하학적으로 도달 가능한 최대비 이내에서만 요구한다.
    # (최대비를 테스트가 재선언하지 않는다: valid_planetary 에 초대비를 물어 얻는다.)
    for N in [3, 4, 5]:
        i_max = valid_planetary(1e6, N)[3]
        for ratio in [3.0, 5.0, 7.63, 9.0]:
            Zs, Zp, Zr, i = valid_planetary(ratio, N)
            chk(Zr == Zs + 2 * Zp, f"유성 메싱 Zr=Zs+2Zp (r{ratio} N{N})")
            chk((Zs + Zr) % N == 0, f"유성 조립 (Zs+Zr)%N==0 (r{ratio} N{N})")
            chk(Zr - Zp > 9, f"유성 무간섭 Zr-Zp>9 (r{ratio} N{N})")
            chk((Zs + Zp) * math.sin(math.pi / N) > Zp + 2, f"유성 무충돌 (r{ratio} N{N})")
            chk(abs((1 + Zr / Zs) - i) < 1e-9, f"유성 비율 일치 (r{ratio} N{N})")
            # 목표비 근접은 '실현 가능' 구성만: 무충돌 조건상 N 이 클수록 단일단 최대비가
            # 낮다(N4 i<=5.0 / N5 i<=4.5). 그 위는 다단으로 나눠야 하며 여기선 면제.
            if ratio <= i_max:
                chk(abs(i - ratio) / ratio < 0.15,
                    f"유성 목표비 근접 15% (r{ratio} N{N}, i_max{i_max:.2f})")


# ---------- 사이징: 스퍼 2단(기본) 단일모듈·응력한계 ----------
def test_sizing():
    """기본 경로 = 스퍼 2단 + 트랙션 캡. 설계값 재선언 금지(B5): 전부 유도결과에서."""
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design()
    lim = d["sigma_lim"]
    chk(d["reducer"] == "spur", f"기본 감속기 = 스퍼 ({d['reducer']})")
    for si, s in enumerate(d["stages"]):
        # 한 메시 = 단일 공통모듈. 두 기어 모두 그 모듈에서 허용 이내라야 한다.
        for tag, Z in [("피니언", s["z_pinion"]), ("기어", s["z_gear"])]:
            sg = dl.gear_stress(s["T_pin"], s["z_pinion"], Z, s["m"], 1)
            chk(sg <= lim + 1e-6,
                f"스퍼 {si+1}단 {tag} 응력<=한계 (Z{Z}, {sg:.2f}<={lim:.2f})")
        chk(abs(s["a"] - s["m"] * (s["z_pinion"] + s["z_gear"]) / 2) < 1e-9,
            f"스퍼 {si+1}단 중심거리 a=m(zp+zg)/2 ({s['a']:.1f}mm)")
        chk(abs(s["width"] - dl.K_FACE * s["m"]) < 1e-9,
            f"스퍼 {si+1}단 이폭 b=K_FACE*m ({s['width']:.1f}mm)")
        chk(s["ok"], f"스퍼 {si+1}단 사이징 성립(ok)")
    # 차동: 직선베벨이므로 헤링본 보너스 금지(결정4) -> 한계는 sigma_bend 그대로
    chk(abs(d["sigma_diff"] - d["sigma_bend"]) < 1e-9,
        f"차동 베벨 허용 = 굽힘 {d['sigma_bend']:.2f} (헤링본 x{dl.HERRINGBONE} 미적용)")
    for Z in [d["Z_side"], d["Z_spider"]]:
        sg = dl.gear_stress(d["T_wheel"], d["Z_side"], Z, d["m_diff"], d["n_spider"] // 2)
        chk(sg <= d["sigma_diff"] + 1e-6,
            f"차동 베벨 응력<=한계 (Z{Z}, {sg:.2f}<={d['sigma_diff']:.2f})")
    # 총감속비: 잇수에서만 나온다(재선언 금지)
    i_teeth = 1.0
    for s in d["stages"]:
        i_teeth *= s["z_gear"] / s["z_pinion"]
    chk(abs(d["i_act"] - i_teeth) < 1e-12, f"i_act = 잇수곱 ({d['i_act']:.4f})")
    chk(abs(d["i_act"] - 6.3979) / 6.3979 < 0.005,
        f"i_act 가 6.3979(R2 실모터 17/43x2) 의 0.5% 이내 ({d['i_act']:.4f})")


# ---------- 트랙션 캡(결정2) ----------
def test_traction_cap():
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design()
    ci = d["cap_inputs"]
    want = ci["mu"] * ci["m_total_kg"] * ci["g"] * ci["rear_frac"] * ci["r_m"]
    chk(abs(d["T_cap"] - want) < 1e-9,
        f"캡 공식 mu*m*g*rear*r = {d['T_cap']:.2f} N.m (바퀴총)")
    chk(abs(d["T_cap"] - 136.57) < 0.05, f"캡 = 136.6 N.m ({d['T_cap']:.2f})")
    # 모터경로엔 KS, 캡엔 KS 없음
    chk(abs(d["T_in"] - d["motor_torque"] * dl.KS) < 1e-9,
        f"모터경로에만 KS={dl.KS} (T_in {d['T_in']:.1f})")
    chk(abs(d["T_motor_path"] - d["T_in"] * d["i_act"] * dl.ETA ** len(d["stages"])) < 1e-9,
        f"모터경로 바퀴총 = T_in*i*eta^n ({d['T_motor_path']:.1f})")
    chk(abs(d["T_out"] - min(d["T_cap"], d["T_motor_path"])) < 1e-9,
        "설계토크 = min(모터경로, 트랙션캡)")
    chk(d["torque_governed_by"] == "traction_cap",
        f"150kg 기본에서 캡이 지배 ({d['torque_governed_by']})")
    chk(abs(d["T_wheel"] - d["T_out"] / 2) < 1e-9,
        f"바퀴당 = 총/2 = {d['T_wheel']:.1f} N.m (개방차동 50/50)")
    # 캡이 안 걸릴 만큼 무거우면 모터가 지배해야 한다(경로 전환 확인)
    with contextlib.redirect_stdout(io.StringIO()):
        d2 = dl.design(m_total_kg=600.0)
    chk(d2["torque_governed_by"] == "motor",
        f"600kg 이면 모터가 지배 ({d2['torque_governed_by']}, 캡 {d2['T_cap']:.0f})")


# ---------- 모듈 정책(결정5) + 확정 치수(결정3/4) ----------
def test_module_policy():
    chk(abs(dl.round_module(6.2, "print", 0.25)[0] - 6.25) < 1e-9, "print 0.25: 6.2 -> 6.25")
    chk(abs(dl.round_module(6.25, "print", 0.25)[0] - 6.25) < 1e-9, "print 0.25: 6.25 유지")
    chk(abs(dl.round_module(6.224, "print", 0.5)[0] - 6.5) < 1e-9, "print 0.5: 6.224 -> 6.5")
    chk(abs(dl.round_module(5.323, "print", 0.5)[0] - 5.5) < 1e-9, "print 0.5: 5.323 -> 5.5")
    chk(dl.round_module(6.224, "std")[0] == 8, "std: 6.224 -> 8 (표준모듈 낭비)")
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design()
    m1, m2 = d["stages"][0]["m"], d["stages"][1]["m"]
    chk((m1, m2) == (6.5, 8.5), f"스퍼 모듈 1단 m6.5 / 2단 m8.5 (KF_EXT 2.09 실측 반영) (m{m1} / m{m2})")
    chk(d["m_diff"] == 6.5, f"확정 차동 모듈 m6.5 (m{d['m_diff']})")
    chk((d["m_diff"] * d["Z_side"], d["m_diff"] * d["Z_spider"]) == (156.0, 104.0),
        f"확정 차동 피치경 side D156 / spider D104 "
        f"(D{d['m_diff']*d['Z_side']:.0f} / D{d['m_diff']*d['Z_spider']:.0f})")
    chk((d["stages"][0]["backlash"], d["stages"][1]["backlash"], d["backlash_diff"])
        == (0.30, 0.40, 0.45), "백래시 1단0.30 / 2단0.40 / 차동0.45 (결정6)")
    # 모듈은 원시값의 올림이다(정책 준수 자체를 검증)
    for s in d["stages"]:
        chk(s["m"] >= s["m_raw"] and s["m"] - s["m_raw"] < d["module_step"],
            f"모듈 올림 준수 m{s['m']} >= 원시 {s['m_raw']:.3f}")


# ---------- 단 토크 역전파(스퍼) ----------
def test_spur_backprop():
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design()
    st = d["stages"]
    chk(abs(st[-1]["T_gear"] - d["T_out"]) < 1e-9,
        f"최종단 기어토크 = 설계 바퀴총 ({st[-1]['T_gear']:.1f})")
    for si, s in enumerate(st):
        chk(abs(s["T_gear"] - s["T_pin"] * s["i"]) < 1e-9,
            f"{si+1}단 T_gear = T_pin*i ({s['T_pin']:.1f}x{s['i']:.4f})")
    for si in range(len(st) - 1):
        chk(abs(st[si]["T_gear"] - st[si + 1]["T_pin"]) < 1e-9,
            f"{si+1}단 출력 = {si+2}단 입력 ({st[si]['T_gear']:.1f} N.m)")
    # 샤프트: 캡 반영된 토크로 사이징 + 전단엔 헤링본 보너스 없음
    for sh in d["shafts"]:
        chk(abs(sh["dia"] - dl.shaft_dia(sh["T"], tau=d["tau_shear"])) < 1e-9,
            f"샤프트 {sh['name']} D{sh['dia']:.1f} = 전단허용 {d['tau_shear']:.2f}MPa 기준")
    chk(d["shafts"][0]["T"] < d["T_in"],
        f"입력축 토크 {d['shafts'][0]['T']:.1f} < 모터경로 {d['T_in']:.1f} (캡 지배)")


# ---------- 레거시 유성 경로 불변식 ----------
def test_planetary_legacy():
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design(32.0, n_stages=2, reducer="planetary")
    lim, N = d["sigma_lim"], d["n_planet"]
    for Zg in [d["Zs"], d["Zp"], d["Zr"]]:
        s = dl.gear_stress(d["T_in"], d["Zs"], Zg, d["m_planet"], N)
        chk(s <= lim + 1e-6, f"[레거시] 유성 기어 응력<=한계 (Z{Zg}, {s:.1f}<={lim:.1f})")
    chk(d["m_planet"] in dl.STD_MODULES, "[레거시] 유성 모듈이 표준값")
    chk(d["m_diff"] in dl.STD_MODULES, "[레거시] 차동 모듈이 표준값")
    # 레거시는 트랙션 캡을 적용하지 않는다(회귀보존) - 모터경로 그대로
    chk(d["torque_governed_by"].startswith("motor"),
        f"[레거시] 캡 미적용 ({d['torque_governed_by']})")
    T = d["T_in"]
    for s in d["stages"]:
        T *= s["i"] * dl.ETA
    chk(abs(d["T_out"] - T) < 1e-6, "[레거시] 출력토크 = T_in*prod(i*eta)")


# ---------- 도로부하 물리 sanity ----------
def test_roadload():
    v = veh.Vehicle()
    rl = veh.roadload(v, 371)
    chk(0.5 < rl["P_cruise_kW"] < 3, f"순항파워 0.5~3kW ({rl['P_cruise_kW']:.2f})")
    chk(rl["P_grade_kW"] > rl["P_cruise_kW"], "등판파워>순항")
    chk(rl["T_traction_axle"] > rl["T_demand_axle"], "트랙션한계>수요토크")
    chk(5.5 < rl["i_total"] < 8.5, f"감속비 5.5~8.5 (실모터 3000rpm i6.40 포함) ({rl["i_total"]:.2f})")


# ---------- 브레이크: 앞>뒤, 정지거리 ----------
def test_brakes():
    v = veh.Vehicle()
    br = veh.brakes(v, 450)
    chk(br["T_front_wheel"] > br["T_rear_wheel"], "앞브레이크토크>뒤(하중이동)")
    chk(5 < br["stop_dist_m"] < 15, f"정지거리 5~15m ({br['stop_dist_m']:.1f})")


# ---------- 조향: 애커먼 안>밖, 회전반경 ----------
def test_steering():
    st = veh.steering(veh.Vehicle())
    chk(st["inner_deg"] > st["outer_deg"], "애커먼 안쪽각>바깥각")
    chk(3 < st["turn_radius_m"] < 6, f"회전반경 3~6m ({st['turn_radius_m']:.1f})")


# ---------- 배터리: 에너지·전압·질량 ----------
def test_battery():
    v = veh.Vehicle()
    b = veh.battery(v)
    # R2 COTS 실팩(48V 1.55kWh 8.5kg) 기준 - 구 72V 역산 어서션 대체
    chk(abs(b["pack_kWh"] - veh.COTS_PACK["kWh"] * b["n_packs"]) < 1e-9,
        f"팩 = COTS 1.55kWh x n ({b['pack_kWh']:.2f})")
    chk(abs(b["mass_LFP_kg"] - veh.COTS_PACK["mass_kg"] * b["n_packs"]) < 1e-9,
        f"팩질량 = COTS 8.5kg x n ({b['mass_LFP_kg']:.1f})")
    chk(b["range_gap"] == (b["range_km_actual"] < v.range_km),
        f"항속격차 플래그 정직 (실 {b['range_km_actual']:.0f} vs 목표 {v.range_km:.0f})")


# ---------- 성능 시뮬 ----------
def test_performance():
    v = veh.Vehicle()
    b = veh.battery(v)
    rl = veh.roadload(v, 371)
    pf = veh.performance(v, 371, rl["i_total"], b["pack_kWh"])
    chk(v.top_kmh - 5 <= pf["v_top_kmh"] <= v.top_kmh + 15, f"최고속>=목표 ({pf['v_top_kmh']:.0f})")
    chk(0 < pf["accel_0_top_s"] < 20, f"0-top 가속 유한 ({pf['accel_0_top_s']:.1f}s)")
    chk(pf["grade_max_pct"] >= v.grade_pct, f"등판능력>=목표 ({pf['grade_max_pct']:.0f}%)")
    chk(abs(pf["range_km"] - b["range_km_actual"]) < 1.0,
        f"성능 항속 = 실팩 항속 정합 ({pf['range_km']:.0f}km, COTS 1팩 - 목표미달은 정직 보고)")
    chk(pf["cruise_ideal_Wh_km"] <= v.consumption_Wh_km, "이론순항<=설계소비(하한)")


# ---------- 설계 그래프 게이트 (PDG 래칫) ----------
def test_pdg():
    """상수 의존그래프 위반이 기준선을 넘지 않는가(래칫).

    게이트 본체는 car/src/ev/pdg/, 보고서는 car/PDG.md. 여기서 보는 것은 하나뿐이다:
    **이번 변경이 위반을 늘렸는가.** AST 전용이라 build123d/OCC 를 임포트하지 않는다."""
    from ev.pdg import gate as pg, scan as ps
    reg = ps.load_registry()
    _F, rc, counts, verdict, _d = pg.gate(ps.scan(), reg, reg.get("baseline", {}))
    over = [k for k in pg.GATE_IDS if verdict[k]["verdict"] == "FAIL"]
    chk(rc == 0, f"PDG 래칫 유지 (위반 {sum(counts.values())}건, 기준선 초과 {over or '없음'})")


# ---------- 3D 어셈블리 유효성 ----------
def test_3d_valid():
    comp, info = make()
    chk(len(comp.children) == info["N"] + 2, "바디수 = 유성N + sun + ring")
    vols = [c.volume for c in comp.children]
    chk(all(v > 0 for v in vols), "모든 바디 부피 양수(유효 솔리드)")


# ---------- 심화 검증 (물리 보존/정합) ----------
def test_deep():
    # 유성 중심거리 정합: sun-planet 중심 = planet-ring 중심
    for ratio in [3.0, 5.0, 7.63]:
        Zs, Zp, Zr, i = valid_planetary(ratio, 3)
        a_sp = (Zs + Zp)              # /2*m 공통이므로 잇수합 비교
        a_pr = (Zr - Zp)
        chk(a_sp == a_pr, f"유성 중심거리 정합 sun-planet==planet-ring (r{ratio})")
    # 2단 토크 보존: T_out = T_in * i1 * i2 * eta^2  (레거시 유성 경로 - 캡 미적용)
    from ev import driveline_pla as d2
    with contextlib.redirect_stdout(io.StringIO()):
        dd = d2.design(32.0, n_stages=2, reducer="planetary")
    # 감속비·분담수·허용은 유도결과에서 (B5: 테스트가 설계값을 재선언하지 않는다.
    # 단분할도 유도결과 stages 를 그대로 쓴다 - 테스트가 잇수선정을 재계산하면
    # practical 탐색(N=5 기본)과 등비분할이 갈라져 조용히 깨진다 = B1 위반.)
    T_in = dd["T_in"]
    stages = dd["stages"]
    chk(len(stages) == dd["n_stages"], f"단수 = {dd['n_stages']} ({len(stages)}단 유도)")
    T_prop = T_in
    for s in stages:
        T_prop *= s["i"] * d2.ETA
    chk(abs(dd["T_out"] - T_prop) < 1e-6, "2단 토크 보존 T_out=T_in*i1*i2*eta^2")
    # 전위 규칙: 소잇수 유성(<=SHIFT_Z_MAX)에는 양의 전위가 붙어 있어야 한다
    for si, s in enumerate(stages):
        want = d2.SHIFT_PLANET if s["Zp"] <= d2.SHIFT_Z_MAX else 0.0
        chk(abs(s["shift_p"] - want) < 1e-9,
            f"전위 규칙 stage{si+1} Zp{s['Zp']} x={s['shift_p']} (기대 {want})")
    # 감속 관계: wheel_rpm * i = motor_rpm
    v = veh.Vehicle()
    rl = veh.roadload(v, 371)
    chk(abs(rl["wheel_rpm"] * rl["i_total"] - v.motor_rpm) < 1, "감속 wheel_rpm*i=motor_rpm")
    # 배터리 에너지 정합: Ah * V ~ kWh*1000
    b = veh.battery(v)
    # 실팩: 공칭 48V ~ 만충 58.8V 창 안에 카탈로그 kWh 가 있어야 정합(14S Li-ion)
    chk(b["V_sys"] * b["Ah"] <= b["pack_kWh"] * 1000 <= 58.8 / 48.0 * b["V_sys"] * b["Ah"],
        "배터리 kWh 가 공칭~만충 V x Ah 창 안 (실팩 카탈로그 정합)")
    # 차동 50/50: 바퀴토크 = 출력토크/2
    chk(abs(dd["T_wheel"] - dd["T_out"] / 2) < 1e-6, "차동 50/50 바퀴=출력/2")
    # 브레이크 하중이동: 앞+뒤 토크합 관련(앞>뒤, 둘다 양수)
    br = veh.brakes(v, 450)
    chk(br["T_front_wheel"] > 0 and br["T_rear_wheel"] > 0, "브레이크 토크 양수")
    # 트랙션이 수요 이상(구동 가능)
    chk(rl["T_traction_axle"] >= rl["T_demand_axle"], "트랙션>=수요(구동가능)")


if __name__ == "__main__":
    for fn in [test_planetary_conditions, test_sizing, test_traction_cap,
               test_module_policy, test_spur_backprop, test_planetary_legacy,
               test_roadload, test_brakes, test_steering, test_battery,
               test_performance, test_deep, test_pdg, test_3d_valid]:
        fn()
    print("\n" + ("=" * 50))
    if FAIL:
        print(f"실패 {len(FAIL)}건:")
        for f in FAIL:
            print("  -", f)
        sys.exit(1)
    print("전체 통과.")
