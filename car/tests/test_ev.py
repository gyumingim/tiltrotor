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


# ---------- 사이징: 단일모듈·응력한계 ----------
def test_sizing():
    with contextlib.redirect_stdout(io.StringIO()):
        d = dl.design(32.0)
    # 설계값 재선언 금지(B5): 한계·분담수·입력토크 모두 유도결과에서 받는다.
    lim, N = d["sigma_lim"], d["n_planet"]
    # 유성 3기어 응력 (단일모듈 m_planet)
    for Zg in [d["Zs"], d["Zp"], d["Zr"]]:
        s = dl.gear_stress(d["T_in"], d["Zs"], Zg, d["m_planet"], N)
        chk(s <= lim + 1e-6, f"유성 기어 응력<=한계 (Z{Zg}, {s:.1f}<= {lim:.1f})")
    chk(d["m_planet"] in dl.STD_MODULES, "유성 모듈이 표준값")
    chk(d["m_diff"] in dl.STD_MODULES, "차동 모듈이 표준값")
    # i_act 사용 확인 (T_out = T_in*i_act*eta)
    chk(abs(d["T_out"] - d["T_in"] * d["i_act"] * dl.ETA) < 1e-6, "출력토크 i_act 기반")


# ---------- 도로부하 물리 sanity ----------
def test_roadload():
    v = veh.Vehicle()
    rl = veh.roadload(v, 371)
    chk(0.5 < rl["P_cruise_kW"] < 3, f"순항파워 0.5~3kW ({rl['P_cruise_kW']:.2f})")
    chk(rl["P_grade_kW"] > rl["P_cruise_kW"], "등판파워>순항")
    chk(rl["T_traction_axle"] > rl["T_demand_axle"], "트랙션한계>수요토크")
    chk(7 < rl["i_total"] < 8.5, f"감속비 7~8.5 ({rl['i_total']:.2f})")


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
    b = veh.battery(veh.Vehicle())
    chk(2 < b["pack_kWh"] < 6, f"팩 2~6kWh ({b['pack_kWh']:.1f})")
    chk(b["mass_LFP_kg"] > b["mass_NMC_kg"], "LFP질량>NMC")
    chk(20 < b["mass_LFP_kg"] < 60, f"LFP 20~60kg ({b['mass_LFP_kg']:.0f})")


# ---------- 성능 시뮬 ----------
def test_performance():
    v = veh.Vehicle()
    b = veh.battery(v)
    rl = veh.roadload(v, 371)
    pf = veh.performance(v, 371, rl["i_total"], b["pack_kWh"])
    chk(v.top_kmh - 5 <= pf["v_top_kmh"] <= v.top_kmh + 15, f"최고속>=목표 ({pf['v_top_kmh']:.0f})")
    chk(0 < pf["accel_0_top_s"] < 20, f"0-top 가속 유한 ({pf['accel_0_top_s']:.1f}s)")
    chk(pf["grade_max_pct"] >= v.grade_pct, f"등판능력>=목표 ({pf['grade_max_pct']:.0f}%)")
    chk(abs(pf["range_km"] - v.range_km) / v.range_km < 0.3, f"항속~목표 ({pf['range_km']:.0f}km)")
    chk(pf["cruise_ideal_Wh_km"] <= v.consumption_Wh_km, "이론순항<=설계소비(하한)")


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
    # 2단 토크 보존: T_out = T_in * i1 * i2 * eta^2
    from ev import driveline_pla as d2
    with contextlib.redirect_stdout(io.StringIO()):
        dd = d2.design(32.0, n_stages=2)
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
    chk(abs(b["Ah"] * b["V_sys"] - b["pack_kWh"] * 1000) < 1, "배터리 Ah*V=kWh")
    # 차동 50/50: 바퀴토크 = 출력토크/2
    chk(abs(dd["T_wheel"] - dd["T_out"] / 2) < 1e-6, "차동 50/50 바퀴=출력/2")
    # 브레이크 하중이동: 앞+뒤 토크합 관련(앞>뒤, 둘다 양수)
    br = veh.brakes(v, 450)
    chk(br["T_front_wheel"] > 0 and br["T_rear_wheel"] > 0, "브레이크 토크 양수")
    # 트랙션이 수요 이상(구동 가능)
    chk(rl["T_traction_axle"] >= rl["T_demand_axle"], "트랙션>=수요(구동가능)")


if __name__ == "__main__":
    for fn in [test_planetary_conditions, test_sizing, test_roadload,
               test_brakes, test_steering, test_battery, test_performance,
               test_deep, test_3d_valid]:
        fn()
    print("\n" + ("=" * 50))
    if FAIL:
        print(f"실패 {len(FAIL)}건:")
        for f in FAIL:
            print("  -", f)
        sys.exit(1)
    print("전체 통과.")
