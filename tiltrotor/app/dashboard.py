"""Streamlit dashboard for the tiltrotor conceptual-design tool.

Run:  streamlit run app/dashboard.py

Left panel = the fixed problem (tilt layout, mission, objective priorities,
search bounds). Press Optimize; the right panel shows the best design, its
performance, a planform + 3D view, and the drag polar.
"""
from __future__ import annotations

import sys
from datetime import date
from pathlib import Path

import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.aero import cruise_polar  # noqa: E402
from tiltrotor.config import (  # noqa: E402
    AIRFOIL_CANDIDATES, Bounds, DesignInputs, MaterialSpec, Mission,
    ObjectiveWeights, TiltConfig, validate_inputs,
)
from tiltrotor.geometry import build_airplane, _trapezoid_chords  # noqa: E402
from tiltrotor.optimize import optimize  # noqa: E402
from tiltrotor.layout import compute_layout  # noqa: E402
from tiltrotor.structures import compute_structures  # noqa: E402
from tiltrotor import export, verify, solid, bom, panelviz, partdrawings, printing  # noqa: E402

st.set_page_config(page_title="Tiltrotor Designer", page_icon="🚁", layout="wide")
st.title("🚁 틸트로터 개념설계 최적화기")
st.caption("AeroSandbox(VLM + NeuralFoil) 엔진 · 조건을 넣으면 최적 날개 형상·기체 크기를 찾아줍니다.")

st.image("https://upload.wikimedia.org/wikipedia/commons/thumb/8/87/V-22_Osprey_Tiltrotor.jpg/640px-V-22_Osprey_Tiltrotor.jpg", caption="V-22 Osprey (틸트로터의 대표적인 예시)")


# ------------------------------------------------------------------ sidebar
with st.sidebar:
    st.header("1. 형상 구성 (고정)")
    tilt = st.radio("틸트 구성", list(TiltConfig),
                    format_func=lambda t: {"all4": "4개 전부 틸트", "front2": "앞 2개만 틸트"}[t.value])
    n_rotors = 4   # quad tiltrotor: layout/tilt/download are all built for 4
    st.caption("로터 개수: 4 (쿼드 고정)")
    n_wings = st.selectbox("날개 개수", [1, 2], index=0,
                           format_func=lambda n: {1: "1 (단엽)", 2: "2 (직렬 탠덤)"}[n])
    add_tail = st.checkbox("꼬리(안정판) 자동 추가", value=True,
                           help="단엽에만 적용. 탠덤(2날개)은 뒷날개가 안정판 역할.")
    target_sm = st.slider("목표 정적여유 (% MAC)", 5, 25, 15,
                          help="순항 피치 안정성. 보통 10~15%가 적당(클수록 안정↑, 조종성↓).") / 100.0

    st.header("2. 미션")
    payload = st.number_input("적재량 (kg)", 0.0, 100.0, 2.0, 0.5)
    payload_ext = st.checkbox("적재를 외부(기체 밑)에 매달기", value=False,
                              help="켜면 몸통을 적재물 부피만큼 키우지 않습니다(더 작아짐). "
                                   "대신 매단 짐의 공기저항이 추가됩니다(순항 항력↑). "
                                   "무게는 어느 쪽이든 그대로 반영됩니다.")
    cruise_v = st.number_input("순항 속도 (m/s)", 8.0, 80.0, 20.0, 1.0)
    altitude = st.number_input("고도 (m)", 0.0, 5000.0, 0.0, 100.0)
    endurance = st.number_input("목표 체공 (분)", 5.0, 300.0, 30.0, 5.0)
    hover_t = st.number_input("호버 시간 예산 (분)", 0.5, 20.0, 2.0, 0.5)

    st.header("3. 최적화 목표 우선순위")
    w_hover = st.slider("호버 전력 최소화", 0.0, 3.0, 1.0, 0.5)
    w_cruise = st.slider("순항 전력 최소화", 0.0, 3.0, 1.0, 0.5)
    w_weight = st.slider("중량 최소화", 0.0, 3.0, 1.0, 0.5)

    with st.expander("4. 탐색 범위 (고급)"):
        span_rng = st.slider("스팬 (m)", 0.5, 5.0, (0.8, 3.0))
        ar_rng = st.slider("가로세로비 (AR)", 4.0, 20.0, (5.0, 14.0))
        r_rng = st.slider("로터 반지름 (m)", 0.08, 0.8, (0.12, 0.45))

    with st.expander("5. 재료 / 프린팅 (무게 추정)"):
        use_printed = st.checkbox("3D 프린팅 질량으로 추정", value=True)
        struct_cal = st.slider("무게 보정계수 (실측 후 조정)", 0.5, 1.5, 1.0, 0.05,
                               help="실제 기체를 만들어 무게를 재면 여기서 보정. "
                                    "기본 1.0은 보수적(과대) 경향 — VALIDATION.md 참고.")
        mat_density = st.number_input("재료 밀도 (kg/m³)", 500.0, 2000.0, 1240.0, 10.0,
                                      help="PLA ≈ 1240")
        n_walls = st.number_input("벽(월) 개수", 1, 8, 2)
        line_w = st.number_input("라인 폭 (mm)", 0.2, 1.0, 0.4, 0.05)
        infill = st.number_input("채움 비율 (%)", 0.0, 100.0, 5.0, 1.0) / 100.0
        bed_mm = st.number_input("프린트 베드 크기 (mm)", 100.0, 400.0, 250.0, 10.0,
                                 help="이 크기를 넘는 부품은 STL이 자동 분할됩니다.")
        spar_channel = st.checkbox("날개 카본스파 통로 자동 천공(끝막음)", value=True,
                                   help="기본 켜짐: 8mm 통로를 미리 뚫되 양끝을 25mm 막아 "
                                        "카본이 밖으로 안 보이게(속에 묻힘) 처리합니다. "
                                        "끄면 솔리드 날개로 나와 직접 천공.")

    budget = st.select_slider("탐색 강도", ["fast", "normal", "thorough"], value="fast",
                              format_func=lambda b: {"fast": "빠름 (~1-2분)", "normal": "보통 (~3-5분)",
                                                     "thorough": "정밀 (~10분+)"}[b])
    run = st.button("🚀 최적화 실행", type="primary", use_container_width=True)


def make_inputs() -> DesignInputs:
    return DesignInputs(
        tilt=tilt, n_rotors=n_rotors, n_wings=n_wings,
        mission=Mission(payload_kg=payload, payload_external=payload_ext,
                        cruise_speed_ms=cruise_v, altitude_m=altitude,
                        target_endurance_min=endurance, hover_time_min=hover_t),
        weights=ObjectiveWeights(hover=w_hover, cruise=w_cruise, weight=w_weight),
        bounds=Bounds(span_m=span_rng, aspect_ratio=ar_rng, rotor_radius_m=r_rng),
        material=MaterialSpec(use_printed=use_printed, density_kg_m3=mat_density,
                              n_walls=int(n_walls), line_width_mm=line_w,
                              infill_fraction=infill),
        add_tail=add_tail, target_static_margin=target_sm,
        structure_calibration=struct_cal, wing_spar_channel=spar_channel,
    )


def planform_figure(dv, n_wings) -> go.Figure:
    """Top-down planform outline (both half-wings)."""
    fig = go.Figure()
    areas = [dv.wing_area_m2] if n_wings == 1 else [dv.wing_area_m2 / 2] * 2
    x_offsets = [0.0] if n_wings == 1 else [0.0, 2.5 * _trapezoid_chords(areas[0], dv.span_m, dv.taper)[0]]
    for area, x0 in zip(areas, x_offsets):
        c_root, c_tip = _trapezoid_chords(area, dv.span_m, dv.taper)
        half = dv.span_m / 2
        x_tip = x0 + half * np.tan(np.radians(dv.sweep_deg))
        # right half then mirror
        xs = [x0, x_tip, x_tip + c_tip, x0 + c_root, x0]
        ys = [0, half, half, 0, 0]
        for sign in (1, -1):
            fig.add_trace(go.Scatter(x=[y * sign for y in ys], y=[-x for x in xs],
                                     fill="toself", mode="lines",
                                     line=dict(color="#2563eb"), showlegend=False))
    fig.update_layout(title="평면 형상 (위에서 본 모습)", xaxis_title="스팬 방향 (m)",
                      yaxis_title="기체 길이 방향 (m)", height=380,
                      yaxis_scaleanchor="x", yaxis_scaleratio=1, margin=dict(l=0, r=0, t=40, b=0))
    return fig


def polar_figure(inp, dv) -> go.Figure:
    ap = build_airplane(dv, n_wings=inp.n_wings)
    from tiltrotor.mission import _cruise_extra_CDA
    pol = cruise_polar(ap, inp.mission.cruise_speed_ms, inp.mission.altitude_m,
                       _cruise_extra_CDA(dv, inp))
    fig = go.Figure(go.Scatter(x=pol["CD"], y=pol["CL"], mode="lines+markers",
                               line=dict(color="#16a34a")))
    fig.update_layout(title="순항 항력 극선 (Drag Polar)", xaxis_title="CD", yaxis_title="CL",
                      height=380, margin=dict(l=0, r=0, t=40, b=0))
    return fig


def sizing_figure(sz) -> go.Figure:
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=sz.ws_axis, y=sz.pw_cruise, mode="lines",
                             name="순항", line=dict(color="#16a34a")))
    fig.add_trace(go.Scatter(x=sz.ws_axis, y=sz.pw_climb, mode="lines",
                             name="상승", line=dict(color="#f59e0b")))
    fig.add_hline(y=sz.pw_hover, line=dict(color="#2563eb", dash="dash"),
                  annotation_text="호버")
    fig.add_vline(x=sz.ws_stall, line=dict(color="#b91c1c", dash="dash"),
                  annotation_text="실속 한계")
    fig.add_trace(go.Scatter(x=[sz.ws_design], y=[sz.pw_design], mode="markers",
                             name="설계점", marker=dict(color="#111", size=12, symbol="star")))
    fig.update_layout(title="제약 다이어그램 (필요 출력/중량 vs 날개하중)",
                      xaxis_title="날개하중 W/S [N/m²]", yaxis_title="출력하중 P/W [W/N]",
                      height=380, margin=dict(l=0, r=0, t=40, b=0))
    return fig


def solid_figure(tris) -> go.Figure:
    """Clean opaque solid preview (the real OML) — no aero-mesh overlay, so it
    reads as an actual aircraft instead of the busy loading+body double-image."""
    t = tris / 1000.0                              # mm -> m
    v = t.reshape(-1, 3)
    n = len(t)
    fig = go.Figure(go.Mesh3d(
        x=v[:, 0], y=v[:, 1], z=v[:, 2],
        i=3 * np.arange(n), j=3 * np.arange(n) + 1, k=3 * np.arange(n) + 2,
        color="#9fb3c8", opacity=1.0, flatshading=True, hoverinfo="skip",
        showscale=False,
        lighting=dict(ambient=0.55, diffuse=0.85, specular=0.2, roughness=0.5),
        lightposition=dict(x=-1200, y=-1000, z=2500)))
    fig.update_layout(scene=dict(
        aspectmode="data",
        xaxis=dict(visible=False), yaxis=dict(visible=False), zaxis=dict(visible=False),
        camera=dict(eye=dict(x=-1.5, y=-1.4, z=0.85))),
        height=560, margin=dict(l=0, r=0, t=10, b=0))
    return fig


def transition_figure(tr) -> go.Figure:
    """Nacelle tilt schedule + thrust demand across the hover<->cruise transition."""
    V = tr["speeds"]
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=V, y=tr["tilt_deg"], mode="lines+markers", name="나셀 틸트각 (°)",
                             line=dict(color="#2563eb", width=3), yaxis="y1"))
    tw = [t / tr["T_max_N"] for t in tr["thrust_req_N"]]
    fig.add_trace(go.Scatter(x=V, y=tw, mode="lines", name="필요추력 / 최대추력",
                             line=dict(color="#dc2626", width=2, dash="dot"), yaxis="y2"))
    fig.add_vline(x=tr["v_stall_ms"], line=dict(color="#059669", dash="dash"),
                  annotation_text=f"전이완료 {tr['v_stall_ms']:.1f} m/s")
    fig.add_vline(x=tr["v_cruise_ms"], line=dict(color="#6b7280", dash="dot"),
                  annotation_text=f"순항 {tr['v_cruise_ms']:.0f}")
    fig.update_layout(
        title=f"전이 코리도 — 틸트 스케줄 ({'성립' if tr['corridor_exists'] else '불성립'}, "
              f"추력여유 {tr['min_thrust_margin']:.1f})",
        xaxis_title="대기속도 V [m/s]",
        yaxis=dict(title="나셀 틸트각 [°] (0=호버, 90=순항)", range=[0, 95]),
        yaxis2=dict(title="필요추력/최대추력", overlaying="y", side="right", range=[0, 1.1]),
        height=380, margin=dict(l=0, r=0, t=40, b=0),
        legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="left", x=0))
    return fig


def vlm_mesh_figure(mesh, body_tris=None) -> go.Figure:
    fig = go.Figure()
    if body_tris is not None:                      # full aircraft body (grey)
        bt = body_tris / 1000.0                    # mm -> m to match VLM frame
        bv = bt.reshape(-1, 3)
        nb = len(bt)
        fig.add_trace(go.Mesh3d(
            x=bv[:, 0], y=bv[:, 1], z=bv[:, 2],
            i=3 * np.arange(nb), j=3 * np.arange(nb) + 1, k=3 * np.arange(nb) + 2,
            color="lightgrey", opacity=0.35, hoverinfo="skip", showscale=False,
            flatshading=True, name="body"))
    V = mesh["verts"]                              # lifting surfaces, loaded
    fig.add_trace(go.Mesh3d(
        x=V[:, 0], y=V[:, 1], z=V[:, 2],
        i=mesh["i"], j=mesh["j"], k=mesh["k"],
        intensity=mesh["intensity"], intensitymode="cell",
        colorscale="RdBu_r", showscale=True, flatshading=True,
        colorbar=dict(title="ΔCp"), name="loading"))
    fig.update_layout(
        title=f"전기체 풀 메쉬 · 날개/꼬리 국부하중 + 동체 (CL={mesh['CL']:.2f}, {mesh['n_panels']}패널)",
        scene=dict(aspectmode="data"), height=560, margin=dict(l=0, r=0, t=40, b=0))
    return fig


# ------------------------------------------------------------------ run
if run:
    inp = make_inputs()
    problems = validate_inputs(inp)
    if problems:
        for pmsg in problems:
            st.error(f"⚠️ {pmsg}")
    else:
        bar = st.progress(0.0, text="최적화 시작...")
        try:
            best = optimize(inp, budget=budget,
                            progress=lambda f, m: bar.progress(f, text=m))
            st.session_state["best"] = best
            st.session_state["inp"] = inp
        except Exception as e:
            st.error(f"최적화 중 오류: {e}")
        finally:
            bar.empty()

if "best" in st.session_state:
    best = st.session_state["best"]
    inp = st.session_state["inp"]
    d, r = best.design, best.result

    if not r.feasible:
        st.error(f"실행 가능한 설계를 찾지 못했습니다: {r.reason}. 미션/범위를 완화해 보세요.")
    else:
        # ---- 한눈에 보는 설계 요약 (신규 사용자용 종합 판정) ----
        from tiltrotor.flight import flight_checks
        _lay0 = compute_layout(d, inp, r)
        _sf = compute_structures(d, inp, r).safety_factor
        _fc = flight_checks(d, inp, r, _lay0)
        checks = {
            "비행 성립 (실속·수렴)": r.feasible,
            "구조 안전 (SF≥1.5)": _sf >= 1.5,
            "무게 균형 (트림)": _lay0.balance_ok,
            "세로 안정 (SM>0)": r.static_margin > 0.01,
            "호버 여유 (디스크로딩)": _fc["hover_ok"],
            "조종면 (에일·엘리·러더)": _fc["controllable"],
            "전이 코리도 (호버↔순항)": _fc["transition_ok"],
            "배터리 전류 (C-rate)": _fc["battery_power_ok"],
        }
        allok = all(checks.values())
        st.subheader("🧾 설계 요약" + ("  —  ✅ 전 항목 통과" if allok else "  —  ⚠️ 확인 필요"))
        cc = st.columns(len(checks))
        for col, (label, ok) in zip(cc, checks.items()):
            col.metric(label, "✅" if ok else "⚠️")
        st.markdown(
            f"**{inp.n_rotors}로터 {inp.tilt.value} 틸트로터** · 스팬 **{d.span_m*1000:.0f}mm** · "
            f"MTOW **{r.mtow_kg:.2f}kg** · 체공 **{inp.mission.target_endurance_min:.0f}분** · "
            f"에어포일 **{d.airfoil}** · 안전율 **{_sf:.2f}** · 정적여유 **{r.static_margin*100:.0f}%**")
        _cs, _tw = _fc["surfaces"], _fc["thrust"]
        _el = f" · 엘리베이터 {_cs['elevator']['span_mm']:.0f}mm · 러더 {_cs['rudder']['span_mm']:.0f}mm" if "elevator" in _cs else ""
        st.markdown(
            f"🛫 **비행 적합성**: 에일러론 {_cs['aileron']['span_mm']:.0f}mm(25%시위){_el} · "
            f"**모터 필요 최대추력 {_tw['req_max_thrust_per_motor_N']/9.81*1000:.0f}g/개** "
            f"(호버 {_tw['hover_thrust_per_motor_N']/9.81*1000:.0f}g × T/W2) · 디스크로딩 {_tw['disk_loading_Nm2']:.0f} N/m²")
        _bp, _tr = _fc["battery_power"], _fc["transition"]
        st.markdown(
            f"🔋 **배터리 전류**: {inp.battery_cells_S}S {_bp['pack_voltage_V']:.0f}V · "
            f"{_bp['capacity_Ah']:.1f}Ah · 호버 {_bp['hover_current_A']:.0f}A / 피크 {_bp['peak_current_A']:.0f}A · "
            f"**필요 ≥{_bp['req_C_peak']:.0f}C** (가정 {_bp['available_C']:.0f}C {'✅' if _bp['ok'] else '⚠️ 더 높은 C 필요'}) &nbsp;|&nbsp; "
            f"🔄 **전이**: 완료속도 **{_tr['v_stall_ms']:.1f} m/s** · 추력여유 {_tr['min_thrust_margin']:.1f} · "
            f"전력여유 {_tr['min_power_margin']:.1f} {'✅ 코리도 성립' if _tr['corridor_exists'] else '⚠️ 코리도 없음'}")
        if not allok:
            if not _lay0.balance_ok:
                st.warning("⚠️ 무게 균형: 배터리를 동체 안에서 목표 CG까지 못 옮깁니다 → 적재/꼬리암 조정.")
            if _sf < 1.5:
                st.warning("⚠️ 구조: 안전율<1.5 → 스파 두께/재료 강화 필요.")
            if not _tw["ok"]:
                st.warning("⚠️ 호버: 디스크로딩 과대 → 로터 크게 하거나 중량 감소 필요.")
            if not _fc["battery_power_ok"]:
                st.warning(f"⚠️ 배터리 전류: 이륙 피크에 ≥{_bp['req_C_peak']:.0f}C 필요한데 팩이 {_bp['available_C']:.0f}C "
                           "→ 더 높은 C-rating 팩, 셀수(S)↑, 또는 용량↑ 필요.")
            if not _fc["transition_ok"]:
                st.warning("⚠️ 전이: 호버↔순항 코리도 없음 → 로터 추력/전력 여유↑ 또는 날개 CLmax↑(면적↑) 필요.")
        st.caption("아래에서 상세 성능·형상·도면을 보고, 맨 아래에서 STEP·프린팅 STL·ArduPilot을 받으세요.")
        st.divider()

        st.subheader("📊 최적 설계 성능")
        c = st.columns(5)
        c[0].metric("MTOW", f"{r.mtow_kg:.2f} kg")
        c[1].metric("호버 전력", f"{r.hover_power_W:.0f} W")
        c[2].metric("순항 전력", f"{r.cruise_power_W:.0f} W")
        c[3].metric("순항 L/D", f"{r.cruise_LD:.1f}")
        c[4].metric("배터리", f"{r.battery_kg:.2f} kg")
        c = st.columns(5)
        c[0].metric("천이 전력", f"{r.transition_power_W:.0f} W")
        c[1].metric("상승 전력", f"{r.climb_power_W:.0f} W")
        c[2].caption("천이·상승 세그먼트와 배터리 예비율이 반영된 값입니다. "
                     "순항 L/D는 VLM 저평가 보정(×항력마진) 후.")

        st.subheader("✈️ 최적 날개 형상 / 기체 크기")
        c = st.columns(4)
        c[0].metric("에어포일", d.airfoil)
        c[1].metric("스팬", f"{d.span_m:.2f} m")
        c[2].metric("날개 면적", f"{d.wing_area_m2:.3f} m²")
        c[3].metric("가로세로비", f"{d.aspect_ratio:.1f}")
        c = st.columns(4)
        c[0].metric("테이퍼비", f"{d.taper:.2f}")
        c[1].metric("뒤젖힘", f"{d.sweep_deg:.1f}°")
        c[2].metric("비틀림(워시아웃)", f"{d.twist_deg:.1f}°")
        c[3].metric("로터 반지름", f"{d.rotor_radius_m:.3f} m")

        g = st.columns(2)
        g[0].plotly_chart(planform_figure(d, inp.n_wings), use_container_width=True)
        g[1].plotly_chart(polar_figure(inp, d), use_container_width=True)

        st.subheader("📐 제약 다이어그램 (사이징 출발점)")
        from tiltrotor.sizing import compute_constraint_diagram
        sz = compute_constraint_diagram(d, inp, r)
        gg = st.columns([3, 2])
        gg[0].plotly_chart(sizing_figure(sz), use_container_width=True)
        gg[1].metric("실속 날개하중 한계", f"{sz.ws_stall:.0f} N/m²")
        gg[1].metric("호버 출력하중", f"{sz.pw_hover:.1f} W/N")
        gg[1].metric("설계점 필요출력", f"{sz.installed_power_W:.0f} W")
        gg[1].caption("호버선이 순항·상승보다 위 → **호버가 출력을 결정**(VTOL 특성). "
                      "설계점(★)은 실속한계에서 가장 작은 날개.")

        st.subheader("🔄 전이 코리도 (호버↔순항 — 틸트로터 핵심)")
        _tr = _fc["transition"]
        tg = st.columns([3, 2])
        tg[0].plotly_chart(transition_figure(_tr), use_container_width=True)
        tg[1].metric("전이 완료 속도", f"{_tr['v_stall_ms']:.1f} m/s")
        tg[1].metric("최소 추력 여유", f"{_tr['min_thrust_margin']:.2f}")
        tg[1].metric("최소 전력 여유", f"{_tr['min_power_margin']:.2f}")
        tg[1].caption("파란선 = **나셀 틸트각 스케줄**(ArduPilot Q_TILT에 사용). "
                      "각 속도서 날개가 못 든 무게를 로터가 채움 → 틸트각이 나옴. "
                      "빨간선(필요/최대추력)이 1 아래면 코리도 성립.")

        st.subheader("🛩️ 3D 형상 미리보기 (실제 솔리드 — 로터·꼬리 포함)")
        if st.button("3D 형상 생성 (불투명 솔리드, ~3초)", use_container_width=True):
            with st.spinner("솔리드 조립 중..."):
                comp = solid.build_solid(d, inp, r)
                st.session_state["solidtris"] = export._stl_triangles(solid.export_stl_bytes(comp))
        if "solidtris" in st.session_state:
            st.plotly_chart(solid_figure(st.session_state["solidtris"]),
                            use_container_width=True)
            st.caption("실제 출력될 형상 그대로(불투명). 하중 색칠 없이 **형상만** 깔끔하게 — "
                       "쿼드 로터(호버 자세)·동체·날개·미익·연결 붐이 하나의 정합된 기체.")

        st.subheader("🌊 전기체 풀 메쉬 (VLM 압력/하중 분포 — CFD 아님)")
        if st.button("풀 메쉬 해석 실행 (VLM 하중, ~3초)", use_container_width=True):
            with st.spinner("전기체를 패널로 나눠 포텐셜류 방정식 푸는 중..."):
                st.session_state["vlmmesh"] = panelviz.compute_vlm_mesh(d, inp)
                comp = solid.build_solid(d, inp, r)
                st.session_state["bodytris"] = export._stl_triangles(solid.export_stl_bytes(comp))
        if "vlmmesh" in st.session_state:
            show_body = st.checkbox("동체 형상 겹쳐 보기 (반투명)", value=False,
                                    help="공력 하중만 깔끔히 보려면 끄세요. 형상은 위 '3D 형상' 뷰가 선명합니다.")
            st.plotly_chart(vlm_mesh_figure(st.session_state["vlmmesh"],
                                            st.session_state.get("bodytris") if show_body else None),
                            use_container_width=True)
            st.caption("색칠 = 날개/꼬리 **국부하중**(VLM): 빨강=고하중, 파랑=저하중. 양력면만 계산. "
                       "**공식(포텐셜류) 기반, CFD 아님.** 점성·박리·후류는 못 봄(그건 CFD). "
                       "형상 겹침은 얇은 패널면과 두꺼운 솔리드라 어긋나 보이는 게 정상 → 기본 끔.")

        st.subheader("🛩️ 기체 배치 (패키징·CG 규칙)")
        lay = compute_layout(d, inp, r)
        c = st.columns(4)
        c[0].metric("전체 길이", f"{lay.total_length_mm:.0f} mm")
        c[1].metric("붐 길이", f"{lay.boom_len_mm:.0f} mm")
        c[2].metric("로터 전후 간격", f"{lay.rotor_long_sep_mm:.0f} mm")
        c[3].metric("로터 좌우 간격", f"{lay.rotor_lat_sep_mm:.0f} mm")
        c = st.columns(4)
        c[0].metric("동체 길이", f"{lay.fus_len_mm:.0f} mm")
        c[1].metric("동체 폭", f"{lay.fus_width_mm:.0f} mm")
        c[2].metric("동체 높이", f"{lay.fus_height_mm:.0f} mm")
        c[3].metric("CG 위치", f"날개 LE +{lay.x_cg_mm:.0f} mm")

        if lay.tail is not None:
            t = lay.tail
            c = st.columns(4)
            c[0].metric("정적여유 (안정성)", f"{r.static_margin*100:.1f}% MAC")
            c[1].metric("수평미익", f"{t.b_h_mm:.0f}×{t.c_h_mm:.0f} mm")
            c[2].metric("수직미익", f"{t.b_v_mm:.0f}×{t.c_v_mm:.0f} mm")
            c[3].metric("꼬리 모멘트암", f"{t.arm_mm:.0f} mm")
        else:
            st.info("탠덤(2날개) 구성: 뒷날개가 안정판 역할 → 별도 꼬리 없음. "
                    "단엽에서 꼬리 안정성을 보려면 날개 개수를 1로 두세요.")
        st.markdown("**⚖️ 무게·균형 (Weight & Balance)**")
        c = st.columns(3)
        c[0].metric("실제 CG (부품질량 기준)", f"날개 LE +{lay.cg_actual_mm:.0f} mm")
        c[1].metric("필요 배터리 위치", f"+{lay.battery_x_mm:.0f} mm")
        c[2].metric("실제 정적여유", f"{lay.static_margin_actual*100:.1f}% MAC")
        if not lay.balance_ok:
            st.warning("⚠️ 균형 문제: 배터리를 동체 안에서 목표 CG까지 못 옮깁니다 "
                       "(적재↑/꼬리암 조정 필요). 현재 CG가 전방으로 치우쳐 과안정.")
        else:
            st.success("✅ 배터리 배치로 목표 CG 트림 가능 (균형 OK).")

        from tiltrotor.propulsion import rotor_acoustics
        ac = rotor_acoustics(d, inp)
        st.markdown("**🔊 음향 신호 (군사 저피탐)**")
        c = st.columns(4)
        c[0].metric("팁 마하수", f"{ac['M_tip']:.2f}", ac["level"], delta_color="off")
        c[1].metric("로터 RPM", f"{ac['rpm']:.0f}")
        c[2].metric("블레이드 통과주파수", f"{ac['bpf_hz']:.0f} Hz")
        c[3].metric("블레이드 수", f"{inp.rotor_blades}")
        st.caption("팁 마하수가 로터 소음을 지배합니다. <0.5면 저소음(군사 유리). "
                   "PDF 2번째 시트에 로터·붐·동체·꼬리 위치가 상면도로 출력됩니다.")

        st.subheader("📐 Fusion용 내보내기")
        st.caption("PDF의 Cr·Ct 치수로 에어포일 .dat를 스케일→로프트하면 3D 외형 완성. "
                   "필렛·스파·마운트는 Fusion에서 추가하세요.")
        def _safe(fn, *a, **k):
            try:
                return fn(*a, **k)
            except Exception as e:  # never crash the whole app on a drawing hiccup
                st.warning(f"생성 실패: {e}")
                return None

        dim_pdf = _safe(export.build_pdf, d, inp, r, date_str=str(date.today()))
        part_pdf = _safe(partdrawings.build_part_drawings_pdf, d, inp, r, date_str=str(date.today()))
        dl = st.columns(2)
        if dim_pdf:
            dl[0].download_button("📄 치수 PDF 다운로드", dim_pdf,
                                  file_name="tiltrotor_design.pdf", mime="application/pdf",
                                  use_container_width=True)
        dl[1].download_button(f"✈️ 에어포일 {d.airfoil}.dat", export.airfoil_dat(d),
                              file_name=f"{d.airfoil}.dat", mime="text/plain",
                              use_container_width=True)
        if part_pdf:
            st.download_button("📐 부품 제작도면 (검정 선도 4시트: 날개·붐·동체·꼬리)", part_pdf,
                               file_name="part_drawings.pdf", mime="application/pdf",
                               use_container_width=True)
        root_c = export.geometry_dims(d, inp)["wings"][0]["root_chord_mm"]
        st.caption(f"💡 CAD 참고 — 권장 윙루트 필렛 반경 R ≈ {0.08*root_c:.0f} mm "
                   f"(루트시위 8% 경험칙, **공력 최적값 아님** · Fusion에서 조정). "
                   f"필렛 공력 최적화는 3D RANS(CFD) 영역이라 본 도구로는 불가.")

        st.subheader("🔬 고충실도 재검증 (실제 XFOIL + AVL)")
        if not verify.binaries_available():
            st.warning("bin/xfoil.exe, bin/avl.exe 가 없습니다. "
                       "`python tools/download_solvers.py` 실행 후 이용하세요.")
        elif st.button("XFOIL + AVL 로 재검증 실행 (조종효과 포함, ~8초)", use_container_width=True):
            with st.spinner("실제 XFOIL(2D 점성) + AVL(3D VLM, 조종면 편향) 구동 중..."):
                st.session_state["verify"] = verify.verify(d, inp, r)
                st.session_state["control_eff"] = verify.control_effectiveness(d, inp, r)
        if st.session_state.get("verify", {}).get("available"):
            v = st.session_state["verify"]
            import pandas as pd
            rows = [
                ["순항 CL (트림)", f"{v['fast']['cruise_CL']:.3f}", "—", "무게 트림"],
                ["프로파일 CD (2D)", "NeuralFoil 내재", f"{v['xfoil']['CD_at_cruiseCL']:.5f}",
                 f"XFOIL, Re={v['xfoil']['Re']:.0f}"],
                ["유도 CD (3D)", "AeroBuildup 내재", f"{v['avl']['CD_ind_at_cruiseCL']:.5f}", "AVL VLM"],
                ["정적여유 (SM)", f"{v['fast']['static_margin']*100:.1f}%",
                 f"{v['avl']['static_margin']*100:.1f}%", "AVL 실제 중립점 Xnp"],
            ]
            st.table(pd.DataFrame(rows, columns=["항목", "빠른 추정(최적화)", "고충실도", "비고"]))
            st.caption("※ XFOIL은 2D 점성, AVL은 3D 비점성입니다 — 둘 다 필렛/접합부는 못 봅니다(그건 RANS).")

            sb = v.get("stability")
            if sb:
                st.markdown("**동적 안정성 (AVL 안정미분)**")
                ok = lambda b: "✅ 안정" if b else "⚠️ 불안정"
                srows = [
                    ["피치 (세로)", f"Cma={sb['Cma']:.3f}, Cmq={sb['Cmq']:.2f}", ok(sb["pitch_stable"])],
                    ["요 (방향)", f"Cnb={sb['Cnb']:.4f}, Cnr={sb['Cnr']:.4f}", ok(sb["yaw_stable"])],
                    ["롤 (가로/상반각)", f"Clb={sb['Clb']:.4f}, Clp={sb['Clp']:.3f}", ok(sb["roll_stable"])],
                    ["나선 (spiral)", "Clb·Cnr − Clr·Cnb", ok(sb["spiral_stable"])],
                    ["장주기 감쇠 ζ", f"{sb['phugoid_zeta']:.3f}", "(0.04~0.1 전형적)"],
                ]
                st.table(pd.DataFrame(srows, columns=["모드", "안정미분", "판정"]))
                st.caption("나선 불안정은 흔하며 FC가 잡아줍니다. 장주기(phugoid)는 원래 약하게 감쇠됩니다.")

            ce = st.session_state.get("control_eff")
            if ce and ce.get("available"):
                st.markdown("**조종면 효과 (AVL 편향 해석)**")
                ok = lambda b: "✅ 유효" if b else "⚠️ 부족"
                crows = [
                    ["엘리베이터 (피치)", f"Cm_δe={ce['Cm_de']:.4f}/deg", ok(ce["elevator_ok"])],
                    ["러더 (요)", f"Cn_δr={ce['Cn_dr']:.5f}/deg", ok(ce["rudder_ok"])],
                ]
                st.table(pd.DataFrame(crows, columns=["조종면", "조종미분(AVL 실측)", "판정"]))
                if "elevator_trim_deg" in ce:
                    tk = "✅ 트림 가능" if ce["trim_ok"] else "⚠️ 트림각 과대"
                    st.markdown(f"**순항 트림**: 받음각 {ce['alpha_cruise_deg']:.1f}° 에서 "
                                f"엘리베이터 **{ce['elevator_trim_deg']:.1f}°** 로 기수 수평 유지 — {tk}")
                st.caption("조종면 10° 편향으로 AVL 모멘트변화 측정(조종효과) + 순항 Cm=0 만드는 트림각 계산.")

        st.subheader("🪶 6-DOF 비행 동역학 (순항 모드 — 실제로 어떻게 나는가)")
        if st.button("비행 모드 해석 (관성추정 + AVL 안정미분, ~8초)", use_container_width=True):
            with st.spinner("관성텐서 추정 + AVL로 종/횡 동역학 모드 계산 중..."):
                from tiltrotor.flightdynamics import flight_modes
                st.session_state["modes"] = flight_modes(d, inp, r)
        if "modes" in st.session_state:
            md = st.session_state["modes"]
            if not md.get("available"):
                st.info("XFOIL/AVL 바이너리가 없어 모드 해석을 건너뜁니다.")
            else:
                def _v(mo, stable_key="stable"):
                    return "✅ 안정" if mo.get(stable_key) else "⚠️ 불안정"
                sp, ph, dr = md["short_period"], md["phugoid"], md["dutch_roll"]
                rows = [
                    ["단주기(pitch 빠른)", f"{sp['omega_rad_s']:.1f} rad/s", f"{sp['zeta']:.2f}", _v(sp)],
                    ["푸고이드(속도/고도 느린)", f"{ph['omega_rad_s']:.2f} rad/s", f"{ph['zeta']:.3f}", _v(ph)],
                    ["더치롤(요-롤)", f"{dr['omega_rad_s']:.1f} rad/s", f"{dr['zeta']:.2f}", _v(dr)],
                    ["롤 수렴", f"τ={md['roll']['tau_s']:.2f}s", "—", _v(md["roll"])],
                    ["스파이럴", f"τ={md['spiral']['tau_s']:.0f}s", "—", _v(md["spiral"])],
                ]
                st.table(pd.DataFrame(rows, columns=["모드", "주파수", "감쇠비 ζ", "판정"]))
                I = md["inertia"]
                st.markdown(f"관성 Ixx={I['Ixx']:.2f}·Iyy={I['Iyy']:.2f}·Izz={I['Izz']:.2f} kg·m² · "
                            f"**동적 비행: {'✅ 가능' if md['flyable'] else '⚠️ 확인'}**")
                st.caption("정적안정 너머 '어떻게 나느냐'. 실제 AVL 미분+추정 관성으로 표준 모드근사"
                           "(Nelson/Etkin). 스파이럴은 완만 불안정도 통상 허용. 순항모드 한정(전이 별도).")

        st.subheader("🎯 Adjoint 날개 정밀화 (자동미분 = CFD 최적화의 그 기법)")
        if st.button("Adjoint 최적화 실행 (정확한 그래디언트, ~1초)", use_container_width=True):
            from tiltrotor.optimize_adjoint import adjoint_wing_optimize
            st.session_state["adj"] = adjoint_wing_optimize(d, inp, r)
        if "adj" in st.session_state:
            a = st.session_state["adj"]
            cc = st.columns(3)
            cc[0].metric("가로세로비 AR", f"{a['AR_opt']:.1f}", f"{a['AR_opt']-a['AR_baseline']:+.1f}")
            cc[1].metric("테이퍼", f"{a['taper_opt']:.2f}", f"{a['taper_opt']-a['taper_baseline']:+.2f}")
            cc[2].metric("순항항력", f"{a['drag_opt_N']:.2f} N", f"-{a['drag_reduction_pct']:.1f}%")
            st.caption(f"**{a['iterations']}회 반복**만에 수렴 — {a['method']}. "
                       "테이퍼 0.35≈타원하중 정설, AR은 순항항력만 보면 상한(전체최적기는 호버·구조까지 균형). "
                       "이게 CFD 형상최적화(SU2/OpenFOAM adjoint)를 며칠로 줄이는 바로 그 기법입니다.")

        st.subheader("📦 풀 설계도 (3D 솔리드 + 구조 + BOM)")
        s = compute_structures(d, inp, r)
        c = st.columns(4)
        c[0].metric("안전율 (3.5G)", f"{s.safety_factor:.2f}",
                    "OK" if s.safety_factor >= 1.5 else "부족", delta_color="off")
        c[1].metric("루트 굽힘응력", f"{s.root_bending_stress_MPa:.1f} MPa")
        c[2].metric("팁 처짐 (3.5G)", f"{s.tip_deflection_mm:.0f} mm")
        c[3].metric("스파 박스 h×w", f"{s.spar_height_mm:.0f}×{s.spar_width_mm:.0f} mm")
        c = st.columns(4)
        c[0].metric("비틀림 응력", f"{s.torsion_stress_MPa:.2f} MPa")
        c[1].metric("비틀림 각(팁)", f"{s.twist_angle_deg:.2f}°")
        c[2].caption("굽힘·비틀림 모두 반영. 보통 굽힘이 지배적이고 비틀림은 작습니다.")

        with st.expander("BOM (부품표) 보기"):
            brows = bom.compute_bom(d, inp, r)
            df = pd.DataFrame(
                [[x.category, x.item, x.qty, round(x.unit_mass_g), round(x.total_mass_g), x.spec]
                 for x in brows],
                columns=["구분", "품목", "수량", "단중(g)", "합계(g)", "규격/비고"])
            st.dataframe(df, use_container_width=True, hide_index=True)
            st.caption(f"BOM 합계 ≈ {bom.bom_total_g(brows):.0f} g  (MTOW 추정 {r.mtow_kg*1000:.0f} g)")

        fuse_solid = st.checkbox("단일 워터타이트 솔리드로 융합 (완성된 메쉬, +~30초)",
                                 value=False,
                                 help="부품을 하나의 물샐틈없는 솔리드로 합침. 끄면 연결된 멀티바디(빠름).")
        if st.button("🏗️ 풀 설계도 생성 (3D 솔리드 → STEP/STL + 4시트 PDF)",
                     use_container_width=True):
            with st.spinner("build123d로 3D 솔리드 생성 중..."):
                comp = solid.build_solid(d, inp, r, fuse=fuse_solid)
                st.session_state["step"] = solid.export_step_bytes(comp)
                st.session_state["stl"] = solid.export_stl_bytes(comp)
                st.session_state["fullpdf"] = export.build_full_design_pdf(
                    d, inp, r, st.session_state["stl"], date_str=str(date.today()))
        if "step" in st.session_state:
            dl = st.columns(3)
            dl[0].download_button("📐 STEP (CAD/Fusion)", st.session_state["step"],
                                  "tiltrotor.step", "application/step", use_container_width=True)
            dl[1].download_button("🖨️ STL (프린팅)", st.session_state["stl"],
                                  "tiltrotor.stl", "model/stl", use_container_width=True)
            dl[2].download_button("📚 풀 설계도 PDF (4시트)", st.session_state["fullpdf"],
                                  "full_design.pdf", "application/pdf", use_container_width=True)
            st.caption("STEP를 Fusion에서 열면 정식 치수 도면·상세설계로 이어집니다. "
                       "필렛은 규칙 반경(기하학적)만 반영 — 공력 최적은 CFD 영역.")

        st.subheader("🖨️ 바로 프린팅 (부품별 워터타이트 STL)")
        st.caption(f"부품별 단일 솔리드 STL. 베드({bed_mm:.0f}mm) 넘는 부품은 자동 분할 → 접합. "
                   "모터/프롭/전자부품은 구매품(미포함).")
        fit = printing.print_fit_report(d, inp, r, bed_mm)
        fitdf = pd.DataFrame([[x["part"], f"{x['L']:.0f}×{x['W']:.0f}×{x['H']:.0f}",
                               "예" if x["fits"] else f"분할 {x['segments']}개"] for x in fit],
                             columns=["부품", "크기(mm)", "베드에 맞음"])
        st.dataframe(fitdf, use_container_width=True, hide_index=True)
        if st.button("🖨️ 프린팅용 부품 STL 묶음(ZIP) 생성 (~10초)", use_container_width=True):
            with st.spinner("부품별 워터타이트 STL 분할·생성 중..."):
                st.session_state["printzip"] = printing.export_parts_zip(d, inp, r, bed_mm)
        if "printzip" in st.session_state:
            st.download_button("⬇️ 프린팅 STL 묶음 다운로드 (.zip)", st.session_state["printzip"],
                               "tiltrotor_print_parts.zip", "application/zip",
                               use_container_width=True)

        st.subheader("🛩️ 실기 연결 — ArduPilot 파라미터")
        from tiltrotor.ardupilot import build_param_file
        st.download_button("⚙️ ArduPilot .param 다운로드 (스타터)",
                           build_param_file(d, inp, r), "tiltrotor.param", "text/plain",
                           use_container_width=True)
        st.caption("Mission Planner에 불러올 시작용 파라미터(속도·프레임·틸트·배터리). "
                   "**비행 중 튜닝 필수** — 완성된 튠 아님.")

        st.info("**신뢰 지침** (검증 완료): 공력·안정성·상대비교는 신뢰 가능(에어포일 XFOIL 대비 <3%). "
                "무게·전력 절대값은 **보수적(과대) 경향** — 실제 기체 무게를 재서 사이드바 '무게 보정계수'로 "
                "맞추면 정확도↑. 자세한 근거는 docs/VALIDATION.md.")

        with st.expander("에어포일별 최적화 점수 (낮을수록 좋음)"):
            for af, score in best.history:
                st.write(f"- **{af}**: {score:.4f}" + ("  ⬅ 최적" if af == d.airfoil else ""))
        st.caption("※ 이 값들은 AeroSandbox VLM+NeuralFoil 저충실도 개념설계 추정치입니다. "
                   "최종 후보는 AVL/XFOIL 고정밀 재검증을 권장합니다 (verify 모듈 예정).")
else:
    st.info("← 왼쪽에서 조건을 설정하고 **최적화 실행**을 누르세요.")
