"""Nonlinear 6-DOF flight simulation via JSBSim — the time-domain flight model.

flightdynamics.py gives LINEARISED modes (short-period, phugoid...) from stability
derivatives. This builds a full nonlinear 6-DOF aircraft in JSBSim (NASA-heritage
open-source FDM), trims it at cruise, hits it with a pitch disturbance, and reads
the ACTUAL time response — then extracts the short-period frequency and damping from
the decaying oscillation. Cross-checking the two (linear vs nonlinear 6-DOF) is the
flight-dynamics fidelity step: the same modes should fall out of a real time-marched
rigid-body simulation.

The aircraft XML is generated from the design (geometry + inertia_tensor + an
analytical aero derivative set: CLalpha from AR, Cmalpha from the static margin,
plus pitch damping). Pure Python via the `jsbsim` wheel.
"""
from __future__ import annotations

import math
import tempfile
from pathlib import Path

import numpy as np

FT = 3.280839895        # m -> ft
FT2 = FT * FT
KG2SLUG = 0.06852177


def _derivatives(dv, inp, res):
    """Analytical longitudinal derivatives for the JSBSim aero model.

    Cma comes from the static margin (standard). Cmq and Cmde are the horizontal-
    tail contributions computed from the tool's OWN sized tail geometry via the
    tail volume coefficient V_H and arm l_t — pitch damping and elevator power are
    tail-volume quantities, NOT functions of the wing lift slope. These are the
    textbook tail-volume forms (Nelson, *Flight Stability & Automatic Control*,
    2nd ed., eqs. 2.30 & 2.55), consistent with the AVL derivatives that
    flightdynamics / control_design use elsewhere. (Previously Cmq and Cmde were
    a fitted `-2*CLa*(0.5+2*sm)` correlation and a hand-set -0.5 — both removed.)
    """
    from .layout import compute_tail
    AR = dv.aspect_ratio
    CLa = 2 * math.pi * AR / (2 + math.sqrt(4 + AR * AR))     # 3-D wing lift slope (per rad)
    CL0 = 0.25                                                # cambered-section zero-alpha lift
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    k = 1.0 / (math.pi * 0.8 * AR)                            # induced-drag factor
    CD0 = max(cruise_CD - k * res.cruise_CL ** 2, 0.01)
    sm = max(res.static_margin, 0.05)
    Cma = -CLa * sm                                           # pitch stiffness from static margin

    # Horizontal-tail pitch damping & elevator power from the sized tail geometry.
    tail = compute_tail(dv, sm)
    ETA_T = 0.9                                               # tail dynamic-pressure ratio q_t/q
    cbar = dv.mean_chord_m
    l_t = tail.arm_mm / 1000.0                                # wing-AC -> tail-AC arm (m)
    AR_h = (tail.b_h_mm / 1000.0) ** 2 / tail.S_h_m2 if tail.S_h_m2 > 0 else 4.0
    a_t = 2 * math.pi * AR_h / (2 + math.sqrt(4 + AR_h * AR_h))   # tail 3-D lift slope (per rad)
    de_da = 2.0 * CLa / (math.pi * AR)                        # downwash gradient d(eps)/d(alpha)
    # Combined pitch damping Cmq* = Cmq + Cm_alphadot (Nelson eq. 2.55 & 2.63): in the
    # decaying short period q ~ alphadot, so the reduced 6-DOF model carries both tail
    # damping contributions in one derivative. The q term is -2 eta a_t V_H (l_t/cbar);
    # the downwash-lag alphadot term multiplies it by (1 + d eps/d alpha).
    Cmq = -2.0 * ETA_T * a_t * tail.V_H * (l_t / cbar) * (1.0 + de_da)
    TAU_E = 0.5                                               # elevator effectiveness, ce/c~0.3 (Nelson fig. 2.21)
    DELTA_E_MAX = math.radians(25.0)                          # full elevator-cmd-norm <-> 25 deg deflection
    Cmde = -ETA_T * a_t * tail.V_H * TAU_E * DELTA_E_MAX      # per unit cmd-norm
    return {"CLa": CLa, "CL0": CL0, "CD0": CD0, "k": k, "Cma": Cma, "Cmq": Cmq, "Cmde": Cmde}


def _aircraft_xml(dv, inp, res, der) -> str:
    from .flightdynamics import inertia_tensor
    from .layout import compute_layout
    lay = compute_layout(dv, inp, res)
    It = inertia_tensor(dv, inp, res, lay)
    S, b, c = dv.wing_area_m2, dv.span_m, dv.mean_chord_m
    W = res.mtow_kg
    return f"""<?xml version="1.0"?>
<fdm_config name="tiltrotor" version="2.0" release="ALPHA">
 <metrics>
  <wingarea unit="M2">{S:.4f}</wingarea>
  <wingspan unit="M">{b:.4f}</wingspan>
  <chord unit="M">{c:.4f}</chord>
  <location name="AERORP" unit="M"><x>0</x><y>0</y><z>0</z></location>
  <location name="EYEPOINT" unit="M"><x>0</x><y>0</y><z>0</z></location>
  <location name="VRP" unit="M"><x>0</x><y>0</y><z>0</z></location>
 </metrics>
 <mass_balance>
  <ixx unit="KG*M2">{It['Ixx']:.4f}</ixx>
  <iyy unit="KG*M2">{It['Iyy']:.4f}</iyy>
  <izz unit="KG*M2">{It['Izz']:.4f}</izz>
  <emptywt unit="KG">{W:.3f}</emptywt>
  <location name="CG" unit="M"><x>0</x><y>0</y><z>0</z></location>
 </mass_balance>
 <ground_reactions/>
 <propulsion/>
 <aerodynamics>
  <axis name="LIFT">
   <function name="aero/coefficient/CL0"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><value>{der['CL0']:.4f}</value></product></function>
   <function name="aero/coefficient/CLalpha"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>aero/alpha-rad</property><value>{der['CLa']:.4f}</value></product></function>
  </axis>
  <axis name="DRAG">
   <function name="aero/coefficient/CD0"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><value>{der['CD0']:.4f}</value></product></function>
   <function name="aero/coefficient/CDi"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><value>{der['k']:.4f}</value><property>aero/cl-squared</property></product></function>
  </axis>
  <axis name="PITCH">
   <function name="aero/coefficient/Cmalpha"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>aero/alpha-rad</property><value>{der['Cma']:.4f}</value></product></function>
   <function name="aero/coefficient/Cmq"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>aero/ci2vel</property><property>velocities/q-aero-rad_sec</property><value>{der['Cmq']:.4f}</value></product></function>
   <function name="aero/coefficient/Cmde"><product>
    <property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>fcs/elevator-cmd-norm</property><value>{der['Cmde']:.4f}</value></product></function>
  </axis>
 </aerodynamics>
</fdm_config>
"""


def simulate_flight(dv, inp, res, dt: float = 1 / 120, t_max: float = 6.0) -> dict:
    import jsbsim
    der = _derivatives(dv, inp, res)
    root = Path(tempfile.mkdtemp(prefix="jsb_"))
    acdir = root / "aircraft" / "tiltrotor"
    acdir.mkdir(parents=True)
    (acdir / "tiltrotor.xml").write_text(_aircraft_xml(dv, inp, res, der), encoding="utf-8")

    fdm = jsbsim.FGFDMExec(str(root))
    fdm.set_debug_level(0)
    fdm.load_model("tiltrotor")
    V = inp.mission.cruise_speed_ms
    fdm["ic/h-sl-ft"] = inp.mission.altitude_m * FT
    fdm["ic/vt-fps"] = V * FT
    fdm["ic/gamma-deg"] = 0.0
    fdm["ic/alpha-deg"] = 5.0          # pitch disturbance to excite the short period
    fdm["ic/theta-deg"] = 5.0
    fdm.run_ic()
    fdm.set_dt(dt)

    ts, alpha, q = [], [], []
    n = int(t_max / dt)
    for _ in range(n):
        if not fdm.run():
            break
        ts.append(fdm.get_sim_time())
        alpha.append(fdm["aero/alpha-deg"])
        q.append(fdm["velocities/q-rad_sec"])

    a = np.array(alpha)
    t = np.array(ts)
    omega_sp, zeta_sp = _extract_mode(t, a)
    return {
        "derivatives": der,
        "t": t.tolist(), "alpha_deg": a.tolist(),
        "short_period_omega_rad_s": omega_sp, "short_period_zeta": zeta_sp,
        "n_steps": len(ts),
        "settled": bool(len(a) and abs(a[-1] - a.mean()) < 0.5),
    }


def _extract_mode(t, y):
    """Short-period omega & zeta from the decaying oscillation (peaks + log-decrement)."""
    if len(y) < 20:
        return 0.0, 0.0
    yc = y - y[len(y) // 2:].mean()                  # remove settled value
    # peaks: local maxima
    peaks = [i for i in range(1, len(yc) - 1) if yc[i] > yc[i - 1] and yc[i] > yc[i + 1] and yc[i] > 0]
    if len(peaks) < 2:
        return 0.0, 0.0
    periods = np.diff(t[peaks])
    T = float(np.median(periods)) if len(periods) else 0.0
    omega_d = 2 * math.pi / T if T > 0 else 0.0      # damped frequency
    # log decrement from successive peak amplitudes
    amps = yc[peaks]
    if len(amps) >= 2 and amps[0] > 0 and amps[1] > 0:
        delta = math.log(amps[0] / amps[1])
        zeta = delta / math.sqrt(4 * math.pi ** 2 + delta ** 2)
    else:
        zeta = 0.0
    omega_n = omega_d / math.sqrt(1 - zeta ** 2) if zeta < 1 else omega_d
    return float(omega_n), float(max(0.0, min(zeta, 1.0)))


def _gust_run(dv, inp, res, severity, with_fcs, dt, t_max):
    """One time-march at a given turbulence severity; returns (t, pitch_deg, nz) arrays.
    theta_ref is the initial attitude; the elevator holds its initial value when the FCS
    is off, or adds a pitch-attitude-hold correction when on."""
    import jsbsim
    der = _derivatives(dv, inp, res)
    root = Path(tempfile.mkdtemp(prefix="jsbg_"))
    acdir = root / "aircraft" / "tiltrotor"
    acdir.mkdir(parents=True)
    (acdir / "tiltrotor.xml").write_text(_aircraft_xml(dv, inp, res, der), encoding="utf-8")
    fdm = jsbsim.FGFDMExec(str(root))
    fdm.set_debug_level(0)
    fdm.load_model("tiltrotor")
    V = inp.mission.cruise_speed_ms
    fdm["ic/h-sl-ft"] = inp.mission.altitude_m * FT
    fdm["ic/vt-fps"] = V * FT
    fdm["ic/gamma-deg"] = 0.0
    fdm["ic/alpha-deg"] = 2.0
    fdm["ic/theta-deg"] = 2.0
    fdm.run_ic()
    fdm.set_dt(dt)
    fdm["atmosphere/turb-type"] = 3                    # ttMilspec = Dryden spectrum
    fdm["atmosphere/turbulence/milspec/severity"] = float(severity)          # 0(none)..7
    fdm["atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps"] = 12.0
    theta_ref = fdm["attitude/theta-deg"]
    elev0 = fdm["fcs/elevator-cmd-norm"]
    Kp, Kd = 0.10, 0.4                                 # cmd-norm per deg, per rad/s
    ts, pit, nz = [], [], []
    for _ in range(int(t_max / dt)):
        if with_fcs:                                   # Cmde<0 -> +cmd = nose-down = stabilizing
            cmd = elev0 + Kp * (fdm["attitude/theta-deg"] - theta_ref) + Kd * fdm["velocities/q-rad_sec"]
        else:
            cmd = elev0
        fdm["fcs/elevator-cmd-norm"] = max(-1.0, min(1.0, cmd))
        if not fdm.run():
            break
        ts.append(fdm.get_sim_time())
        pit.append(fdm["attitude/theta-deg"] - theta_ref)
        nz.append(fdm["forces/load-factor"])
    return np.array(ts), np.array(pit), np.array(nz)


def simulate_gust_response(dv, inp, res, severity: int = 4, with_fcs: bool = True,
                           dt: float = 1 / 120, t_max: float = 25.0) -> dict:
    """Response to Dryden (MIL-spec) atmospheric turbulence, with an optional
    pitch-attitude-hold autopilot. The model has no thrust, so an untrimmed run DRIFTS
    (decelerating glide) — that drift, not the gust, would otherwise dominate. So the
    turbulence response is ISOLATED by subtracting the identical no-turbulence run
    (same config): the deterministic drift cancels, leaving the gust-induced excursion.
    Engaging the FCS should reduce that isolated response — the value of the FCS."""
    _, pit_turb, nz_turb = _gust_run(dv, inp, res, severity, with_fcs, dt, t_max)
    _, pit_ref, nz_ref = _gust_run(dv, inp, res, 0, with_fcs, dt, t_max)     # no-turbulence drift
    m = min(len(pit_turb), len(pit_ref))
    d_pitch = pit_turb[:m] - pit_ref[:m]              # turbulence-isolated pitch excursion
    d_nz = nz_turb[:m] - nz_ref[:m]
    return {
        "severity": severity, "with_fcs": with_fcs, "n_steps": int(m),
        "isolation": "turbulence response = turbulent run minus matched no-turbulence run",
        "rms_load_factor_g": float(np.std(d_nz)) if m else 0.0,
        "peak_load_factor_g": float(np.max(np.abs(d_nz))) if m else 0.0,
        "rms_pitch_deg": float(np.std(d_pitch)) if m else 0.0,
        "peak_pitch_deg": float(np.max(np.abs(d_pitch))) if m else 0.0,
    }
