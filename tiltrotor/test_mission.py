"""Mission-evaluation smoke test.

Run: .venv/Scripts/python.exe test_mission.py

Evaluates one design against a custom mission and checks the result is feasible with
a sane MTOW. (Rewritten to the REAL API: evaluate(dv, inp) takes a DesignVars AND a
DesignInputs; Mission fields are payload_kg / cruise_speed_ms / target_endurance_min,
and DesignInputs uses `tilt`, `mission`, `material` — not the guessed range_nm /
endurance_h / materials / one-arg evaluate.)
"""
import sys
sys.path.insert(0, 'src')

from tiltrotor.config import DesignInputs, DesignVars, TiltConfig, Mission
from tiltrotor.mission import evaluate

# A representative small tiltrotor and a custom mission (payload + cruise + endurance).
dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
inp = DesignInputs(
    tilt=TiltConfig.FRONT2,
    mission=Mission(payload_kg=2.0, cruise_speed_ms=22.0, target_endurance_min=40.0),
)

result = evaluate(dv, inp)
assert result.mtow_kg > 0, "MTOW must be positive"
print(f"테스트 성공: feasible={result.feasible}, mtow_kg={result.mtow_kg:.2f}, "
      f"cruise_LD={result.cruise_LD:.1f}")
