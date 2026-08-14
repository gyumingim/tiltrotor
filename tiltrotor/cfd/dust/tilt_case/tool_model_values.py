"""Corridor / download model values for OUR tiltrotor, for the DUST cross-check.

Run with the repo venv:   .venv/Scripts/python cfd/dust/tilt_case/tool_model_values.py
Reads nothing from DUST; just evaluates the tool's own conversion_corridor and
download_model at our reference geometry so RESULTS.md can compare like-for-like.
"""
import sys, math, warnings
from pathlib import Path
sys.path.insert(0, str((Path(__file__).resolve().parents[3] / "src")))
warnings.filterwarnings("ignore")
from tiltrotor.config import DesignVars, DesignInputs
from tiltrotor import mission, propulsion, download_model, conversion_corridor

# OUR vehicle (task reference design)
span, taper, Cr = 2.0, 0.7, 0.26
Ct = Cr * taper
area = span * (Cr + Ct) / 2.0
AR = span ** 2 / area
dv = DesignVars(span_m=span, aspect_ratio=AR, taper=taper, sweep_deg=0.0,
                twist_deg=0.0, rotor_radius_m=0.28, airfoil="naca4412")
inp = DesignInputs()   # quad, cruise 20 m/s, sea level (defaults)

print(f"geometry: span={span} area={area:.4f} AR={AR:.3f} meanchord={dv.mean_chord_m:.4f} R=0.28")

dl = download_model.hover_download(dv, inp)
print(f"[download quad layout] D/T={dl['download_fraction']:.4f} "
      f"(direct {dl['download_direct']:.4f} + fountain {dl['download_fountain']:.4f}), "
      f"immersed_frac={dl['immersed_fraction']:.4f}")

# single rotor at the DUST hub location (-0.36, +0.35); NOTE the custom-rotors path
# returns s_wing=0 (limitation) so this projection number is unreliable -> reported n/a
s_ov, s_w, s_disk, s_f, s_b = propulsion._wing_wake_overlap(
    dv, inp, rotors=[(-0.36, 0.35)], fountain_band=0.20)
print(f"[download single-rotor projection] s_overlap={s_ov:.5f} s_wing={s_w:.5f} "
      f"-> D/T={download_model.CD_PLATE_CLEAN * s_ov / s_disk:.4f}  (s_wing=0 => unreliable)")

res = mission.evaluate(dv, inp)
cc = conversion_corridor.conversion_corridor(dv, inp, res, tilts_deg=[0.0, 45.0, 90.0])
CLmax, k = cc['CLmax'], cc['clmax_knockdown_90deg']
print(f"[corridor] CLmax={CLmax:.3f} k_clmax={k:.4f} f_immersed={cc['wing_immersed_fraction']:.4f}")
for tilt in (0.0, 45.0, 90.0):
    b = math.radians(tilt)
    print(f"  nacelle tilt {tilt:4.0f} deg: CLmax_eff={CLmax*(1-k*math.sin(b)):.3f}  "
          f"lift-retention(1-k*sin b)={1-k*math.sin(b):.4f}  "
          f"wing lift share(1-sin b)={1-math.sin(b):.3f}")
