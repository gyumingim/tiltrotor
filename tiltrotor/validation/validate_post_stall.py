"""Which post-stall model is right AT OUR SCALE? Judged on measured data, not on
which one has the more famous name.

`Section.post_stall` has two branches:
  "flat"     hold Cl at cl_max past stall, add a fixed 0.10 to Cd  (this tool's default)
  "viterna"  Viterna-Corrigan flat-plate extrapolation to 90 deg   (the textbook one)

The flat branch had no citation for a long time and looked like the weak one. It is
not. Run on the same six UIUC static (wind-off) sweeps that anchor the rest of the
blade model, the flat branch is three times more accurate on thrust.

The reason is regime. These propellers run 47-100% of their span stalled in the static
condition, so the post-stall branch is doing the work -- and Viterna is a DEEP-stall
extrapolation designed to reach 90 degrees. Just past cl_max, a low-Reynolds section
with a laminar separation bubble stalls softly and holds lift near cl_max much longer
than flat-plate theory allows, so Viterna sheds lift far too early and under-predicts
thrust. It remains the right shape at genuinely high incidence and a useful pessimistic
bracket, which is why it stays available.

Run: .venv/Scripts/python.exe validation/validate_post_stall.py
"""
import math, sys, dataclasses as dc
from pathlib import Path
_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent / 'src'))
sys.path.insert(0, str(_HERE))
from validate_bemt_static import read_geom, DATA, CT_CONV, CP_CONV
from tiltrotor.prop_forward import SECTION, bemt_hover_nl

def run(section, label):
    ct_e, cp_e, fms = [], [], []
    rows_out = []
    for st in sorted(DATA.glob("*static*")):
        base = "_".join(st.stem.split("_")[:2])
        geom = DATA / f"{base}_geom.txt"
        if not geom.exists():
            continue
        chord, pitch, root = read_geom(geom)
        D = float(base.split("_")[1].split("x")[0]) * 0.0254
        R = D / 2
        rows = []
        for line in st.read_text().splitlines()[1:]:
            p = line.split()
            if len(p) >= 3:
                try: rows.append((float(p[0]), float(p[1]), float(p[2])))
                except ValueError: pass
        if not rows:
            continue
        rpm, ct_m, cp_m = rows[len(rows) // 2]
        omega = rpm * 2 * math.pi / 60
        out = bemt_hover_nl(omega, R, 2, chord, pitch, 1.225,
                            n_stations=40, section=section, root=root)
        ct_p = out["CT"] * CT_CONV
        cp_p = out["CP"] * CP_CONV
        ct_e.append(ct_p / ct_m - 1.0)
        cp_e.append(cp_p / cp_m - 1.0)
        fms.append(out["FM"])
        rows_out.append((base, ct_m, ct_p, cp_m, cp_p, out["FM"],
                         out.get("stalled_fraction")))
    print(f"--- {label} ---")
    print(f"  {'prop':13s} {'CTm':>7s} {'CTp':>7s} {'err':>7s} | "
          f"{'CPm':>7s} {'CPp':>7s} {'err':>7s} | {'FM':>5s} {'stall':>6s}")
    for b, ctm, ctp, cpm, cpp, fm, sf in rows_out:
        print(f"  {b:13s} {ctm:7.4f} {ctp:7.4f} {ctp/ctm-1:+6.1%} | "
              f"{cpm:7.4f} {cpp:7.4f} {cpp/cpm-1:+6.1%} | {fm:5.3f} "
              f"{(sf if sf is not None else float('nan')):6.2f}")
    n = len(ct_e)
    mae_ct = sum(abs(e) for e in ct_e) / n
    mae_cp = sum(abs(e) for e in cp_e) / n
    print(f"  CT: mean {sum(ct_e)/n:+.1%}  MAE {mae_ct:.1%}   |   "
          f"CP: mean {sum(cp_e)/n:+.1%}  MAE {mae_cp:.1%}   |   FM {min(fms):.3f}-{max(fms):.3f}")
    return mae_ct, mae_cp

a = run(SECTION, "flat  (Cl held at cl_max, Cd +0.10)")
print()
b = run(dc.replace(SECTION, post_stall="viterna"), "viterna (Viterna-Corrigan)")
print()
print(f"CT MAE: flat {a[0]:.1%} -> viterna {b[0]:.1%}   ({'BETTER' if b[0]<a[0] else 'WORSE'})")
print(f"CP MAE: flat {a[1]:.1%} -> viterna {b[1]:.1%}   ({'BETTER' if b[1]<a[1] else 'WORSE'})")
