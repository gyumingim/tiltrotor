"""Does the HOVER BEMT reproduce measured static thrust and power?

The cruise half of the blade model was validated against measured J-sweeps
(`validate_bemt_jsweep.py`). The hover half was not — at this scale. `bemt.bemt_hover`
is checked in `validate_hover_curve.py` against XV-15 and TRAM, but those are
full-scale and quarter-scale PROPROTORS, two orders of Reynolds number away from a
0.17 m printed blade. A blade trade that weighs hover FM against cruise efficiency is
only as good as its weaker half, so the hover half needs an anchor at OUR scale.

The same six UIUC propellers carry static (wind-off) sweeps: RPM, CT, CP. Same
discipline as the cruise validator — each prop runs on ITS OWN measured chord and
twist, and the section model is fixed once for all six.

Coefficient conventions differ and the conversion matters:
    UIUC:  CT = T/(rho n^2 D^4),      CP = P/(rho n^3 D^5)        n in rev/s
    BEMT:  CT = T/(rho A Vtip^2),     CP = P/(rho A Vtip^3)       A = pi R^2
    =>     CT_uiuc = CT_bemt * pi^3/4,   CP_uiuc = CP_bemt * pi^4/4

Run: .venv/Scripts/python.exe validation/validate_bemt_static.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.bemt import bemt_hover  # noqa: E402
from tiltrotor.prop_forward import SECTION  # noqa: E402

# Same section model the CRUISE half uses -- one physics for one blade.
CD0_FN = None if "--constant-cd0" in sys.argv else SECTION.cd0_at

DATA = Path(__file__).resolve().parent / "data" / "uiuc"
CT_CONV = math.pi ** 3 / 4.0
CP_CONV = math.pi ** 4 / 4.0


def read_geom(path):
    rows = []
    for line in path.read_text().splitlines()[1:]:
        p = line.split()
        if len(p) >= 3:
            try:
                rows.append((float(p[0]), float(p[1]), math.radians(float(p[2]))))
            except ValueError:
                pass
    rows.sort()
    xs = [r[0] for r in rows]

    def mk(idx):
        vals = [r[idx] for r in rows]

        def f(x):
            if x <= xs[0]:
                return vals[0]
            if x >= xs[-1]:
                return vals[-1]
            for i in range(len(xs) - 1):
                if xs[i] <= x <= xs[i + 1]:
                    t = (x - xs[i]) / (xs[i + 1] - xs[i])
                    return vals[i] + t * (vals[i + 1] - vals[i])
            return vals[-1]
        return f
    return mk(1), mk(2), xs[0]


def main() -> int:
    print("Hover (static) BEMT vs measured UIUC static sweeps")
    print("(each prop on its own geometry; one section model for all six)\n")
    print(f"  {'prop':13s} {'CT meas':>8s} {'CT pred':>8s} {'err':>7s} | "
          f"{'CP meas':>8s} {'CP pred':>8s} {'err':>7s} | {'FM pred':>7s}")
    ct_errs, cp_errs = [], []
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
                try:
                    rows.append((float(p[0]), float(p[1]), float(p[2])))
                except ValueError:
                    pass
        if not rows:
            continue
        # mid-range rpm point: away from both the low-Re tail and the top of the rig
        rpm, ct_m, cp_m = rows[len(rows) // 2]
        omega = rpm * 2 * math.pi / 60
        out = bemt_hover(R, 2, omega, 1.225, chord, pitch, root=root, cd0_fn=CD0_FN)
        ct_p = out["CT"] * CT_CONV
        cp_p = out["CP"] * CP_CONV
        e_ct = (ct_p - ct_m) / ct_m
        e_cp = (cp_p - cp_m) / cp_m
        ct_errs.append(e_ct)
        cp_errs.append(e_cp)
        print(f"  {base:13s} {ct_m:8.4f} {ct_p:8.4f} {e_ct * 100:+6.1f}% | "
              f"{cp_m:8.4f} {cp_p:8.4f} {e_cp * 100:+6.1f}% | {out['FM']:7.3f}")

    if not ct_errs:
        print("no paired geometry+static files found")
        return 1
    n = len(ct_errs)
    mct = sum(ct_errs) / n
    mcp = sum(cp_errs) / n
    sct = math.sqrt(sum((e - mct) ** 2 for e in ct_errs) / (n - 1))
    print(f"\n{n} propellers")
    print(f"  thrust CT: mean error {mct * 100:+.1f}%, spread {sct * 100:.1f}%")
    print(f"  power  CP: mean error {mcp * 100:+.1f}%")
    print("\nWhy this matters: the blade trade weighs hover FM against cruise eta. If the")
    print("hover half is biased, the trade tips the wrong way and the tool will pick the")
    print("wrong blade pitch; the cruise half being validated does not rescue that.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
