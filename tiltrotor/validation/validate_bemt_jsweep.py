"""Does the forward-flight BEMT reproduce MEASURED propeller efficiency curves?

`prop_forward.bemt_forward` is what replaces the constant ETA_PROP_CRUISE, and the
rpm schedule built on it decides how fast the proprotor turns in cruise. Before any
of that is allowed to move a mission number, it has to be checked against hardware.

Data: UIUC Propeller Database (Brandt & Selig, AIAA 2011-1255) — six APC props,
each with BOTH its measured chord/twist distribution (*_geom.txt) and a measured
wind-on J-sweep (*_jsweep_*.txt: J, CT, CP, eta). Each prop is run with ITS OWN
geometry. The section model (prop_forward.SECTION) is fixed once for all six; it is
deliberately NOT fitted per propeller, because a per-prop fit would validate
nothing.

Two errors are reported, and they are not equally important to us:

  * absolute eta error   — how wrong the efficiency LEVEL is.
  * peak-J error         — how wrong the LOCATION of the efficiency optimum is.

The rpm schedule consumes the second one: it slows the rotor until eta peaks, so a
model that is offset in level but right in shape still picks the right rotor speed.
The mission code uses the ratio to the validated level, never the raw absolute.

Run: .venv/Scripts/python.exe validation/validate_bemt_jsweep.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.prop_forward import bemt_forward  # noqa: E402

DATA = Path(__file__).resolve().parent / "data" / "uiuc"


def read_geom(path: Path):
    """(chord_over_R, pitch_rad, x_root) from a UIUC *_geom.txt (r/R, c/R, beta_deg)."""
    rows = []
    for line in path.read_text().splitlines()[1:]:
        p = line.split()
        if len(p) >= 3:
            try:
                rows.append((float(p[0]), float(p[1]), float(p[2])))
            except ValueError:
                continue
    rows.sort()
    xs = [r[0] for r in rows]

    def interp(vals, x):
        if x <= xs[0]:
            return vals[0]
        if x >= xs[-1]:
            return vals[-1]
        for i in range(len(xs) - 1):
            if xs[i] <= x <= xs[i + 1]:
                t = (x - xs[i]) / (xs[i + 1] - xs[i])
                return vals[i] + t * (vals[i + 1] - vals[i])
        return vals[-1]

    cs = [r[1] for r in rows]
    bs = [math.radians(r[2]) for r in rows]
    return (lambda x: interp(cs, x), lambda x: interp(bs, x), xs[0])


def read_sweep(path: Path):
    pts = []
    for line in path.read_text().splitlines()[1:]:
        p = line.split()
        if len(p) >= 4:
            try:
                pts.append(tuple(float(v) for v in p[:4]))
            except ValueError:
                continue
    return pts


def diameter_m(stem: str) -> float:
    """apce_10x7_... -> 10 inch."""
    size = stem.split("_")[1]
    return float(size.split("x")[0]) * 0.0254


def main() -> int:
    print("Forward-flight BEMT vs measured UIUC J-sweeps")
    print("(one section model for all six props; no per-prop tuning)\n")
    rows = []
    for sw_file in sorted(DATA.glob("*jsweep*")):
        stem = sw_file.stem
        base = "_".join(stem.split("_")[:2])
        geom_file = DATA / f"{base}_geom.txt"
        if not geom_file.exists():
            continue
        rpm = float(stem.split("_")[-1])
        chord, pitch, x_root = read_geom(geom_file)
        D = diameter_m(base)
        R = D / 2
        omega = rpm * 2 * math.pi / 60
        n_rev = rpm / 60.0
        meas = read_sweep(sw_file)
        errs, pred_pts = [], []
        for J, ct_m, cp_m, eta_m in meas:
            V = J * n_rev * D
            out = bemt_forward(V, omega, R, 2, chord, pitch, rho=1.225, root=x_root)
            pred_pts.append((J, out["eta"]))
            if eta_m > 0.30:              # compare only in the useful operating band
                errs.append(out["eta"] - eta_m)
        if not errs:
            continue
        Jm, eta_m_peak = max(((j, e) for j, _, _, e in meas), key=lambda t: t[1])
        Jp, eta_p_peak = max(pred_pts, key=lambda t: t[1])
        mae = sum(abs(e) for e in errs) / len(errs)
        bias = sum(errs) / len(errs)
        rows.append((base, rpm, mae, bias, eta_m_peak, eta_p_peak, Jm, Jp))
        print(f"  {base:12s} {int(rpm):5d} rpm | eta MAE {mae:.3f}  bias {bias:+.3f} "
              f"| peak eta meas {eta_m_peak:.3f} pred {eta_p_peak:.3f} "
              f"| peak J meas {Jm:.2f} pred {Jp:.2f}  dJ {Jp - Jm:+.2f}")

    if not rows:
        print("no paired geometry+sweep files found")
        return 1
    n = len(rows)
    mae = sum(r[2] for r in rows) / n
    bias = sum(r[3] for r in rows) / n
    d_peak = sum(abs(r[5] - r[4]) for r in rows) / n
    dJ = sum(abs(r[7] - r[6]) for r in rows) / n
    dJ_rel = sum(abs(r[7] - r[6]) / r[6] for r in rows) / n
    print(f"\n{n} propellers")
    print(f"  eta   : MAE {mae:.3f}, mean bias {bias:+.3f}, peak-level error {d_peak:.3f}")
    print(f"  peak J: mean |error| {dJ:.3f} ({dJ_rel * 100:.1f}% of the measured peak J)")
    print("\nWhat this licenses:")
    print("  - the LOCATION of the efficiency optimum (what the rpm schedule uses)")
    print(f"    is reproduced to {dJ_rel * 100:.1f}% in advance ratio;")
    print(f"  - the absolute LEVEL carries {mae:.3f} MAE, so mission code applies the")
    print("    model as a ratio against the measured-anchored ETA_PROP_CRUISE, never raw.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
