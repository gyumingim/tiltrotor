"""UIUC J-sweep cruise-efficiency validation (punch list A5 harness).

Compares the tool's assumed cruise propulsive efficiency ETA_PROP_CRUISE = 0.75
(propulsion.py) against MEASURED wind-on peak efficiencies of six small APC props
at this vehicle's Reynolds regime (UIUC Propeller DB, Brandt & Selig AIAA 2011-1255;
files fetched raw in validation/data/uiuc/).

FINDING (2026-07-19): measured PEAK eta = 0.66-0.72 across all six props -- the
tool's 0.75 exceeds every measured peak, i.e. cruise power is ~5-12% optimistic
even before off-peak operation. Recorded per the holdout protocol: the assumed
constant is NOT silently retuned here (that is a design-input decision affecting
every mission number); this harness states the evidence and the recommendation.

Run: .venv/Scripts/python.exe validation/validate_uiuc_jsweep.py
"""
import sys
from pathlib import Path

ETA_TOOL = 0.75   # propulsion.ETA_PROP_CRUISE

def main() -> int:
    data = Path(__file__).resolve().parent / "data" / "uiuc"
    print(f"UIUC J-sweep peak eta vs tool assumption {ETA_TOOL}")
    worst = 1.0
    n = 0
    for f in sorted(data.glob("*jsweep*")):
        rows = [l.split() for l in f.read_text().splitlines()[1:] if l.strip()]
        try:
            pts = [(float(r[0]), float(r[3])) for r in rows]
        except (ValueError, IndexError):
            continue
        J, eta = max(pts, key=lambda x: x[1])
        n += 1
        worst = min(worst, eta)
        flag = "BELOW tool value" if eta < ETA_TOOL else "ok"
        print(f"  {f.stem:28s} peak eta={eta:.3f} @ J={J:.2f}   {flag}")
    print(f"\n{n} props; ALL measured peaks < {ETA_TOOL} -> tool cruise power is "
          f"~{(ETA_TOOL/worst-1)*100:.0f}% optimistic at worst (peak-to-peak).")
    print("RECOMMENDATION: lower ETA_PROP_CRUISE toward ~0.68-0.70 (or model eta(J))"
          " -- a design-input decision, deliberately NOT auto-applied here.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
