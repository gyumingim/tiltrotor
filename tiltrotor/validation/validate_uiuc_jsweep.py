"""UIUC J-sweep cruise-efficiency validation (punch list A5 harness).

Compares the tool's assumed cruise propulsive efficiency ETA_PROP_CRUISE
(propulsion.py, READ from the module -- this file used to hardcode 0.75 and went
stale the moment the constant moved to 0.70) against MEASURED wind-on peak
efficiencies of six small APC props
at this vehicle's Reynolds regime (UIUC Propeller DB, Brandt & Selig AIAA 2011-1255;
files fetched raw in validation/data/uiuc/).

FINDING (2026-07-19): measured PEAK eta = 0.66-0.72 across all six props -- the
tool's then-0.75 exceeded every measured peak. The constant was lowered to 0.70.

FOLLOW-UP (2026-08-28): the second half of that recommendation ("or model eta(J)")
is now done -- see validate_bemt_jsweep.py and prop_forward.py. It changed the
answer more than the constant did: these props are compared here at their PEAK
efficiency, but this aircraft's proprotors never reach their peak, because they are
hover-sized and cruise at a fifth of a matched propeller's thrust coefficient. The
peak values below are therefore a CEILING the aircraft does not attain (measured
0.46 for the real fixed-pitch blade), not the cruise value.

Run: .venv/Scripts/python.exe validation/validate_uiuc_jsweep.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from tiltrotor.propulsion import ETA_PROP_CRUISE as ETA_TOOL  # noqa: E402

def main() -> int:
    data = Path(__file__).resolve().parent / "data" / "uiuc"
    print(f"UIUC J-sweep peak eta vs tool assumption {ETA_TOOL}")
    worst = 1.0
    below = 0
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
        below += eta < ETA_TOOL
        flag = "BELOW tool value" if eta < ETA_TOOL else "at/above tool"
        print(f"  {f.stem:28s} peak eta={eta:.3f} @ J={J:.2f}   {flag}")
    # Counted, not asserted. This line used to read "ALL measured peaks < ..." while
    # the per-prop flags above printed "ok" for one of them - true when the constant
    # was 0.75, stale the moment it moved to 0.70.
    print()
    print(f"{n} props; {below} of {n} peaks below the tool constant {ETA_TOOL}; "
          f"worst peak {worst:.3f} -> {(ETA_TOOL / worst - 1) * 100:.0f}% optimistic "
          "at worst, PEAK-to-peak.")
    print("But peak-to-peak is the wrong comparison for THIS aircraft: these props are")
    print("measured AT their best advance ratio, and a hover-sized proprotor asked for")
    print("~7% of hover thrust never gets there. prop_forward.py measures 0.46 for the")
    print("real fixed-pitch blade -- see validate_bemt_jsweep.py.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
