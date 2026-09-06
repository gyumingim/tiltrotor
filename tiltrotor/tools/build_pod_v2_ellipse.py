"""Pod v2 -- same pod as v1 but with a true ELLIPTICAL cross-section (superellipse n = 2).

The user chose the ellipse for looks/simplicity (2026-09-06). Everything else is inherited
from build_pod_firstcut / build_pod_v1: same components, nose, boat-tail, CG rule, checks.

The one thing an ellipse changes is how big the section must be to hold the same rectangular
contents: corners of a box do not fit an ellipse the way they fit a rounded rectangle. So the
envelope is found by CONTAINMENT, not by the box rule: the smallest ellipse (min a*b) whose
3 mm-shrunk inner curve contains every corner of the stacked battery + avionics silhouette.

Writes  outputs/pod_v2_ellipse/{pod_v2_solid.step, pod_v2_shell_1p2mm.step,
                                pod_wing_assembly.step, parts/, viewer.html, *.json}
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import build_pod_firstcut as fc  # noqa: E402
import build_pod_v1 as pv1  # noqa: E402

CIRCLE = "--circle" in sys.argv                 # user 2026-09-06: width = height, easier to print
sys.argv = [a for a in sys.argv if a != "--circle"]
OUT = ROOT / "outputs" / ("pod_v3_circle" if CIRCLE else "pod_v2_ellipse")

# --- pusher assumptions (user: "M5015"). Prop size is a placeholder until the user says. ---
PUSHER_MOTOR_OD_MM = float(sys.argv[1]) if len(sys.argv) > 1 else 58.5
PUSHER_MOTOR_G = float(sys.argv[2]) if len(sys.argv) > 2 else 265.0
PUSHER_PROP_IN = float(sys.argv[3]) if len(sys.argv) > 3 else 18.0


# Contents silhouette, IN-LINE layout (camera -> battery -> avionics along x, nothing stacked).
# The section then only has to hold each item on its own, each centred at the ellipse's
# mid-height where it is widest. v1 sized the section for a stacked FC-over-battery
# T-shape with a rectangle rule that ignored corner rounding -- the 90 mm-wide stack did not
# actually fit inside the 98 x 88 rounded rectangle. Containment fixes that here.
CONTENTS = {"fc_board_w_h": (fc.AVIONICS[4], 20.0),            # 90 x 20: board + connectors
            "battery_w_h": (fc.BATTERY[4], fc.BATTERY[5] + 10.0),  # 65 x 50: cell + cable exit on top
            "camera_w_h": (fc.CAMERA[4], fc.CAMERA[5])}             # 60 x 60


def smallest_ellipse_for_contents() -> tuple[float, float, float, dict]:
    """Return (outer_width, outer_height, 0, detail): the min-area ellipse whose CLEAR_MM-
    shrunk inner curve contains every corner of every item in CONTENTS (each centred)."""
    corners = []
    for w, h in CONTENTS.values():
        corners += [(w / 2, h / 2)]
    if CIRCLE:                                   # smallest circle through the farthest corner
        r_in = max(math.hypot(y, z) for y, z in corners)
        d_out = 2 * (r_in + fc.CLEAR_MM + fc.WALL_MM)
        return d_out, d_out, 0.0, {"inner_radius_mm": round(r_in, 1), "layout": "in-line, each item centred",
                                   "contents_w_h_mm": CONTENTS}
    best = None
    for b_in in np.arange(20.0, 80.0, 0.1):
        need_a = 0.0; ok = True
        for y, z in corners:
            if z >= b_in: ok = False; break
            need_a = max(need_a, y / math.sqrt(1.0 - (z / b_in) ** 2))
        if ok and (best is None or need_a * b_in < best[0]):
            best = (need_a * b_in, need_a, b_in)
    _, a_in, b_in = best
    a_out = a_in + fc.CLEAR_MM + fc.WALL_MM
    b_out = b_in + fc.CLEAR_MM + fc.WALL_MM
    return 2 * a_out, 2 * b_out, 0.0, {"inner_semi_axes_mm": [round(a_in, 1), round(b_in, 1)],
                                       "layout": "in-line, each item centred at mid-height",
                                       "contents_w_h_mm": CONTENTS}


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)
    W, H, z0, detail = smallest_ellipse_for_contents()

    # re-target the shared modules: ellipse section, new envelope, new output folder
    fc.SUPER_N = 2.0
    fc.POD_W, fc.POD_H = W, H
    fc.OUT = OUT
    # pusher = user's 5015-class outrunner (2026-09-06): ~58.5 mm OD x 36 mm, ~265 g, 18-22 in props.
    # v1 assumed a 35xx motor on a 36 mm ring -- too narrow for this motor. Ring = OD + 2 mm mount lip.
    fc.MOTOR_RING_D = PUSHER_MOTOR_OD_MM + 4.0
    fc.PROP_D_MM = PUSHER_PROP_IN * 25.4
    fc.PUSHER = (f"pusher 5015 motor {PUSHER_MOTOR_G:.0f} g + ESC 60 g + {PUSHER_PROP_IN:.0f} in prop 60 g",
                 PUSHER_MOTOR_G + 60.0 + 60.0)
    pv1.OUT = OUT
    pv1.fc = fc

    pv1.main()                                   # solid + 1.2 mm shell + rule checks -> pod_v1_*.step names
    for old, new in (("pod_v1_solid.step", "pod_v3_solid.step" if CIRCLE else "pod_v2_solid.step"),
                     ("pod_v1_shell_1p2mm.step", "pod_v3_shell_1p2mm.step" if CIRCLE else "pod_v2_shell_1p2mm.step"),
                     ("pod_v1.json", "pod_v2_rules.json")):
        p = OUT / old
        if p.exists():
            p.replace(OUT / new)
    fc.main()                                    # wing placement, CG, drag, assembly STEP, manifest (3 parts)

    rules = json.loads((OUT / "pod_v2_rules.json").read_text(encoding="utf-8"))
    layout = json.loads((OUT / "pod_firstcut.json").read_text(encoding="utf-8"))
    (OUT / "pod_firstcut.json").replace(OUT / "pod_v2_layout.json")
    summary = {"section": "circle" if CIRCLE else "ellipse (superellipse n = 2)", "envelope": detail,
               "pod": rules["shape"], "rules": rules["rules"], "shell_1p2mm": rules["shell_1p2mm"],
               "layout": layout["layout"], "mass_budget_g": layout["mass_budget_g"], "drag": layout["drag_estimate"],
               "vs_v1": {"width_mm": [98.4, round(W, 1)], "height_mm": [88.4, round(H, 1)]}}
    (OUT / "pod_v2_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
