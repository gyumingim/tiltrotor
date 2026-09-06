"""Pod v4 tail: pusher installation done properly -- motor recessed flush into the tail ring,
prop hub right behind the body, cone spinner closing the hub wake. Drawn against the v3 tail
(motor hanging outside on a 62.5 mm ring, prop ~40 mm behind the body) for comparison.

Assumed M5015: OD 58.5 x 36 mm long, shaft aft. Prop hub OD 30 x 12. Spinner cone 30 -> 0 over 35 mm.
Prop disc: 18 in placeholder (user's prop size still open).
"""
from __future__ import annotations

import json, math, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
import build123d as bd  # noqa: E402
import build_pod_firstcut as fc  # noqa: E402

OUT = ROOT / "outputs" / "pod_v4_tail"
P = json.loads((ROOT / "outputs/pod_v3_circle/pod_v2_summary.json").read_text(encoding="utf-8"))
D = P["pod"]["width_mm"]
MOTOR_OD, MOTOR_L = 58.5, 36.0
WALL = 1.2
RING_OD = MOTOR_OD + 2 * WALL          # 60.9: body wall wraps the motor, motor face flush with the body end
HUB_OD, HUB_L, GAP = 30.0, 12.0, 2.0
SPIN_L = 35.0
PROP_D = float(sys.argv[1]) * 25.4 if len(sys.argv) > 1 else 18 * 25.4


def pod_solid(ring_od: float):
    fc.SUPER_N = 2.0; fc.POD_W = fc.POD_H = D; fc.MOTOR_RING_D = ring_od
    return bd.loft([bd.Vertex(0, 0, 0)] + [fc.section(x) for x in fc.stations()], ruled=False)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True); (OUT / "parts").mkdir(exist_ok=True)
    L = fc.POD_L
    parts = {}
    pod = pod_solid(RING_OD)
    pocket = bd.Pos(L - MOTOR_L / 2, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(MOTOR_OD / 2 + 0.3, MOTOR_L + 0.02)
    parts["pod"] = pod - pocket
    parts["motor"] = bd.Pos(L - MOTOR_L / 2, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(MOTOR_OD / 2, MOTOR_L)
    x_hub0 = L + GAP
    parts["prop_hub"] = bd.Pos(x_hub0 + HUB_L / 2, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(HUB_OD / 2, HUB_L)
    x_prop = x_hub0 + HUB_L / 2
    parts["prop_disc"] = bd.Pos(x_prop, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(PROP_D / 2, 1.5)
    parts["spinner"] = bd.Pos(x_hub0 + HUB_L, 0, 0) * bd.Rot(0, 90, 0) * bd.Cone(HUB_OD / 2, 0.0, SPIN_L)
    # cooling slots in the ring wall (4 x 6 mm x 20 mm) -- shown, not sized
    for k in range(4):
        ang = 45 + 90 * k
        slot = bd.Pos(L - MOTOR_L / 2, 0, 0) * bd.Rot(ang, 0, 0) * bd.Pos(0, 0, RING_OD / 2) * bd.Box(20, 6, 6)
        parts["pod"] = parts["pod"] - slot
    bd.export_step(bd.Compound(list(parts.values())), str(OUT / "pod_v4_tail_assembly.step"))
    bd.export_step(parts["pod"], str(OUT / "pod_v4_solid.step"))
    mf = []
    for k, v in parts.items():
        bd.export_stl(v, str(OUT / "parts" / f"{k}.stl"), tolerance=0.02, angular_tolerance=0.05); mf.append({"name": k, "volume_cm3": 0.0})
    (OUT / "parts" / "manifest.json").write_text(json.dumps({"meta": {"title": "pod v4 tail"}, "parts": mf}, indent=2), encoding="utf-8")

    # ---- drawing: v3 vs v4 tail ----
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon
    for f in ("Malgun Gothic", "Apple SD Gothic Neo"):
        try: matplotlib.font_manager.findfont(f, fallback_to_default=False); plt.rcParams["font.family"] = f; break
        except Exception: pass
    plt.rcParams["axes.unicode_minus"] = False
    fig, axs = plt.subplots(2, 1, figsize=(13, 8), dpi=130, sharex=True)
    xs = np.linspace(380, L, 400)
    for ax, ring, title in ((axs[0], P["pod"]["motor_ring_mm"], "v3 (전) — 모터가 링 밖에, 프롭이 몸통 끝 뒤 ~44 mm"), (axs[1], RING_OD, "v4 (후) — 모터를 링 안에 플러시, 프롭 허브 2 mm 뒤, 스피너")):
        fc.MOTOR_RING_D = ring; r = np.array([fc.half_size(x)[0] for x in xs])
        ax.fill_between(xs, -r, r, color="#dbe7f0"); ax.plot(xs, r, color="#1f5f8b", lw=2); ax.plot(xs, -r, color="#1f5f8b", lw=2)
        if ring > 61:   # v3: motor outside
            ax.add_patch(Rectangle((L, -MOTOR_OD / 2), MOTOR_L, MOTOR_OD, fc="#777", ec="k")); xp = L + MOTOR_L + 8
            ax.add_patch(Rectangle((L + MOTOR_L + 2, -HUB_OD / 2), HUB_L, HUB_OD, fc="#444", ec="k"))
            ax.annotate("", xy=(xp, -PROP_D / 2 * 0.35), xytext=(L, -PROP_D / 2 * 0.35), arrowprops=dict(arrowstyle="<->", lw=.8)); ax.text((L + xp) / 2, -PROP_D / 2 * 0.35 - 8, f"몸통 끝→프롭 {xp - L:.0f} mm", ha="center", fontsize=8.5)
            ax.text(L + 2, MOTOR_OD / 2 + 4, "Ø62.5 링 → Ø58.5 모터: 2 mm 턱", fontsize=8.5)
        else:
            ax.add_patch(Rectangle((L - MOTOR_L, -MOTOR_OD / 2), MOTOR_L, MOTOR_OD, fc="#777", ec="k")); xp = x_prop
            ax.add_patch(Rectangle((x_hub0, -HUB_OD / 2), HUB_L, HUB_OD, fc="#444", ec="k"))
            ax.add_patch(Polygon([[x_hub0 + HUB_L, HUB_OD / 2], [x_hub0 + HUB_L + SPIN_L, 0], [x_hub0 + HUB_L, -HUB_OD / 2]], fc="#999", ec="k"))
            ax.annotate("", xy=(xp, -PROP_D / 2 * 0.35), xytext=(L, -PROP_D / 2 * 0.35), arrowprops=dict(arrowstyle="<->", lw=.8)); ax.text((L + xp) / 2, -PROP_D / 2 * 0.35 - 8, f"몸통 끝→프롭 {xp - L:.0f} mm", ha="center", fontsize=8.5)
            ax.text(L - MOTOR_L + 2, MOTOR_OD / 2 + 4, f"링 Ø{RING_OD:.1f} 안에 모터 Ø58.5 — 단차 0, 냉각 슬롯 4개", fontsize=8.5)
            ax.text(x_hub0 + HUB_L + SPIN_L + 3, 0, "스피너", va="center", fontsize=8.5)
        ax.plot([xp, xp], [-PROP_D / 2 * 0.4, PROP_D / 2 * 0.4], color="#b0192a", lw=3, alpha=.5); ax.text(xp + 3, PROP_D / 2 * 0.4, f"프롭 면 (18\", 일부만 표시)", fontsize=8, color="#b0192a")
        ax.set_aspect("equal"); ax.set_ylim(-95, 75); ax.set_title(title, loc="left", fontsize=11); ax.grid(alpha=.12)
    axs[1].set_xlabel("x [mm], 노즈에서"); axs[1].set_xlim(380, 760)
    fig.tight_layout(); fig.savefig(OUT / "tail_before_after.png", bbox_inches="tight")
    info = {"ring_outer_mm": RING_OD, "motor_od_x_len": [MOTOR_OD, MOTOR_L], "motor_x": [L - MOTOR_L, L], "hub_x": [x_hub0, x_hub0 + HUB_L],
            "prop_plane_x": x_prop, "body_end_to_prop_mm": x_prop - L, "spinner_len": SPIN_L,
            "tail_half_angle_max_deg": round(math.degrees(math.atan(1.5 * (D / 2 - RING_OD / 2) / (L - fc.TAIL_START))), 1)}
    (OUT / "pod_v4_tail.json").write_text(json.dumps(info, indent=2), encoding="utf-8"); print(json.dumps(info, indent=2))


if __name__ == "__main__":
    main()
