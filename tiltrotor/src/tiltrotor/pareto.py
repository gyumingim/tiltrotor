"""Multi-objective Pareto front over the design's three competing objectives.

optimize.py collapses hover power / cruise power / MTOW into ONE weighted-sum
objective, so a single run returns a single design biased by the chosen weights.
This sweeps the weight simplex, re-optimizes at each weight vector (reusing the
verified DE optimizer WITH all its flight-worthiness penalties), and keeps the
NON-DOMINATED set — the Pareto front. Every point is a fully flyable design, so
the front shows the genuine trade (a lighter airframe costs cruise efficiency,
low hover power costs weight, ...) and a designer can pick a knee point instead
of guessing weights up front.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from .config import DesignInputs, ObjectiveWeights


@dataclass
class ParetoPoint:
    span_m: float
    aspect_ratio: float
    taper: float
    airfoil: str
    hover_power_W: float
    cruise_power_W: float
    mtow_kg: float
    cruise_LD: float
    weights: tuple


def _simplex(n: int) -> list[tuple[float, float, float]]:
    """Grid of (w_hover, w_cruise, w_weight) points summing to 1."""
    pts = []
    for i in range(n + 1):
        for j in range(n + 1 - i):
            pts.append((i / n, j / n, (n - i - j) / n))
    return pts


def _dominates(a: tuple, b: tuple) -> bool:
    """a dominates b if a is <= b in every objective and < in at least one (all minimized)."""
    return all(a[k] <= b[k] for k in range(len(a))) and any(a[k] < b[k] for k in range(len(a)))


def pareto_front(inp: DesignInputs, n: int = 3, budget: str = "fast",
                 airfoils: list[str] | None = None) -> dict:
    """Sweep the weight simplex and return the non-dominated design set.

    `airfoils` restricts the inner categorical loop (pass one airfoil to keep the
    sweep fast — the front is about the weight trade, not airfoil choice).
    """
    from .optimize import optimize
    base = replace(inp, airfoils=airfoils) if airfoils else inp
    seen = set()
    raw = []
    for (wh, wc, ww) in _simplex(n):
        ip = replace(base, weights=ObjectiveWeights(hover=wh, cruise=wc, weight=ww))
        best = optimize(ip, budget=budget)
        d, r = best.design, best.result
        if not r.feasible:
            continue
        key = (round(r.hover_power_W), round(r.cruise_power_W, 1), round(r.mtow_kg, 2))
        if key in seen:
            continue                                      # same optimum from a nearby weight
        seen.add(key)
        raw.append((d, r, (round(wh, 2), round(wc, 2), round(ww, 2))))

    objs = [(r.hover_power_W, r.cruise_power_W, r.mtow_kg) for _, r, _ in raw]
    front = []
    for idx, (d, r, w) in enumerate(raw):
        if not any(_dominates(objs[j], objs[idx]) for j in range(len(objs)) if j != idx):
            front.append(ParetoPoint(
                span_m=d.span_m, aspect_ratio=d.aspect_ratio, taper=d.taper, airfoil=d.airfoil,
                hover_power_W=r.hover_power_W, cruise_power_W=r.cruise_power_W,
                mtow_kg=r.mtow_kg, cruise_LD=r.cruise_LD, weights=w))
    front.sort(key=lambda p: p.hover_power_W)
    return {"n_evaluated": len(raw), "n_pareto": len(front), "front": front}


def write_pareto_csv(result: dict, path) -> None:
    """Write the Pareto front to CSV (one row per non-dominated design)."""
    lines = ["w_hover,w_cruise,w_weight,span_m,AR,taper,airfoil,"
             "hover_W,cruise_W,MTOW_kg,cruise_LD"]
    for p in result["front"]:
        wh, wc, ww = p.weights
        lines.append(f"{wh},{wc},{ww},{p.span_m:.3f},{p.aspect_ratio:.1f},{p.taper:.2f},"
                     f"{p.airfoil},{p.hover_power_W:.0f},{p.cruise_power_W:.0f},"
                     f"{p.mtow_kg:.2f},{p.cruise_LD:.1f}")
    from pathlib import Path
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
