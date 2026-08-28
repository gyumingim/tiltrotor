"""CG / loading envelope — does the CG stay inside the stability band across ALL
loading states, not just the nominal one?

``layout._weight_balance`` places the battery so the NOMINAL loading (full payload at
its design station) trims to 25% MAC. But the battery is fixed at build time, while
the loading changes between (and during) flights: payload absent / dropped, payload
packed slightly off-station, battery installed slightly off. Each shifts the CG and
therefore the static margin SM = np_mac - x_cg/MAC. Classic weight-and-balance
practice (Raymer, *Aircraft Design* ch. 16; Torenbeek §8) is to sweep the loading
states and verify the CG excursion stays inside the allowable band:

  * AFT limit  (stability floor):  SM >= SM_MIN — the minimum stable margin.
  * FWD limit  (trim/authority):   SM <= SM_MAX — a nose-heavy CG demands more
    elevator trim; beyond ~0.25 MAC the (already-sized) tail runs out of authority.

Allowable CG positions follow directly from the band:
  x_cg_aft_mm = (np_mac - SM_MIN) * MAC,   x_cg_fwd_mm = (np_mac - SM_MAX) * MAC.

Hand check (reference design, MAC=222.2 mm, np_mac=0.40):
  SM_MIN=0.05 -> aft limit x = (0.40-0.05)*222.2 = 77.8 mm aft of the root LE;
  nominal CG at 0.25*222.2 = 55.6 mm gives SM = 0.40-0.25 = 0.15  (inside band). ✔

The component masses/arms come from the SAME ``_weight_balance`` solve the layout
uses (single source, no duplicated weight model); only the loading state varies and
the battery x is FROZEN at its as-built position.

References: Raymer, *Aircraft Design: A Conceptual Approach*, 5th ed., ch. 16
(weight & balance, CG envelope); Torenbeek, *Synthesis of Subsonic Airplane Design*,
§8.5 (loading and CG range); Nelson, *Flight Stability and Automatic Control*, 2nd
ed. §2.3 (static margin floor).
"""
from __future__ import annotations

from .config import DesignInputs, DesignVars
from .mission import Result

MM = 1000.0

SM_MIN = 0.05    # stability floor: minimum static margin, fraction of MAC (Nelson §2.3;
#                  Raymer quotes 5-10% for conventional subsonic layouts)
SM_MAX = 0.25    # forward-CG (nose-heavy) screen: beyond ~25% MAC the fixed tail's trim
#                  authority is the binding concern (Raymer ch.16 typical band 5-15%,
#                  transports to ~25% with trim); conceptual screen, not a trim solve
PAYLOAD_X_TOL_FRAC = 0.05   # payload packed off-station by up to +/-5% of pod length
BATTERY_X_TOL_MM = 10.0     # battery installed +/-10 mm from the as-built station


def cg_envelope(dv: DesignVars, inp: DesignInputs, res: Result, lay=None) -> dict:
    """Sweep the loading states and grade the CG excursion against the SM band.

    Cases (battery frozen at its as-built trim position):
      nominal          — full payload at design station (the layout's trim point)
      payload_absent   — ferry / after-drop flight, payload mass = 0
      payload_fwd/aft  — payload packed +/-PAYLOAD_X_TOL_FRAC * pod length off-station
      battery_fwd/aft  — battery installed +/-BATTERY_X_TOL_MM off the trim station

    Returns per-case CG (mm aft of root LE) and SM, the total CG travel, the
    allowable CG range from the SM band, and ``envelope_ok``.
    """
    from .layout import _weight_balance, compute_layout, compute_tail
    if lay is None:
        lay = compute_layout(dv, inp, res)
    MAC = dv.mean_chord_m * MM
    # Take the neutral point from the LAYOUT. Re-deriving it here gave 0.25 MAC for a
    # tandem (no tail -> single-wing default), and the swept static margins came out at
    # -0.62 to -0.49 with `envelope_ok=False` -- a stable aircraft reported as violently
    # unstable, because this module had no way to know what configuration it was in.
    wb = _weight_balance(dv, inp, res, MAC, lay.cg_target_mm, lay.fus_len_mm,
                         lay.rotors_xy_mm, lay.tail, lay.tail_x_ac_mm,
                         np_mac=getattr(lay, "np_mac", None))
    comp = wb["components"]
    np_mac = wb["np_mac"]

    def _cg(overrides: dict) -> float:
        """CG (mm) for a loading state; overrides = {name: (mass, x) replacement}."""
        items = {**comp, **overrides}
        M = sum(m for m, _ in items.values())
        return sum(m * x for m, x in items.values()) / M if M > 0 else 0.0

    m_pay, x_pay = comp["payload"]
    m_bat, x_bat = comp["battery"]
    dx_pay = PAYLOAD_X_TOL_FRAC * lay.fus_len_mm
    cases = {
        "nominal": {},
        "payload_absent": {"payload": (0.0, x_pay)},
        "payload_fwd": {"payload": (m_pay, x_pay - dx_pay)},
        "payload_aft": {"payload": (m_pay, x_pay + dx_pay)},
        "battery_fwd": {"battery": (m_bat, x_bat - BATTERY_X_TOL_MM)},
        "battery_aft": {"battery": (m_bat, x_bat + BATTERY_X_TOL_MM)},
    }

    x_aft_limit = (np_mac - SM_MIN) * MAC     # most-aft CG allowed (stability floor)
    x_fwd_limit = (np_mac - SM_MAX) * MAC     # most-fwd CG screened (trim authority)

    out_cases = {}
    worst_sm, best_sm = None, None
    for name, ov in cases.items():
        x = _cg(ov)
        sm = np_mac - x / MAC
        ok = SM_MIN <= sm <= SM_MAX
        out_cases[name] = {"cg_mm": x, "static_margin": sm, "ok": ok}
        worst_sm = sm if worst_sm is None else min(worst_sm, sm)
        best_sm = sm if best_sm is None else max(best_sm, sm)

    xs = [c["cg_mm"] for c in out_cases.values()]
    envelope_ok = all(c["ok"] for c in out_cases.values())
    return {
        "cases": out_cases,
        "cg_travel_mm": max(xs) - min(xs),
        "cg_range_mm": (min(xs), max(xs)),
        "cg_limits_mm": (x_fwd_limit, x_aft_limit),
        "sm_band": (SM_MIN, SM_MAX),
        "sm_range": (worst_sm, best_sm),
        "np_mac": np_mac,
        "envelope_ok": envelope_ok,
        "binding_case": min(out_cases, key=lambda k: out_cases[k]["static_margin"]),
        "method": ("loading-state CG sweep with the battery frozen at its as-built trim "
                   "station; component masses/arms reused from layout._weight_balance "
                   "(single source); graded against the static-margin band "
                   f"[{SM_MIN}, {SM_MAX}] of MAC"),
        "references": ("Raymer ch.16 (W&B / CG envelope); Torenbeek §8.5; "
                       "Nelson §2.3 (static-margin floor)"),
    }


if __name__ == "__main__":   # pragma: no cover
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    e = cg_envelope(dv, inp, evaluate(dv, inp))
    print(f"envelope_ok={e['envelope_ok']}  CG travel {e['cg_travel_mm']:.1f} mm  "
          f"SM {e['sm_range'][0]:.3f}..{e['sm_range'][1]:.3f} (band {e['sm_band']})")
    for k, c in e["cases"].items():
        print(f"  {k:15s} cg={c['cg_mm']:7.1f} mm  SM={c['static_margin']:+.3f}  ok={c['ok']}")
