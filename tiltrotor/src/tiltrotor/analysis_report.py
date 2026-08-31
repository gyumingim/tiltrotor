"""Flight-dynamics analysis charts (PDF) — visualizes the nonlinear transition and
the gust response that otherwise live only as numbers in SUMMARY.txt.

One A4-landscape page, 2x2:
  - transition: nacelle tilt & airspeed vs time
  - transition: rotor thrust & electrical power vs time
  - gust: load-factor time history (1-cosine sim) with the Pratt value and limit
  - gust: load factor vs gust speed, with the max-survivable gust marked

Pure matplotlib on the C1/C4 module outputs — no new physics here, just plotting.
"""
from __future__ import annotations

import io

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

from .config import DesignInputs, DesignVars
from .mission import Result

BLACK = "#111111"
BLUE = "#1f6fb2"
RED = "#c0392b"
GREEN = "#2e8b57"


def build_analysis_pdf(dv: DesignVars, inp: DesignInputs, res: Result,
                       load_limit: float | None = None) -> bytes:
    """Render the analysis page to PDF bytes."""
    from .loadcases import MANOEUVRE_LIMIT_N
    fig = _build_fig(dv, inp, res,
                     MANOEUVRE_LIMIT_N if load_limit is None else float(load_limit))
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        pdf.savefig(fig)
    plt.close(fig)
    return buf.getvalue()


def _build_fig(dv: DesignVars, inp: DesignInputs, res: Result, load_limit: float):
    from .flight import simulate_transition
    from .gust import gust_response_1cosine, pratt_gust_load

    sim = simulate_transition(dv, inp, res)
    gsim = gust_response_1cosine(dv, inp, res)          # loadcases.DESIGN_GUST_MS
    pr = pratt_gust_load(dv, inp, res, load_limit=load_limit)
    Us = [u * 0.5 for u in range(2, 33)]                  # 1 .. 16 m/s
    ns = [pratt_gust_load(dv, inp, res, U_de_ms=u, load_limit=load_limit)["n_total"] for u in Us]

    fig, axes = plt.subplots(2, 2, figsize=(11.7, 8.3))
    fig.suptitle(f"Flight-dynamics analysis  —  {dv.airfoil}  span {dv.span_m*1000:.0f}mm  "
                 f"MTOW {res.mtow_kg:.2f}kg", fontsize=13, weight="bold")

    # --- transition: tilt & speed ---
    ax = axes[0, 0]
    ax.plot(sim["time_s"], sim["tilt_deg"], color=BLUE, label="nacelle tilt")
    ax.set_xlabel("time [s]"); ax.set_ylabel("tilt angle [deg]", color=BLUE)
    ax.tick_params(axis="y", labelcolor=BLUE); ax.set_ylim(0, 95)
    ax2 = ax.twinx()
    ax2.plot(sim["time_s"], sim["speed_ms"], color=RED, label="airspeed")
    ax2.axhline(sim["v_stall_ms"], ls="--", color=RED, lw=0.8)
    ax2.set_ylabel("airspeed [m/s]", color=RED); ax2.tick_params(axis="y", labelcolor=RED)
    ax.set_title(f"Transition: hover -> wing-borne in {sim['transition_time_s']:.1f}s "
                 f"(v_stall {sim['v_stall_ms']:.1f} m/s)")
    ax.grid(alpha=0.3)

    # --- transition: thrust & power ---
    ax = axes[0, 1]
    ax.plot(sim["time_s"], sim["thrust_N"], color=BLUE, label="thrust")
    ax.axhline(sim["T_max_N"], ls="--", color=BLACK, lw=0.8, label="T_max")
    ax.set_xlabel("time [s]"); ax.set_ylabel("rotor thrust [N]", color=BLUE)
    ax.tick_params(axis="y", labelcolor=BLUE)
    ax2 = ax.twinx()
    ax2.plot(sim["time_s"], sim["power_W"], color=GREEN, label="power")
    ax2.set_ylabel("electrical power [W]", color=GREEN); ax2.tick_params(axis="y", labelcolor=GREEN)
    ax.set_title(f"Transition loads: peak {sim['peak_thrust_N']:.0f} N / "
                 f"{sim['peak_power_W']:.0f} W, {sim['energy_Wh']:.2f} Wh")
    ax.legend(loc="upper right", fontsize=8); ax.grid(alpha=0.3)

    # --- gust: load-factor time history ---
    ax = axes[1, 0]
    ax.plot(gsim["time_s"], gsim["load_factor"], color=BLUE, label="1-cosine sim")
    ax.axhline(pr["n_total"], ls="--", color=GREEN, lw=1.0, label=f"Pratt n={pr['n_total']:.2f}")
    ax.axhline(load_limit, ls="--", color=RED, lw=1.0, label=f"limit {load_limit:.1f}g")
    ax.set_xlabel("time [s]"); ax.set_ylabel("load factor n [g]")
    ax.set_title(f"Gust response to 9 m/s 1-cosine gust (peak {gsim['n_peak']:.2f}g)")
    ax.legend(loc="upper right", fontsize=8); ax.grid(alpha=0.3)

    # --- gust: n vs gust speed ---
    ax = axes[1, 1]
    ax.plot(Us, ns, color=BLUE)
    ax.axhline(load_limit, ls="--", color=RED, lw=1.0, label=f"limit {load_limit:.1f}g")
    ax.axvline(pr["max_survivable_gust_ms"], ls="--", color=BLACK, lw=0.8,
               label=f"max gust {pr['max_survivable_gust_ms']:.0f} m/s")
    ax.set_xlabel("vertical gust [m/s]"); ax.set_ylabel("load factor n [g]")
    ax.set_title("Gust envelope: load factor vs gust speed")
    ax.legend(loc="upper left", fontsize=8); ax.grid(alpha=0.3)

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    return fig
