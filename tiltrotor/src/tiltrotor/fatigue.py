"""Fatigue life of the printed-PLA wing under continuous-turbulence gust loads.

The COMPLEMENT to structures.py (which asks "does the wing survive ONE 3.5-g
maneuver") and turbulence.py (which gives the STATISTICAL gust load in continuous
turbulence). This module asks "how many flight hours before the gust spectrum
fatigues the printed-PLA wing root". It reuses, without re-deriving:

  * turbulence.continuous_turbulence_loads -> RMS gust load factor sigma_n and the
    Dryden vertical scale length L_w (the load SPECTRUM source),
  * structures.compute_structures  -> the wing-root bending stress at n = 3.5 (the
    stress-per-g transfer; sigma scales linearly with load factor),
  * config.MaterialSpec             -> the PLA strength (mean-stress correction).

Chain:  gust n(t)  ->  root stress sigma(t) = sigma_3.5 * n/3.5  ->  rainflow cycles
        ->  Goodman mean-stress correction  ->  S-N cycles-to-failure N_i
        ->  Miner damage D = sum(n_i / N_i)  ->  life_hours = 1 / (D per hour).

--- 1. Rainflow cycle counting (ASTM E1049-85) ---------------------------------
Three-point rainflow, the standard turning-point / range-pair method of
ASTM E1049-85 sec. 5.4.4 as coded by Downing & Socie (1982). Verified to
reproduce, cycle-for-cycle, the reference vector shipped as the test suite of the
`rainflow` Python package (github.com/iamlikeme/rainflow), which is itself the
ASTM E1049 worked example:
    series  = [-2, 1, -3, 5, -1, 3, -4, 4, -2]
    cycles  (range, mean, count):
        (3, -0.5, 0.5) (4, -1.0, 0.5) (4, 1.0, 1.0) (8, 1.0, 0.5)
        (9,  0.5, 0.5) (8,  0.0, 0.5) (6, 1.0, 0.5)
    aggregated by range: {3:0.5, 4:1.5, 6:0.5, 8:1.0, 9:0.5}   (see test_fatigue).

--- 2. Gust load spectrum ------------------------------------------------------
In stationary Gaussian turbulence the incremental load factor is Gaussian with
std sigma_n (turbulence.py, quasi-steady). We synthesise a `hours`-long broad-band
Gaussian load-factor record delta_n ~ N(0, sigma_n^2) about the 1-g mean, sampled
at TWO turning points per characteristic period so a record contains ~2*f0*T
reversals. The characteristic frequency is the Dryden vertical PSD BREAK frequency:
the spectrum Phi_wg(Omega) rolls over at the spatial corner Omega = 1/L_w
(turbulence.dryden_psd_wg: the 1+(L_w Omega)^2 denominator), i.e. temporal
    f0 = V / (2*pi*L_w)                                        (Hz).
This is the defensible band-limit the turbulence module says is missing for N0:
turbulence.py notes the quasi-steady zero-crossing rate N0 DIVERGES (no high-freq
rolloff), so we do NOT use N0 -- we band-limit at the PSD corner f0, which is
finite and physically the frequency where gust energy concentrates. The RNG is
seeded (np.random.default_rng(SEED)); no wall-clock, fully reproducible.

--- 3. Stress transfer ---------------------------------------------------------
structures.compute_structures returns the PLA extreme-fibre root bending stress at
a given load factor; the beam is linear so sigma(n) = sigma(3.5) * n / 3.5. We
call it ONCE at n = 3.5 and scale -- no duplicated stress relation.

--- 4. S-N curve for printed PLA (Basquin) -------------------------------------
Ezeh & Susmel, "On the fatigue strength of 3D-printed polylactide (PLA)",
Additive Manufacturing 22 (2018) 528-536. From a statistical re-analysis of the
FDM-PLA fatigue literature they give a REFERENCE fully-reversed (R = -1) S-N curve:
    negative inverse slope  k     = 5.5,
    endurance limit at N_A = 2e6  = 0.10 * UTS   (95% probability of survival),
so, with S expressed as the R=-1 stress amplitude sigma_ar,
    N_f(sigma_ar) = N_A * (sigma_A / sigma_ar)^k ,   sigma_A = 0.10 * UTS .
Equivalently in Basquin form sigma_ar = sigma_f' * N_f^b with
    b = -1/k = -0.1818 ,   sigma_f' = sigma_A * N_A^(1/k) = 0.10*UTS*(2e6)^(1/5.5)
             ~= 1.40 * UTS   (fatigue-strength coeff ~ true fracture strength; sane).
Because this curve is measured on AS-PRINTED specimens it ALREADY embeds the FDM
interlayer knockdown -- no extra factor is applied. Consistency check with
structures.FDM_STRENGTH_KNOCKDOWN (0.55): the 2e6-cycle endurance 0.10*UTS ~ 4 MPa
sits far below the static FDM-knocked allowable 0.55*yield ~ 22 MPa, i.e. at high
cycle counts fatigue -- not static strength -- governs, as expected. No sharp
polymer endurance knee is imposed (polymers rarely show one); the power law is
extrapolated below sigma_A, which is conservative for high-cycle life.

Mean-stress correction (Goodman). Gust cycles ride on the tensile 1-g root stress,
so each cycle has a positive mean. The Goodman line maps a (sigma_a, sigma_m) cycle
to its equivalent R=-1 amplitude
    sigma_ar = sigma_a / (1 - sigma_m / UTS)          (tensile mean only),
and sigma_ar = sigma_a for a compressive mean (no life credit -- conservative).

--- 5. Miner's rule ------------------------------------------------------------
Palmgren-Miner linear damage over the rainflow bins,
    D = sum_i  n_i / N_f(sigma_ar,i) ,   life = 1 / (D per hour).

Worked numeric example (in the docstrings/tests):
    UTS = 40 MPa -> sigma_A = 4 MPa. A constant-amplitude fully-reversed cycle of
    amplitude sigma_a = 2 MPa (mean 0 -> Goodman no-op) has
        N_f = 2e6 * (4/2)^5.5 = 2e6 * 45.25 = 9.05e7 cycles;
    100 such cycles give D = 100 / 9.05e7 = 1.10e-6  (validated in test_fatigue).

References: ASTM E1049-85 (Standard Practices for Cycle Counting in Fatigue
Analysis), sec. 5.4.4; Downing & Socie, Int. J. Fatigue 4 (1982) 31-40; Ezeh &
Susmel, Additive Manufacturing 22 (2018) 528-536; Miner, J. Appl. Mech. 12 (1945)
A159; Goodman, "Mechanics Applied to Engineering" (1899); Dryden gust spectrum
per turbulence.py (MIL-HDBK-1797; Hoblit, "Gust Loads on Aircraft", AIAA 1988).
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from . import structures, turbulence
from .config import DesignInputs, DesignVars
from .mission import Result

# --- Printed-PLA reference S-N (Ezeh & Susmel 2018) -----------------------------
PLA_SN_NEG_INV_SLOPE_K = 5.5      # negative inverse slope of the R=-1 reference curve
PLA_SN_ENDURANCE_FRAC_UTS = 0.10  # endurance limit at N_A cycles = 10% of UTS (P_s=95%)
PLA_SN_N_ENDURANCE = 2.0e6        # reference (endurance) cycle count N_A
PLA_SN_BASQUIN_B = -1.0 / PLA_SN_NEG_INV_SLOPE_K   # = -0.1818 (Basquin exponent b)

from .loadcases import MANOEUVRE_LIMIT_N as LOAD_LIMIT_REF   # structures.py's reference n
# (was a literal 3.5: the S-N damage sums scale as sigma(n) = sigma(ref) * n / ref, so a
#  reference that stopped matching structures.py would silently rescale every cycle.)
SEED = 20260719                   # fixed RNG seed (session date) -> reproducible spectra


# ------------------------------------------------------------------------------
# 1. Rainflow cycle counting (ASTM E1049-85, three-point / Downing-Socie 1982)
# ------------------------------------------------------------------------------
def _reversals(series):
    """Yield (index, value) turning points of `series`, INCLUDING both endpoints.

    A turning point is a local extremum (the derivative changes sign); flat runs
    (equal consecutive values) are skipped. Endpoints are always reversals so no
    load is lost. This is the peak/valley reduction that precedes ASTM E1049 counting.
    """
    series = list(series)
    if len(series) < 2:
        if series:
            yield 0, series[0]
        return
    x_last, x = series[0], series[1]
    d_last = x - x_last
    yield 0, x_last
    idx = 1
    for x_next in series[2:]:
        if x_next == x:            # flat -> not a turning point
            continue
        d_next = x_next - x
        if d_last * d_next < 0:    # slope reversed -> x is an extremum
            yield idx, x
        x_last, x = x, x_next
        d_last = d_next
        idx += 1
    yield idx, x                   # last point is always a reversal


def rainflow_cycles(series) -> list[tuple[float, float, float]]:
    """Rainflow-count a load/stress history -> list of (range, mean, count).

    ASTM E1049-85 sec. 5.4.4 three-point method (Downing & Socie 1982): scanning the
    turning points, whenever the newest range X is >= the preceding range Y, Y is
    extracted as a cycle (count 1.0 if interior, 0.5 if it involves the very first
    point), the interior points are discarded, and scanning continues; leftover
    reversals are counted as half cycles. `count` is 0.5 or 1.0.

    Reproduces the ASTM E1049 / `rainflow`-package reference vector exactly
    (see module docstring and test_fatigue.test_rainflow_astm_e1049).
    """
    pts: deque = deque()
    out: list[tuple[float, float, float]] = []

    def _emit(p1, p2, count):
        rng = abs(p1[1] - p2[1])
        mean = 0.5 * (p1[1] + p2[1])
        out.append((rng, mean, count))

    for point in _reversals(series):
        pts.append(point)
        while len(pts) >= 3:
            x1, x2, x3 = pts[-3][1], pts[-2][1], pts[-1][1]
            X = abs(x3 - x2)          # most recent range
            Y = abs(x2 - x1)          # preceding range
            if X < Y:                 # newest range smaller -> keep accumulating
                break
            if len(pts) == 3:         # Y uses the starting point -> half cycle
                _emit(pts[0], pts[1], 0.5)
                pts.popleft()
            else:                     # Y is a closed full cycle -> remove its interior
                _emit(pts[-3], pts[-2], 1.0)
                last = pts.pop()
                pts.pop()
                pts.pop()
                pts.append(last)
    while len(pts) > 1:               # remaining reversals -> half cycles
        _emit(pts[0], pts[1], 0.5)
        pts.popleft()
    return out


# ------------------------------------------------------------------------------
# 4. Printed-PLA S-N curve + Goodman mean-stress correction
# ------------------------------------------------------------------------------
def goodman_equivalent_amplitude(sigma_a: float, sigma_m: float, uts_MPa: float) -> float:
    """Equivalent fully-reversed (R=-1) amplitude of a (sigma_a, sigma_m) cycle.

    Goodman line: sigma_ar = sigma_a / (1 - sigma_m/UTS) for a TENSILE mean; a
    compressive mean gets no life credit (sigma_ar = sigma_a). A mean at/above UTS
    means static failure -> returns +inf (N_f -> 0).
    """
    if sigma_m <= 0.0:
        return sigma_a
    if sigma_m >= uts_MPa:
        return math.inf
    return sigma_a / (1.0 - sigma_m / uts_MPa)


def sn_cycles_to_failure(sigma_ar_MPa: float, uts_MPa: float) -> float:
    """Cycles to failure for a fully-reversed amplitude, Ezeh & Susmel (2018) curve.

    N_f = N_A * (sigma_A / sigma_ar)^k,  sigma_A = 0.10*UTS,  k = 5.5.
    Zero/negative amplitude -> +inf (no damage).
    """
    if sigma_ar_MPa <= 0.0:
        return math.inf
    if not math.isfinite(sigma_ar_MPa):
        return 0.0
    sigma_A = PLA_SN_ENDURANCE_FRAC_UTS * uts_MPa
    return PLA_SN_N_ENDURANCE * (sigma_A / sigma_ar_MPa) ** PLA_SN_NEG_INV_SLOPE_K


# ------------------------------------------------------------------------------
# 5. Miner's rule over rainflow bins
# ------------------------------------------------------------------------------
def miner_damage(cycles: list[tuple[float, float, float]], uts_MPa: float) -> dict:
    """Palmgren-Miner damage of a set of rainflow cycles (range, mean, count).

    For each cycle: amplitude = range/2, Goodman -> sigma_ar, N_f from the S-N curve,
    partial damage = count / N_f. Returns total damage, the per-bin breakdown, and
    the dominant (most-damaging) bin.
    """
    bins = []
    total = 0.0
    for rng, mean, count in cycles:
        sigma_a = 0.5 * rng
        sigma_ar = goodman_equivalent_amplitude(sigma_a, mean, uts_MPa)
        Nf = sn_cycles_to_failure(sigma_ar, uts_MPa)
        d = count / Nf if Nf > 0 else math.inf
        total += d
        bins.append({
            "range_MPa": rng, "mean_MPa": mean, "count": count,
            "amplitude_MPa": sigma_a, "sigma_ar_MPa": sigma_ar,
            "N_f": Nf, "damage": d,
        })
    dominant = max(bins, key=lambda b: b["damage"]) if bins else None
    return {"damage": total, "bins": bins, "dominant_bin": dominant}


# ------------------------------------------------------------------------------
# 2+3. Gust load spectrum -> root-stress history
# ------------------------------------------------------------------------------
def gust_stress_history(dv: DesignVars, inp: DesignInputs, res: Result,
                        severity: str = "moderate", hours: float = 1.0,
                        seed: int = SEED, height_agl_m: float = 30.0,
                        sigma_w_ms: float | None = None,
                        alleviation: str = "quasi_steady") -> tuple[np.ndarray, dict]:
    """Synthesise a `hours`-long PLA root-stress history from the Dryden gust spectrum.

    Returns (stress_MPa array, meta). meta carries sigma_n, L_w, V, the characteristic
    (band-limit) frequency f0 = V/(2*pi*L_w), the 1-g and 3.5-g reference stresses,
    and the number of turning points. Seeded, reproducible.
    """
    loads = turbulence.continuous_turbulence_loads(
        dv, inp, res, severity=severity, sigma_w_ms=sigma_w_ms,
        height_agl_m=height_agl_m, load_limit=LOAD_LIMIT_REF)
    # [2026-08-28] WHICH sigma_n drives fatigue is a MODEL-FORM choice with a huge
    # consequence, and it used to be made silently. turbulence.py returns two:
    #   sigma_n          quasi-steady, NO gust alleviation      (conservative bound)
    #   sigma_n_dynamic  plunge-alleviated transfer function    (standard practice)
    # They differ by ~2.1x here, and fatigue damage goes as stress^k with k = 5.5,
    # so the LIFE differs by ~2.1^5.5 = 58x. Reporting one number from an unstated
    # choice with a 58x band behind it is not a fatigue answer.
    #
    # Neither bound is simply "right". Continuous-turbulence practice (Hoblit; FAR
    # 25.341(b)) uses the full transfer function, i.e. the alleviated value — but
    # THIS module's alleviation is plunge-only and turbulence.py itself records that
    # its high-frequency end lacks a Sears rolloff, so the dynamic value is not
    # finished either. So both are computed and the band is reported; the caller
    # picks, and the default stays on the CONSERVATIVE bound so nothing silently
    # gets easier.
    sigma_n_qs = loads["sigma_n"]
    sigma_n_dyn = loads.get("sigma_n_dynamic", sigma_n_qs)
    sigma_n = sigma_n_qs if alleviation not in ("dynamic", "alleviated") else sigma_n_dyn
    L_w = loads["scale_length_Lw_m"]
    V = inp.mission.cruise_speed_ms

    # Stress-per-g from the beam model (called ONCE at n=3.5, then scaled linearly).
    sigma_3p5 = structures.compute_structures(
        dv, inp, res, load_factor=LOAD_LIMIT_REF).root_bending_stress_MPa
    sigma_per_g = sigma_3p5 / LOAD_LIMIT_REF        # MPa per unit load factor

    # Characteristic frequency = Dryden PSD break frequency (module docstring).
    f0 = V / (2.0 * math.pi * L_w)
    n_turn = max(4, int(round(2.0 * f0 * 3600.0 * hours)))   # 2 reversals / period

    rng = np.random.default_rng(seed)
    delta_n = rng.normal(0.0, sigma_n, n_turn)      # Gaussian incremental load factor
    n_hist = 1.0 + delta_n                          # ride on the 1-g steady flight
    stress = sigma_per_g * n_hist                   # PLA root stress history (MPa)

    meta = {
        "severity": loads["severity"], "sigma_w_ms": loads["sigma_w_ms"],
        "sigma_n": sigma_n, "sigma_n_quasi_steady": sigma_n_qs,
        "sigma_n_dynamic": sigma_n_dyn, "alleviation": alleviation,
        "scale_length_Lw_m": L_w, "cruise_speed_ms": V,
        "char_frequency_Hz": f0, "n_turning_points": n_turn, "hours": hours,
        "sigma_root_1g_MPa": sigma_per_g, "sigma_root_3p5g_MPa": sigma_3p5,
        "sigma_per_g_MPa": sigma_per_g,
    }
    return stress, meta


def _life_band(dv, inp, res, severity, hours, seed, height_agl_m, uts, sigma_w_ms, current):
    """Life under the OTHER gust-alleviation assumption, so the spread is visible.

    Returns (life_conservative_h, life_alleviated_h). The pair is the model-form
    band on this estimate; it dwarfs every other uncertainty here because damage
    goes as stress^5.5.
    """
    out = {}
    for tag in ("quasi_steady", "dynamic"):
        st, _m = gust_stress_history(dv, inp, res, severity=severity, hours=hours,
                                     seed=seed, height_agl_m=height_agl_m,
                                     sigma_w_ms=sigma_w_ms, alleviation=tag)
        d = miner_damage(rainflow_cycles(st), uts)["damage"]
        out[tag] = (1.0 / (d / hours)) if d > 0 else float("inf")
    lo, hi = out["quasi_steady"], out["dynamic"]
    return {"conservative_quasi_steady_h": lo, "alleviated_dynamic_h": hi,
            "spread_factor": (hi / lo) if lo > 0 else float("inf"),
            "note": ("the truth lies between: quasi-steady omits the plunge relief the "
                     "aircraft actually gets, while the dynamic value's high-frequency "
                     "end lacks a Sears rolloff. Resolving it needs proper unsteady "
                     "gust aero, not a choice of default.")}


def fatigue_life(dv: DesignVars, inp: DesignInputs, res: Result,
                 severity: str = "moderate", hours: float = 1.0, seed: int = SEED,
                 height_agl_m: float = 30.0, uts_MPa: float | None = None,
                 sigma_w_ms: float | None = None,
                 alleviation: str = "quasi_steady", with_band: bool = True) -> dict:
    """Full fatigue-life estimate of the PLA wing root under continuous turbulence.

    `alleviation` selects which gust-to-load transfer the spectrum uses:
      "quasi_steady" (default, CONSERVATIVE) - no plunge alleviation
      "dynamic"                              - plunge-alleviated (standard practice)
    With `with_band` the OTHER bound is also computed and returned as
    life_hours_band, because the two differ by ~58x here (stress ratio ~2.1 raised
    to the S-N slope 5.5) and a single number hides a model-form spread that is far
    larger than any other uncertainty in this estimate.

    uts_MPa defaults to the config PLA strength (inp.material.yield_strength_MPa) as a
    conservative ultimate proxy -- printed PLA is brittle (ultimate ~ yield) and this
    keeps the fatigue module on the SAME material spec as structures.py. Ezeh &
    Susmel's own datasets used UTS ~ 58.5 MPa (Letcher 2014), so 40 MPa is conservative.

    Returns damage/hour, life_hours, the dominant rainflow bin, cycle counts, the
    spectrum meta, and a method/references block.
    """
    uts = float(inp.material.yield_strength_MPa) if uts_MPa is None else float(uts_MPa)

    stress, meta = gust_stress_history(
        dv, inp, res, severity=severity, hours=hours, seed=seed,
        height_agl_m=height_agl_m, sigma_w_ms=sigma_w_ms, alleviation=alleviation)
    cycles = rainflow_cycles(stress)
    dmg = miner_damage(cycles, uts)

    n_cycles = sum(c[2] for c in cycles)
    damage_per_hour = dmg["damage"] / hours if hours > 0 else math.inf
    life_hours = (1.0 / damage_per_hour) if damage_per_hour > 0 else math.inf

    return {
        "severity": meta["severity"],
        "uts_MPa": uts,
        "sn_endurance_MPa": PLA_SN_ENDURANCE_FRAC_UTS * uts,
        "sn_neg_inverse_slope_k": PLA_SN_NEG_INV_SLOPE_K,
        "sigma_n": meta["sigma_n"],
        "char_frequency_Hz": meta["char_frequency_Hz"],
        "sigma_root_1g_MPa": meta["sigma_root_1g_MPa"],
        "sigma_root_3p5g_MPa": meta["sigma_root_3p5g_MPa"],
        "n_cycles_per_hour": n_cycles / hours if hours > 0 else 0.0,
        "damage_per_hour": damage_per_hour,
        "life_hours": life_hours,
        "alleviation": alleviation,
        "life_hours_band": _life_band(dv, inp, res, severity, hours, seed,
                                      height_agl_m, uts, sigma_w_ms, alleviation)
        if with_band else None,
        "life_years_at_1000h_per_yr": life_hours / 1000.0,
        "dominant_bin": dmg["dominant_bin"],
        "n_rainflow_bins": len(cycles),
        "spectrum": meta,
        "method": "Dryden gust spectrum (turbulence.py) -> linear stress-per-g "
                  "(structures.py) -> ASTM E1049-85 rainflow -> Goodman mean-stress "
                  "-> Ezeh-Susmel printed-PLA S-N -> Palmgren-Miner damage.",
        "references": "ASTM E1049-85 sec.5.4.4; Downing & Socie, Int.J.Fatigue 4 "
                      "(1982) 31; Ezeh & Susmel, Additive Manufacturing 22 (2018) 528; "
                      "Miner, J.Appl.Mech. 12 (1945) A159; Goodman (1899).",
    }
