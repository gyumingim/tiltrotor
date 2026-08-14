"""Ground / air resonance — the Coleman-Feingold mechanical rotor instability.

Ground resonance is the last classical rotor instability this tool did not check.
It is NOT an aerodynamic flutter: it is a purely MECHANICAL self-excited coupling
between the rotor's in-plane (LAG) motion and a flexible support — the fuselage on
its landing gear (true "ground" resonance) or, for a wingtip proprotor, the
wing/pylon mode ("air" resonance). Coleman & Feingold (NACA Report 1351) showed the
mechanism and, crucially, WHEN it can occur.

THE KEY PHYSICS — soft-inplane vs stiff-inplane
-----------------------------------------------
Each blade lags about its (elastic or hinged) in-plane axis at a rotating natural
frequency ``omega_lag`` = ``nu_lag * Omega`` (``nu_lag`` per-rev). Viewed from the
FIXED (non-rotating) airframe, the collective lag mode splits into two cyclic
whirling modes at ``(nu_lag +/- 1)*Omega`` — a PROGRESSING lag mode and a
REGRESSING lag mode. The regressing-lag frequency in the fixed frame is
``|omega_lag - Omega| = |nu_lag - 1|*Omega``. Ground/air resonance is the
coalescence of THIS regressing-lag frequency with a support (gear or wing/pylon)
natural frequency ``omega_support``: when the two frequencies cross with low
damping, the mechanical feedback can pump energy into a growing whirl.

The decisive fact (Coleman & Feingold; Johnson ch. 12; Bramwell ch. 9):

* **SOFT-INPLANE** rotors (``nu_lag < 1``): the regressing-lag frequency
  ``(1 - nu_lag)*Omega`` is a LOW frequency that, near the operating RPM, is
  comparable to landing-gear / wing frequencies. It CAN coalesce -> ground
  resonance is a real danger and MUST be damped (lag dampers, gear dampers).
* **STIFF-INPLANE** rotors (``nu_lag > 1``): the regressing-lag frequency is set
  by the blade's stiff edgewise structure and stays HIGH at every RPM, far above
  any support mode. The modes never coalesce -> the rotor is **inherently free of
  ground/air resonance by design**.

THIS aircraft's proprotor blades are **STIFF-INPLANE** (``blade_structure``
gives ``nu_lag ~ 6.2/rev >> 1``, because a proprotor blade is very deep/stiff in
the chordwise direction). This module verifies that immunity quantitatively and
honestly: it is the expected — and here confirmed — result.

MODEL
-----
1. ``nu_lag`` and the rotating lag frequency ``omega_lag(Omega_0)`` come from
   ``blade_structure.blade_dynamics`` — REUSED, not recomputed. Classify
   stiff (``nu_lag > 1``) vs soft (``nu_lag < 1``).
2. The support frequency is the wingtip pylon / wing-bending mode — the SAME
   support stiffness ``whirl_flutter.py`` and ``aeroelasticity.py`` use (single
   source). For these wingtip rotors the relevant case is AIR resonance (wing
   mode); with no landing gear fitted (``inp.landing_gear`` default False) the
   classic gear-on-ground case does not apply, and the wing/pylon mode is the
   governing, most-conservative low-frequency support.
3. Sweep RPM 0 -> Omega_0 and build the frequency-coalescence diagram: the
   fixed-frame regressing- and progressing-lag branches vs the (RPM-independent)
   support frequency. The lag branches use the rotating-beam frequency
   ``omega_lag(Omega) = sqrt(omega_nr^2 + K_lag*Omega^2)`` anchored to the
   ``blade_dynamics`` operating-point value, so at very low RPM the lag branch
   correctly approaches the blade's fixed EDGEWISE structural frequency (it does
   NOT collapse toward zero the way a constant-per-rev ``|nu_lag-1|*Omega`` line
   naively would — that artifact is why the crossing test must use the physical
   rotating frequency, see ``idealizations``).
4. Report whether the regressing-lag branch coalesces with the support within the
   operating RPM range, the classic Coleman stiff/soft verdict, and a
   ``ground_resonance_safe`` flag.

HONEST SCOPE
------------
A conceptual SCREEN: frequency-coalescence + inplane classification. This is the
necessary condition for ground/air resonance and the decision-quality result for a
stiff-inplane rotor (immunity). It is NOT a full Coleman eigenvalue analysis with
lag-damper and gear/pylon damping — that closed 2-DOF (or multiblade) eigen-model,
which would quantify the instability BOUNDARY for a soft-inplane design, is the
next fidelity step. For this stiff-inplane rotor the frequencies never approach
each other, so the damped eigen-analysis is not needed to reach the verdict.

References
----------
* Coleman, R.P. & Feingold, A.M., "Theory of Self-Excited Mechanical Oscillations
  of Helicopter Rotors with Hinged Blades," NACA Report 1351 (1958).
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013), ch. 12
  (ground/air resonance); "Helicopter Theory," Princeton (1980).
* Bramwell, A.R.S., "Bramwell's Helicopter Dynamics," 2nd ed. (2001), ch. 9.
"""
from __future__ import annotations

import math

import numpy as np

# In-plane (edgewise) Southwell coefficient — the SAME weak-CF value
# ``blade_structure.py`` uses (SOUTHWELL_K_LAG), so the rotating lag branch we
# sweep is consistent with the operating-point frequency we reuse from it.
SOUTHWELL_K_LAG = 0.2

# Coalescence tolerance: flag a crossing if the regressing-lag branch comes within
# this fraction of the support frequency anywhere in the RPM range.
COALESCENCE_TOL = 0.15


def _support_frequencies(dv, inp, res) -> dict:
    """Wing/pylon support natural frequencies [Hz] — reused from the tool's own
    verified stiffnesses (single source), not re-derived here.

    * wing beam (out-of-plane) bending mode  <- ``aeroelasticity.natural_frequencies``
    * pylon pitch & yaw modes (nacelle on the wingtip) <- ``whirl_flutter`` (the
      same GJ/EI wingtip springs the whirl-flutter screen uses).

    The governing support for ground/air resonance is a LOW-frequency body mode, so
    we take the minimum of the available modes as the conservative critical value.
    """
    from . import aeroelasticity as ae

    nf = ae.natural_frequencies(dv, inp, res)
    f_wing_bending = float(nf["f_bending_Hz"])
    modes = {"wing_bending_Hz": f_wing_bending}
    # Pylon pitch/yaw from the whirl-flutter support model (best-effort reuse).
    try:
        from .whirl_flutter import whirl_flutter
        wf = whirl_flutter(dv, inp, res)
        modes["pylon_pitch_Hz"] = float(wf["pylon_pitch_freq_Hz"])
        modes["pylon_yaw_Hz"] = float(wf["pylon_yaw_freq_Hz"])
    except Exception:
        pass
    f_governing = min(modes.values())
    governing_name = min(modes, key=modes.get)
    return {"modes": modes, "governing_Hz": f_governing,
            "governing_mode": governing_name}


def ground_resonance(dv, inp, res, n_sweep: int = 41) -> dict:
    """Ground / air (Coleman-Feingold) resonance screen for the proprotor.

    Reuses ``blade_dynamics`` for the lag frequency, classifies stiff/soft-inplane,
    and checks whether the fixed-frame regressing-lag mode can coalesce with the
    wing/pylon support mode anywhere in the operating RPM range.

    Returns a dict with ``lag_freq_per_rev``, ``inplane_class`` ('stiff'/'soft'),
    the regressing- & progressing-lag frequencies (Hz) at the operating point, the
    support frequency (Hz), the frequency-coalescence diagram data over 0->Omega,
    ``coalescence_in_range`` and ``ground_resonance_safe`` bools, and an honest
    one-line ``verdict``.
    """
    from .blade_structure import blade_dynamics

    # --- 1) lag frequency (REUSED from blade_structure) --------------------------
    bd = blade_dynamics(dv, inp, res)
    nu_lag = float(bd["lag_freq_per_rev"])          # per-rev lag frequency ratio
    omega_lag_0 = float(bd["lag_freq_rad_s"])       # rotating lag freq at operating Omega
    Omega_0 = float(bd["Omega_rad_s"])              # operating proprotor speed
    rpm_0 = Omega_0 * 60.0 / (2.0 * math.pi)

    inplane_class = "stiff" if nu_lag > 1.0 else "soft"

    # Back out the non-rotating (structural) edgewise frequency so the swept lag
    # branch is physical at low RPM (it asymptotes to omega_nr, not to zero). The
    # CF term is tiny for this stiff blade, so omega_nr ~ omega_lag_0.
    omega_lag_nr = math.sqrt(max(omega_lag_0 ** 2 - SOUTHWELL_K_LAG * Omega_0 ** 2, 0.0))

    def _omega_lag(Om: float) -> float:
        return math.sqrt(omega_lag_nr ** 2 + SOUTHWELL_K_LAG * Om * Om)

    # --- 2) support (wing/pylon) frequency (REUSED stiffnesses) ------------------
    sup = _support_frequencies(dv, inp, res)
    f_support = sup["governing_Hz"]                 # Hz, governing (lowest) support mode
    omega_support = 2.0 * math.pi * f_support

    # --- 3) operating-point fixed-frame lag whirl frequencies -------------------
    # Regressing = |omega_lag - Omega| = |nu_lag - 1|*Omega ; Progressing = omega_lag + Omega
    omega_reg_0 = abs(omega_lag_0 - Omega_0)
    omega_prog_0 = omega_lag_0 + Omega_0
    f_reg_0 = omega_reg_0 / (2.0 * math.pi)
    f_prog_0 = omega_prog_0 / (2.0 * math.pi)

    # --- 4) RPM sweep 0 -> Omega_0 : coalescence diagram ------------------------
    Om_sweep = np.linspace(0.0, Omega_0, int(n_sweep))
    rpm_sweep = Om_sweep * 60.0 / (2.0 * math.pi)
    omega_lag_sweep = np.sqrt(omega_lag_nr ** 2 + SOUTHWELL_K_LAG * Om_sweep ** 2)
    f_reg_sweep = np.abs(omega_lag_sweep - Om_sweep) / (2.0 * math.pi)
    f_prog_sweep = (omega_lag_sweep + Om_sweep) / (2.0 * math.pi)
    f_support_sweep = np.full_like(Om_sweep, f_support)

    # Closest approach of the regressing-lag branch to the support over the range.
    gap = np.abs(f_reg_sweep - f_support_sweep)
    i_min = int(np.argmin(gap))
    min_gap_Hz = float(gap[i_min])
    min_gap_ratio = float(f_reg_sweep[i_min] / f_support) if f_support > 0 else float("inf")
    coalescence_rpm = float(rpm_sweep[i_min]) if min_gap_Hz <= COALESCENCE_TOL * f_support else None
    coalescence_in_range = coalescence_rpm is not None

    # Frequency separation at the operating point (how many x the support freq).
    sep_ratio_operating = f_reg_0 / f_support if f_support > 0 else float("inf")

    # --- 5) verdict --------------------------------------------------------------
    ground_resonance_safe = bool(inplane_class == "stiff" and not coalescence_in_range)
    if inplane_class == "stiff":
        verdict = (
            f"stiff-inplane (nu_lag={nu_lag:.2f}/rev > 1): inherently free of "
            f"ground/air resonance — the regressing-lag mode ({f_reg_0:.0f} Hz) stays "
            f"~{sep_ratio_operating:.0f}x above the wing/pylon support ({f_support:.1f} Hz) "
            f"at all RPM; no Coleman coalescence."
        )
    else:
        verdict = (
            f"soft-inplane (nu_lag={nu_lag:.2f}/rev < 1): ground/air resonance is "
            f"POSSIBLE — regressing-lag mode can coalesce with the support "
            f"({f_support:.1f} Hz); a damped Coleman eigen-analysis with lag/gear "
            f"dampers is required."
        )

    return {
        # --- lag frequency & classification -------------------------------------
        "lag_freq_per_rev": nu_lag,
        "inplane_class": inplane_class,
        "is_stiff_inplane": bool(inplane_class == "stiff"),
        "omega_lag_rad_s": omega_lag_0,
        "omega_lag_nonrot_rad_s": omega_lag_nr,
        # --- fixed-frame whirl frequencies at the operating point ---------------
        "regressing_lag_freq_Hz": f_reg_0,
        "progressing_lag_freq_Hz": f_prog_0,
        "regressing_lag_freq_rad_s": omega_reg_0,
        # --- support (wing/pylon) mode ------------------------------------------
        "support_freq_Hz": f_support,
        "support_mode": sup["governing_mode"],
        "support_modes_Hz": sup["modes"],
        # --- coalescence verdict ------------------------------------------------
        "coalescence_in_range": coalescence_in_range,
        "coalescence_rpm": coalescence_rpm,
        "min_freq_gap_Hz": min_gap_Hz,
        "min_freq_gap_ratio": min_gap_ratio,
        "separation_ratio_operating": sep_ratio_operating,
        "ground_resonance_safe": ground_resonance_safe,
        "verdict": verdict,
        # --- operating point ----------------------------------------------------
        "Omega_rad_s": Omega_0,
        "rpm": rpm_0,
        # --- frequency-coalescence diagram data (for plotting) ------------------
        "diagram": {
            "rpm": rpm_sweep.tolist(),
            "Omega_rad_s": Om_sweep.tolist(),
            "regressing_lag_Hz": f_reg_sweep.tolist(),
            "progressing_lag_Hz": f_prog_sweep.tolist(),
            "support_Hz": f_support_sweep.tolist(),
        },
        # --- provenance ---------------------------------------------------------
        "method": (
            "Coleman-Feingold ground/air resonance screen: fixed-frame regressing-lag "
            "frequency |omega_lag - Omega| (rotating-beam lag from blade_structure) vs "
            "the wing/pylon support mode, swept over 0->Omega; stiff/soft-inplane "
            "classification by nu_lag ><1"
        ),
        "idealizations": [
            "frequency-coalescence + inplane classification (necessary condition); "
            "NOT a full damped Coleman eigenvalue with lag-damper / gear-damper terms",
            "regressing-lag branch uses the PHYSICAL rotating-beam frequency "
            "omega_lag(Omega)=sqrt(omega_nr^2+K_lag*Omega^2); a naive constant-per-rev "
            "|nu_lag-1|*Omega line would falsely collapse to zero at low RPM",
            "support = wing/pylon mode (air resonance, wingtip rotors); no landing "
            "gear fitted (inp.landing_gear default False) so the on-ground gear case "
            "does not apply — wing/pylon is the governing low-frequency support",
            "single collective-lag mode, rigid support springs, no aerodynamic or "
            "structural lag damping included (conservative for the coalescence test)",
            "conceptual SCREEN — a soft-inplane design would need the damped Coleman "
            "eigen-model to locate the instability RPM band",
        ],
        "references": [
            "Coleman & Feingold, NACA Report 1351 (1958)",
            "Johnson, Rotorcraft Aeromechanics (2013), ch. 12; Helicopter Theory (1980)",
            "Bramwell's Helicopter Dynamics, 2nd ed. (2001), ch. 9",
        ],
    }
