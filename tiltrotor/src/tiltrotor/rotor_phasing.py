"""Tonal noise reduction by PHASING the rotors — a gain that costs no mass.

`acoustics.py` sums the four rotors' blade-passing tones as if they were independent
sources. They are not: four rotors turning at the same speed radiate at the same
blade-passing frequency, and what an observer hears is the COHERENT sum of four
pressure waves. That means the relative blade phase between rotors is a design
variable, and it is a purely software one — the flight controller already knows each
rotor's angular position, so holding a commanded phase offset costs nothing to build
and nothing to carry. LITERATURE_2020s.md records ~19 dB of first-harmonic reduction
from exactly this.

Model — an acoustic array factor over the REAL rotor layout
-----------------------------------------------------------
For rotors at positions r_i (the layout `layout.rotor_positions_m` already gives) and
an observer far away in direction n, the m-th blade-passing harmonic arrives from rotor
i with phase

    psi_i = m * phi_i  -  k_m * (n . r_i),     k_m = 2*pi*m*BPF / c

where phi_i is the commanded blade phase of rotor i (the m-th harmonic of a shaft phase
offset advances m times as fast). The array factor is the normalised coherent sum

    AF_m(n) = | sum_i exp(j*psi_i) | / N

and the tonal pressure is scaled by AF_m. AF = 1 is what `acoustics.py` assumes today
for the in-phase case; AF = 0 is complete cancellation of that harmonic in that
direction.

What the model says, once you look in the right direction
---------------------------------------------------------
Straight DOWN, every path length from a horizontal rotor plane is equal, so the array
factor collapses to |sum_i exp(j*m*phi_i)|/N — a geometric series. Spread the phases
evenly and it vanishes for every harmonic EXCEPT multiples of the rotor count. For four
rotors: the 1st, 2nd, 3rd, 5th, 6th, 7th tones null and the 4th and 8th do not. That is
an identity, independent of spacing and frequency, which is why the even spread is the
phasing worth commanding rather than something to search for.

Three things keep this honest:

* The null is limited by HARDWARE, not arithmetic. Residual amplitude spread and phase
  error leave a floor of order sqrt(eps^2 + delta^2); at 5% and 5 degrees that is ~0.10,
  about -20 dB — which is where the published ~19 dB comes from. Quoting the ideal
  "complete cancellation" would be quoting a number no rotor can hold.
* Energy is STEERED, not destroyed. At this spacing (about half a wavelength at the
  first BPF) the loudest direction anywhere in the lower hemisphere improves by only
  ~2 dB. `phasing_report` returns both, because reporting only the direction under the
  aircraft would be reporting the favourable one.
* Harmonics at multiples of N are untouched, so the tone does not disappear — its
  spectrum changes shape, moving energy up to the 4th harmonic.

Scope: far-field, point sources, equal amplitude, rotors coplanar. Good enough to size
the opportunity and to say which phasing to command; not a substitute for a real
acoustic prediction. `phase_error_sensitivity` shows how fast the benefit decays.
"""
from __future__ import annotations

import math

C_SOUND = 340.0


def _hemisphere(n_theta: int = 7, n_psi: int = 12):
    """Unit vectors over the lower hemisphere (where a ground observer stands)."""
    out = []
    for i in range(n_theta):
        # theta from straight down (0) to the horizon (pi/2)
        theta = (i + 0.5) * (math.pi / 2) / n_theta
        for j in range(n_psi):
            psi = 2.0 * math.pi * j / n_psi
            out.append((math.sin(theta) * math.cos(psi),
                        math.sin(theta) * math.sin(psi),
                        -math.cos(theta)))
    return out


def array_factor(positions, phases_rad, harmonic: int, bpf_hz: float,
                 direction) -> float:
    """Normalised coherent sum of N rotors at one harmonic, in one direction."""
    k = 2.0 * math.pi * harmonic * bpf_hz / C_SOUND
    re = im = 0.0
    for (x, y), ph in zip(positions, phases_rad):
        # rotors lie in a horizontal plane; z offset is not modelled here
        delay = k * (direction[0] * x + direction[1] * y)
        ang = harmonic * ph - delay
        re += math.cos(ang)
        im += math.sin(ang)
    n = max(1, len(positions))
    return math.hypot(re, im) / n


def worst_direction_af(positions, phases_rad, harmonic: int, bpf_hz: float,
                       dirs=None) -> float:
    dirs = dirs or _hemisphere()
    return max(array_factor(positions, phases_rad, harmonic, bpf_hz, d) for d in dirs)


def _weighted_worst(positions, phases_rad, bpf_hz: float, harmonics: int,
                    dirs) -> float:
    """Worst-direction level across harmonics, weighted 1/m as the tonal spectrum rolls
    off — so the optimiser is not driven by inaudible high harmonics."""
    total = 0.0
    for m in range(1, harmonics + 1):
        total += worst_direction_af(positions, phases_rad, m, bpf_hz, dirs) / m
    return total


DEFAULT_AMPLITUDE_MISMATCH = 0.05   # rotor-to-rotor thrust/tone amplitude spread
DEFAULT_PHASE_ERROR_DEG = 5.0       # how tightly the controller holds commanded phase


def even_spread_phases(n: int):
    """The exact solution, and it is worth stating as one.

    Directly BELOW a set of rotors lying in a horizontal plane every path length is
    equal, so the array factor there is just |sum_i exp(j*m*phi_i)|/N. With phases
    spread evenly, phi_i = 2*pi*i/N, that sum is a geometric series and vanishes for
    every harmonic m EXCEPT the multiples of N, where exp(j*2*pi*m*i/N) = 1 again and
    the rotors are back in phase. So:

        N evenly-phased rotors null every blade-passing harmonic below the aircraft
        except harmonics N, 2N, 3N ...

    For this four-rotor aircraft that means the 1st, 2nd, 3rd, 5th... tones cancel and
    the 4th does not. It is an identity, not a fit, and it does not depend on rotor
    spacing or frequency — which is why it is the phasing worth commanding.
    """
    return [2.0 * math.pi * i / n for i in range(n)]


def realistic_floor_af(amplitude_mismatch: float = DEFAULT_AMPLITUDE_MISMATCH,
                       phase_error_deg: float = DEFAULT_PHASE_ERROR_DEG) -> float:
    """What actually limits the null: the rotors are not identical.

    A perfect null needs equal amplitudes and exact phases. Residual amplitude spread
    `eps` and phase error `delta` leave a residual array factor of order
    sqrt(eps^2 + delta^2). At 5% amplitude spread and 5 degrees of phase error that is
    ~0.10, i.e. about -20 dB — which is where the published ~19 dB first-harmonic
    reduction comes from. The ideal-arithmetic answer of "complete cancellation" is
    not the number to quote.
    """
    d = math.radians(phase_error_deg)
    return max(1e-3, math.hypot(amplitude_mismatch, d))


def phasing_report(dv, inp, res, harmonics: int = 8,
                   amplitude_mismatch: float = DEFAULT_AMPLITUDE_MISMATCH,
                   phase_error_deg: float = DEFAULT_PHASE_ERROR_DEG) -> dict:
    """Command the even spread; report what it buys BELOW and what it costs elsewhere.

    Two directions are reported because they answer different questions and only one
    of them is good news:

      * below  — the overflight observer, the one a delivery aircraft actually annoys.
      * worst  — the loudest direction anywhere in the lower hemisphere.

    Phasing does not destroy acoustic energy at this rotor spacing; it STEERS it. The
    tone under the aircraft collapses, and the sides see about the same or slightly
    less. Reporting only the first would be quoting the favourable direction.
    """
    from .acoustics import acoustic_signature
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                         fuselage_dims_m, rotor_positions_m)

    sig = acoustic_signature(dv, inp, res)
    bpf = float(sig["bpf_hz"])
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    positions = rotor_positions_m(dv, fus_w)
    n = len(positions)
    phases = even_spread_phases(n)
    dirs = _hemisphere()
    down = (0.0, 0.0, -1.0)
    floor = realistic_floor_af(amplitude_mismatch, phase_error_deg)

    rows = []
    for m in range(1, harmonics + 1):
        b0 = array_factor(positions, [0.0] * n, m, bpf, down)
        b1 = array_factor(positions, phases, m, bpf, down)
        w0 = max(array_factor(positions, [0.0] * n, m, bpf, d) for d in dirs)
        w1 = max(array_factor(positions, phases, m, bpf, d) for d in dirs)
        b1_real = max(b1, floor * b0)          # the null cannot beat the hardware
        rows.append({
            "harmonic": m, "frequency_hz": m * bpf,
            "nulled_below": m % n != 0,
            "below_dB_ideal": 20.0 * math.log10(max(b1, 1e-6) / max(b0, 1e-6)),
            "below_dB_realistic": 20.0 * math.log10(b1_real / max(b0, 1e-6)),
            "worst_dB": 20.0 * math.log10(max(w1, 1e-9) / max(w0, 1e-9)),
        })
    first = rows[0]
    return {
        "bpf_hz": bpf, "n_rotors": n,
        "phases_deg": [round(math.degrees(p) % 360.0, 1) for p in phases],
        "rotor_spacing_m": _spacing(positions),
        "spacing_over_wavelength_first_bpf": _spacing(positions) * bpf / C_SOUND,
        "harmonics": rows,
        "first_harmonic_below_dB": first["below_dB_realistic"],
        "unnullable_harmonics": [r["harmonic"] for r in rows if not r["nulled_below"]],
        "realistic_floor_af": floor,
        "assumed_amplitude_mismatch": amplitude_mismatch,
        "assumed_phase_error_deg": phase_error_deg,
        "note": ("even blade phasing nulls every harmonic below the aircraft except "
                 "multiples of the rotor count; the limit is amplitude/phase matching, "
                 "not the arithmetic. Energy is steered, not destroyed: the loudest "
                 "direction is reported alongside."),
    }


def _spacing(positions) -> float:
    """Largest separation between rotor hubs — what sets the compactness ratio."""
    best = 0.0
    for i, (xi, yi) in enumerate(positions):
        for xj, yj in positions[i + 1:]:
            best = max(best, math.hypot(xi - xj, yi - yj))
    return best


def phase_error_sensitivity(dv, inp, res, errors_deg=(0.0, 5.0, 10.0, 20.0, 40.0),
                            harmonics: int = 5) -> dict:
    """How fast the benefit collapses when the controller cannot hold the phase.

    A reduction that needs perfect phase is not a reduction you can fly with. Each
    rotor's phase is perturbed by a fixed error applied in alternating sign — the
    worst-case coherent detuning for a given error magnitude, not an average.
    """
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                         fuselage_dims_m, rotor_positions_m)
    opt = optimise_phasing(dv, inp, res, harmonics=harmonics)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    positions = rotor_positions_m(dv, fus_w)
    dirs = _hemisphere()
    bpf = opt["bpf_hz"]
    base = _weighted_worst(positions, [0.0] * len(positions), bpf, harmonics, dirs)
    rows = []
    for e in errors_deg:
        ph = [math.radians(p) + math.radians(e) * (1 if i % 2 else -1)
              for i, p in enumerate(opt["phases_deg"])]
        val = _weighted_worst(positions, ph, bpf, harmonics, dirs)
        rows.append({"phase_error_deg": e,
                     "reduction_dB": 20.0 * math.log10(max(val, 1e-6) / max(base, 1e-6))})
    return {"rows": rows, "phases_deg": opt["phases_deg"],
            "note": "alternating-sign phase error: the worst case for a given magnitude"}
