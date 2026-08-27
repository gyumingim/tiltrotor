"""Configuration proportion gate — the disharmony a designer's eye catches.

WHY THIS EXISTS
---------------
Every component in this tool is sized from its own physics, and each of those
sizings is individually defensible:

  fuselage  <- internal volume (payload + battery + avionics) x packing margin
  tail      <- static-margin target via the tail-volume method
  boom_y    <- rotor-tip clearance past the fuselage side
  boom_len  <- rotor longitudinal separation + clearance

But **nothing ever checked whether the assembly is a coherent aircraft**. The
result (2026-08-07 audit) was six proportion violations at once, three of which
are real engineering deficiencies rather than matters of taste:

  1. V_H = 0.24 vs the 0.5-1.0 convention. The horizontal tail was sized ONLY
     for static margin, so it carries no explicit control-authority margin
     (rotation, trim across the CG range, gust/manoeuvre response).
  2. The fuselage box volume WAS the required internal volume. A real fuselage's
     external envelope is much larger than its usable volume (structure, systems
     routing, nose/tail taper, unusable corners) -> volumetric efficiency.
  3. boom_y sat EXACTLY on its own clearance lower bound. A design value equal
     to its constraint means nothing designed it - the constraint did.

Item 3 generalises. `bound_driven()` below flags ANY quantity that equals its own
lower bound, because that is the signature of a constraint being used as a design
value. It is the same defect class the sister project caught with its parameter
dependency graph, and it is cheap to detect once you look for it.

BANDS AND THEIR PROVENANCE
--------------------------
Bands are conceptual-design conventions, not physical laws. Each carries a tag:

  [convention] widely published design-textbook range (Raymer / Torenbeek / Roskam
               class ranges; tail-volume coefficients V_H 0.5-1.0, V_V 0.03-0.08)
  [geometry]   follows from the geometry itself, no citation needed
  [judgement]  our band, chosen and stated here so it can be argued with

A violation is NOT automatically a bug: a high-aspect-ratio sailplane legitimately
has a smaller tail-span ratio than a bizjet. The gate's job is to make the
designer look, and to force the reason into the report rather than leaving it
implicit. `strict=False` (default) reports; `strict=True` fails.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# ---------------------------------------------------------------- bands
# (lo, hi, tag, why)
BANDS = {
    "body_len_over_span": (0.45, 0.85, "convention",
        "fuselage+tail-boom length vs wingspan; below this the body reads as a pod "
        "hung under a wing, above it as a fuselage with stubby wings"),
    "pod_diam_over_root_chord": (0.55, 1.30, "judgement",
        "pod diameter vs wing root chord; a pod much thinner than the root chord "
        "gives a poor wing-body junction and leaves no room for carry-through, "
        "systems routing or access"),
    "htail_span_over_wing_span": (0.15, 0.42, "geometry",
        "horizontal-tail span vs wingspan. The floor is 0.15, not the 0.30 you see "
        "quoted for light aircraft, because this ratio is NOT a free choice: for a "
        "tail arm of f mean chords, b_h/b_w = sqrt(AR_h * V_H / (f * AR_w)), so it "
        "falls as 1/sqrt(wing AR). A 12-AR wing therefore carries a proportionally "
        "smaller tail BY GEOMETRY (sailplanes sit near 0.18) and quoting the "
        "light-aircraft band at it is simply the wrong yardstick. The things that "
        "are actually chosen - V_H and AR_htail - are checked separately"),
    "AR_htail": (3.5, 7.0, "convention",
        "horizontal-tail aspect ratio; 3-5 light aircraft, 5-7 sailplane/UAV"),
    "AR_vtail": (0.9, 2.0, "convention",
        "vertical-tail aspect ratio for this class"),
    "vtail_h_over_htail_span": (0.30, 0.60, "judgement",
        "fin height vs stabiliser span; outside this the empennage reads as "
        "mismatched (a tall fin on a small stabiliser, or vice versa)"),
    "V_H": (0.50, 1.00, "convention",
        "horizontal tail volume coefficient; the published range covers control "
        "authority, not just static stability"),
    "V_V": (0.03, 0.08, "convention",
        "vertical tail volume coefficient"),
    "tail_arm_over_body_len": (0.35, 0.60, "convention",
        "tail moment arm as a fraction of body length; empennage-sizing practice "
        "puts the horizontal-tail lever arm near 46% of fuselage length"),
    "fuselage_fineness": (4.5, 8.5, "convention",
        "length/diameter of the pod; the drag optimum for a body of revolution "
        "sits near 6-7 and real fuselages run 5-7"),
    "rotor_y_over_semispan": (0.20, 0.75, "judgement",
        "rotor lateral station; both ends are real - too far inboard leaves the "
        "outer wing bare and cuts roll authority, too far outboard moves pylon "
        "mass onto flexible wing and costs whirl-flutter margin"),
    "rotor_long_sep_over_diam": (1.00, 4.00, "convention",
        "front-to-rear rotor separation in rotor diameters; below ~1 diameter the "
        "rear rotor sits hard inside the front wake (published forward-flight "
        "thrust losses reach ~24%)"),
}


# ------------------------------------------------- knowingly accepted violations
# A ratio may sit outside its band on purpose. What is NOT acceptable is for that
# to happen silently, so an exception has to be written down here with its reason
# and its cost. Accepted violations still print (marked "ACC"); they just do not
# count against the ratchet. Anything not listed here and out of band is a finding.
ACCEPTED = {
    "V_H":
        "deliberate, and measured rather than assumed. V_H is now sized to hold the "
        "static-margin target against the TRUE neutral point — wing + tail MINUS the "
        "fuselage's destabilising Munk couple (2026-08-28), which raised it from "
        "0.231 to ~0.30. It still sits under the 0.5-1.0 convention, and that is "
        "correct here: the convention is carried by two drivers this aircraft does "
        "not have — takeoff rotation (a VTOL never rotates on a runway) and a wide "
        "CG range (measured travel 27 mm). Forcing V_H >= 0.50 on top was "
        "implemented and run (2026-08-07): MTOW +2.2%, cruise L/D 14.7 -> 13.8 "
        "(-6%), CAP 25.8 -> 34.6 — it made the handling WORSE, because this "
        "airframe's pitch is over-sensitive rather than under-damped. Paying 6% of "
        "cruise efficiency to chase a convention that does not apply, while "
        "degrading the very thing the convention protects, is not a trade worth "
        "making. Re-open if elevator authority against gusts is ever computed.",
    "pod_diam_over_root_chord":
        "deliberate. The pod is sized by what it must hold, and this airframe's "
        "payload is small next to an 11.5-AR wing, so a chord-proportional pod "
        "would be mostly empty air: widening it to the 0.55 floor adds ~20% pod "
        "wetted area for no useful volume. Nothing physical forces it either — the "
        "sd7037 root is only ~9% thick, so the carry-through fits the slim pod. "
        "Revisit if payload grows or if wing-body junction drag is ever measured.",
}


@dataclass
class Check:
    key: str
    value: float
    lo: float
    hi: float
    tag: str
    why: str
    note: str = ""

    @property
    def in_band(self) -> bool:
        return self.lo <= self.value <= self.hi

    @property
    def accepted(self) -> bool:
        return (not self.in_band) and self.key in ACCEPTED

    @property
    def ok(self) -> bool:
        """In band, or out of band for a written-down reason."""
        return self.in_band or self.accepted

    @property
    def verdict(self) -> str:
        if self.in_band:
            return "OK"
        if self.accepted:
            return "ACC"
        return "LOW" if self.value < self.lo else "HIGH"

    def line(self) -> str:
        mark = "  " if self.in_band else ("~~" if self.accepted else "!!")
        n = f"  <- {self.note}" if self.note else ""
        return (f"{mark} {self.key:<28} {self.value:7.3f}  band [{self.lo:.2f},{self.hi:.2f}]"
                f"  {self.verdict:<4} [{self.tag}]{n}")


def bound_driven(value: float, lower_bound: float, rel_tol: float = 1e-3) -> bool:
    """True when a design value is sitting on its own lower bound.

    This is the generic 'constraint used as a design value' detector. It does not
    prove a defect - sometimes the constraint really is binding and that is the
    right answer - but it does prove that *nothing else* chose the number, which
    is exactly what you want surfaced in a design review.
    """
    if lower_bound <= 0:
        return False
    return abs(value - lower_bound) <= rel_tol * max(abs(lower_bound), 1e-9)


def check(**values) -> list[Check]:
    """Build Check rows for whichever of the known ratios were supplied."""
    out = []
    for key, v in values.items():
        if key not in BANDS or v is None:
            continue
        lo, hi, tag, why = BANDS[key]
        out.append(Check(key, float(v), lo, hi, tag, why))
    return out


def report(checks: list[Check], strict: bool = False, title: str = "CONFIGURATION PROPORTIONS") -> tuple[str, bool]:
    """Render the table. Returns (text, passed)."""
    bad = [c for c in checks if not c.ok]
    acc = [c for c in checks if c.accepted]
    lines = [title, "=" * 78]
    for c in checks:
        lines.append(c.line())
    lines.append("-" * 78)
    if bad:
        lines.append(f"{len(bad)} of {len(checks)} out of band with NO stated reason:")
        for c in bad:
            lines.append(f"   {c.key}: {c.why}")
        lines.append("A band violation is a prompt to justify, not proof of a bug -")
        lines.append("but the justification belongs here, not in silence: add it to")
        lines.append("proportions.ACCEPTED with its reason and its cost, or fix it.")
    else:
        lines.append(f"{len(checks) - len(acc)} of {len(checks)} inside band, "
                     f"{len(acc)} accepted with reason, 0 unexplained")
    for c in acc:
        lines.append(f"   ACCEPTED {c.key} = {c.value:.3f}: {ACCEPTED[c.key]}")
    passed = (not bad) if strict else True
    return "\n".join(lines), passed


def from_layout(lay, dv, *, body_len_mm: float | None = None) -> list[Check]:
    """Build the standard check set straight from a computed Layout + DesignVars.

    body_len_mm: nose-to-tail body length. Defaults to the pod length, which
    UNDER-reports for a tail-carrying body whose boom runs aft of the pod, so the
    caller should pass the real value when it has one.
    """
    MM = 1000.0
    span_mm = dv.span_m * MM
    taper = dv.taper
    S = dv.wing_area_m2
    c_root_mm = (2 * S / (dv.span_m * (1 + taper))) * MM
    pod_d_mm = 0.5 * (lay.fus_width_mm + lay.fus_height_mm)
    body_len = body_len_mm if body_len_mm else lay.fus_len_mm

    vals = {
        "body_len_over_span": body_len / span_mm,
        "pod_diam_over_root_chord": pod_d_mm / c_root_mm,
        "fuselage_fineness": lay.fus_len_mm / pod_d_mm,
        "rotor_y_over_semispan": lay.boom_y_mm / (span_mm / 2),
        "rotor_long_sep_over_diam": lay.rotor_long_sep_mm / (2 * lay.rotor_radius_mm),
    }
    t = getattr(lay, "tail", None)
    if t is not None:
        vals.update({
            "htail_span_over_wing_span": t.b_h_mm / span_mm,
            "vtail_h_over_htail_span": t.b_v_mm / t.b_h_mm,
            "V_H": t.V_H,
            "V_V": t.V_V,
            "tail_arm_over_body_len": t.arm_mm / body_len,
            "AR_htail": (t.b_h_mm ** 2) / (t.S_h_m2 * MM * MM),
            "AR_vtail": (t.b_v_mm ** 2) / (t.S_v_m2 * MM * MM),
        })
    return check(**vals)


if __name__ == "__main__":  # pragma: no cover - manual sanity run
    # The 2026-08-07 baseline, entered by hand so the module can be exercised
    # without building geometry. These are the numbers that triggered the audit.
    demo = check(
        body_len_over_span=0.766,
        pod_diam_over_root_chord=0.440,
        htail_span_over_wing_span=0.166,
        vtail_h_over_htail_span=0.853,
        V_H=0.237,
        V_V=0.040,
        tail_arm_over_body_len=0.72,
        fuselage_fineness=6.72,
        rotor_y_over_semispan=0.263,
        rotor_long_sep_over_diam=1.74,
    )
    text, ok = report(demo, title="CONFIGURATION PROPORTIONS - 2026-08-07 baseline")
    print(text)
    print()
    print("bound-driven check: boom_y vs its own clearance bound ->",
          bound_driven(223.0, 223.0))
