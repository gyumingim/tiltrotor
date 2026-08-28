"""Design-dossier PDF smoke test — run:
    .venv/Scripts/python.exe tests/test_dossier.py

No pytest dependency; plain asserts so it runs anywhere (mirrors tests/test_smoke.py).
The dossier aggregates every FAST/Docker-free discipline into one review-board PDF,
so this exercises the whole pipeline end-to-end and checks a valid PDF comes out.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_dossier_pdf():
    """The design dossier renders to a valid, non-trivial multi-page PDF."""
    from tiltrotor.dossier import build_dossier_pdf
    inp = DesignInputs()
    pdf = build_dossier_pdf(DV, inp, evaluate(DV, inp))
    assert isinstance(pdf, (bytes, bytearray)) and len(pdf) > 0   # non-empty bytes
    assert pdf[:4] == b"%PDF"                                     # valid PDF signature
    assert len(pdf) > 10000                                       # multi-page, has content


def test_dossier_scorecard_and_verdict():
    """The scorecard grades every discipline and yields an honest overall verdict."""
    from tiltrotor import dossier
    inp = DesignInputs()
    res = evaluate(DV, inp)
    D, _E = dossier._gather(DV, inp, res)
    rows, overall = dossier._scorecard(D, res)
    assert len(rows) == 8                              # one row per discipline
    assert overall in ("GO", "CAUTION", "NO-GO")       # a real, honest verdict
    for _disc, verdict, _basis in rows:
        assert verdict in ("GO", "CAUTION", "NO-GO", "N/A")
    # the newer disciplines are present and graded
    discs = {r[0] for r in rows}
    assert any("whirl flutter" in d.lower() for d in discs)
    assert any("conversion corridor" in d.lower() for d in discs)
    assert any("mission performance" in d.lower() for d in discs)
    # top recommendations are generated and non-empty
    recs = dossier._recommendations(D)
    assert isinstance(recs, list) and len(recs) >= 1
    assert all(isinstance(r, str) and r for r in recs)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
