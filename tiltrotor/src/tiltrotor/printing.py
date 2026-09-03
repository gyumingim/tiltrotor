"""3D-printing export: per-part watertight STL, auto-split to fit the print bed.

A 1.8 m aircraft can't print as one piece, so each part is exported as its own
watertight solid and — if it exceeds the bed — sliced into bed-sized spanwise
segments (glue/join after printing). Bought parts (motors) are excluded.
"""
from __future__ import annotations

import io
import math
import zipfile

import build123d as bd

from .solid import build_parts, export_stl_bytes

DEFAULT_BED_MM = 250.0
_BOUGHT = {"motors", "rotors", "gear_leg", "spar"}   # not printed — off-the-shelf


def _individual_solids(name: str, shape):
    """Split a part into its individual solid bodies (e.g. wing L/R, 2 booms)."""
    subs = list(shape.solids())
    if len(subs) <= 1:
        return [(name, shape)]
    return [(f"{name}{i+1}", s) for i, s in enumerate(subs)]


def _split_for_bed(sol, bed_mm: float):
    """Slice a solid along its longest axis into <= bed_mm segments (watertight)."""
    bb = sol.bounding_box()
    sizes = [bb.size.X, bb.size.Y, bb.size.Z]
    ai = int(max(range(3), key=lambda i: sizes[i]))
    span = sizes[ai]
    if span <= bed_mm:
        return [sol]
    n = math.ceil(span / bed_mm)
    lo = [bb.min.X, bb.min.Y, bb.min.Z][ai]
    seg = span / n
    big = max(sizes) * 2 + 10
    center0 = [bb.center().X, bb.center().Y, bb.center().Z]
    out = []
    for i in range(n):
        a = lo + i * seg
        center = list(center0)
        dims = [big, big, big]
        center[ai] = a + seg / 2
        dims[ai] = seg - 0.05          # tiny gap so cuts are clean
        slab = bd.Pos(*center) * bd.Box(*dims)
        piece = sol & slab
        # OCC's boolean can return None on a very thin end of a solid (measured
        # 2026-09-03 on a stabiliser tip that had grown a 0.8 mm Hoerner sliver). Retry
        # with the cut plane nudged by half a print layer -- the standard workaround for
        # a boolean that lands on a tangency -- and if that fails too, say so. Dropping
        # the segment silently would print an aircraft with a piece missing.
        if piece is None:
            center[ai] += 0.1
            piece = sol & (bd.Pos(*center) * bd.Box(*dims))
        if piece is None:
            raise RuntimeError(
                f"bed split failed: the boolean returned nothing for segment {i + 1}/{n} "
                f"of a {span:.0f} mm part along axis {'XYZ'[ai]} -- the solid probably "
                "has a sliver too thin for OCC at that station")
        if piece.volume > 1.0:
            out.append(piece)
    return out


def printable_parts(dv, inp, res, bed_mm: float = DEFAULT_BED_MM) -> dict:
    """{name: watertight solid} ready to print (split to the bed, motors excluded)."""
    result = {}
    for name, shape in build_parts(dv, inp, res).items():
        if name in _BOUGHT:
            continue
        for sub_name, sub in _individual_solids(name, shape):
            segs = _split_for_bed(sub, bed_mm)
            for gi, seg in enumerate(segs):
                key = sub_name if len(segs) == 1 else f"{sub_name}_seg{gi+1}of{len(segs)}"
                result[key] = seg
    return result


def print_fit_report(dv, inp, res, bed_mm: float = DEFAULT_BED_MM) -> list:
    """Per printable body: size, whether it fits the bed, segments needed."""
    rows = []
    for name, shape in build_parts(dv, inp, res).items():
        if name in _BOUGHT:
            continue
        for sub_name, sub in _individual_solids(name, shape):
            bb = sub.bounding_box()
            L, W, H = bb.size.X, bb.size.Y, bb.size.Z
            biggest = max(L, W, H)
            rows.append({"part": sub_name, "L": L, "W": W, "H": H,
                         "fits": biggest <= bed_mm,
                         "segments": max(1, math.ceil(biggest / bed_mm))})
    return rows


def export_parts_zip(dv, inp, res, bed_mm: float = DEFAULT_BED_MM) -> bytes:
    """ZIP of one watertight STL per printable body (bed-split)."""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for name, sol in printable_parts(dv, inp, res, bed_mm).items():
            z.writestr(f"{name}.stl", export_stl_bytes(sol))
        z.writestr("PRINT_NOTES.txt",
                   "각 STL은 워터타이트 단일 솔리드입니다. 베드를 넘는 부품은 _segN 으로 분할됨.\n"
                   "출력용 세그먼트는 연속 카본 스파를 먼저 넣고 에폭시로 영구 접착하세요.\n"
                   "동체에서 분리하는 날개는 8mm 카본 스파(30% chord), 3mm 후방 정렬핀,\n"
                   "아랫면 M3 볼트/황동 열삽입너트 순서로 체결합니다. 모터/프롭/전자부품은 구매품(미포함).\n"
                   f"기준 프린트베드: {bed_mm:.0f} mm.\n")
    return buf.getvalue()
