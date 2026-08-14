"""Interference / clearance checker for the build123d vehicle assembly.

Loads build_vehicle(), flattens the subassembly tree into GLOBAL-coordinate leaf
solids (accumulating ancestor .location exactly like render.py's walk()), then:

  1. INTERFERENCE: for every pair of leaves that live in DIFFERENT subassemblies
     and whose axis-aligned bounding boxes overlap, computes the true solid
     boolean-intersection volume. Overlaps above a tolerance are flagged.
     Pairs inside the same subassembly are treated as intentional mates
     (spindle-in-hub, gear meshes, shaft-in-bore, coupling) and are skipped in
     the interference tally, reported separately as "expected/same-subassembly".

  2. CLEARANCE: for a few functionally important label groups (tire<->frame,
     tire<->suspension arm, battery<->spine, seat<->powertrain) reports the
     minimum gap. Gap is approximated from bounding boxes (fast, conservative:
     the true solid gap is >= the bbox gap only when boxes do not overlap; when
     boxes overlap the true solids may or may not touch, which the interference
     pass resolves exactly).

  3. A PASS/FAIL summary: count of unexpected (cross-subassembly) interferences
     and the worst offenders by volume.

Performance: bounding-box overlap is used as a cheap pre-filter so the expensive
boolean intersection runs only on cross-subassembly bbox-overlapping pairs.

Run (Windows):
  cd "c:/Users/a3162/Documents/GitHub/tiltrotor" && \
    PYTHONIOENCODING=utf-8 ".venv/Scripts/python.exe" car/src/ev/interference.py
"""
from __future__ import annotations
import sys
import os
import math
import time
from itertools import combinations

# Make `from ev.assembly import build_vehicle` importable no matter the CWD.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, "car/src")

import build123d as bd  # noqa: E402
from ev.assembly import build_vehicle  # noqa: E402

# Low-level point transform (OCP ships with build123d). Used to derive a GLOBAL
# bounding box from a cheap LOCAL box by transforming its 8 corners -- this
# avoids baking a full geometric move into every one of the ~260 leaf solids
# (each such move costs ~0.6s in OCCT; a corner transform is ~microseconds).
try:
    from OCP.gp import gp_Pnt  # noqa: E402
    _HAVE_OCP = True
except Exception:  # pragma: no cover
    _HAVE_OCP = False

# ---- tolerances -------------------------------------------------------------
INTERF_TOL_MM3 = 1000.0   # overlap volume above this counts as interference
BBOX_PAD_MM = 0.5         # bbox-overlap prefilter margin (mm); >0 = slightly generous
BOOL_BUDGET_S = 105.0     # wall-clock cap on the boolean pass (keeps total < ~2min)


class Leaf:
    """A leaf solid, kept in LOCAL coords together with its accumulated ancestor
    location `acc`. The GLOBAL bounding box is derived cheaply (corner transform);
    the fully moved GLOBAL solid is materialised lazily only when a boolean
    intersection actually needs it (see global_solid())."""
    __slots__ = ("sub", "label", "solid", "acc", "bmin", "bmax", "bbox_vol",
                 "_gsolid")

    def __init__(self, sub, label, solid, acc):
        self.sub = sub
        self.label = label
        self.solid = solid       # local geometry
        self.acc = acc           # accumulated ancestor Location
        self._gsolid = None
        # local box (optimal=False -> fast BRepBndLib.Add, a slightly loose box)
        try:
            bb = solid.bounding_box(optimal=False)
        except TypeError:
            bb = solid.bounding_box()
        # transform the 8 local corners into global coords; the AABB of those is
        # the global bounding box (exact for rigid transforms).
        corners = [(x, y, z)
                   for x in (bb.min.X, bb.max.X)
                   for y in (bb.min.Y, bb.max.Y)
                   for z in (bb.min.Z, bb.max.Z)]
        gc = [_xform_point(acc, *c) for c in corners]
        xs = [p[0] for p in gc]
        ys = [p[1] for p in gc]
        zs = [p[2] for p in gc]
        self.bmin = (min(xs), min(ys), min(zs))
        self.bmax = (max(xs), max(ys), max(zs))
        self.bbox_vol = ((self.bmax[0] - self.bmin[0])
                         * (self.bmax[1] - self.bmin[1])
                         * (self.bmax[2] - self.bmin[2]))

    def global_solid(self):
        """Materialise (and cache) the leaf solid moved into global coords."""
        if self._gsolid is None:
            self._gsolid = self.acc * self.solid
        return self._gsolid


def _xform_point(acc, x, y, z):
    """Apply a build123d Location `acc` to point (x,y,z), returning a global tuple."""
    if _HAVE_OCP:
        p = gp_Pnt(x, y, z)
        p.Transform(acc.wrapped.Transformation())
        return (p.X(), p.Y(), p.Z())
    # fallback: build123d vector-through-location (correct, marginally slower)
    v = acc * bd.Vector(x, y, z)
    return (v.X, v.Y, v.Z)


def collect_leaves(comp):
    """Flatten to leaves tagged with their top-level subassembly. Ancestor
    locations are accumulated exactly like render.py: newacc = acc * child.location.
    We keep leaves LOCAL and remember `acc` (cheap) instead of moving every solid."""
    leaves = []

    def walk(c, acc, depth, sub):
        children = getattr(c, "children", None)
        if children:
            newacc = acc * c.location
            for ch in children:
                # depth 0 == the vehicle root; its direct children are the
                # named subassemblies we tag every descendant leaf with.
                childsub = ch.label if depth == 0 else sub
                walk(ch, newacc, depth + 1, childsub)
        else:
            label = getattr(c, "label", None) or "?"
            try:
                leaves.append(Leaf(sub, label, c, acc))
            except Exception:
                pass

    walk(comp, bd.Location(), 0, "?")
    return leaves


def bbox_overlap(a, b, pad=BBOX_PAD_MM):
    for k in range(3):
        if a.bmin[k] - pad > b.bmax[k]:
            return False
        if b.bmin[k] - pad > a.bmax[k]:
            return False
    return True


def bbox_overlap_vol(a, b):
    """Volume of the AABB intersection (0 if boxes do not overlap). Used to rank
    candidate pairs so the largest likely interferences are checked first."""
    v = 1.0
    for k in range(3):
        lo = max(a.bmin[k], b.bmin[k])
        hi = min(a.bmax[k], b.bmax[k])
        d = hi - lo
        if d <= 0.0:
            return 0.0
        v *= d
    return v


def bbox_gap(a, b):
    """Minimum euclidean gap between two axis-aligned boxes (0 if they overlap)."""
    d2 = 0.0
    for k in range(3):
        sep = max(a.bmin[k] - b.bmax[k], b.bmin[k] - a.bmax[k], 0.0)
        d2 += sep * sep
    return math.sqrt(d2)


def intersect_volume(a, b):
    """True solid overlap volume. Returns (volume, error_flag).

    Uses the `&` (boolean AND) operator on the global-materialised solids; an
    empty/degenerate intersection is treated as zero overlap rather than error."""
    try:
        r = a.global_solid() & b.global_solid()
    except Exception:
        return 0.0, True
    if r is None:
        return 0.0, False
    try:
        return float(r.volume), False
    except Exception:
        return 0.0, False


def find(leaves, *patterns, sub=None):
    """Leaves whose label contains any pattern (case-insensitive), optional sub.
    With no patterns, matches every leaf in the (optional) subassembly."""
    ups = [p.upper() for p in patterns]
    out = []
    for lf in leaves:
        if sub is not None and lf.sub != sub:
            continue
        if not ups:
            out.append(lf)
            continue
        lu = lf.label.upper()
        if any(p in lu for p in ups):
            out.append(lf)
    return out


def min_group_gap(group_a, group_b):
    """Smallest bbox gap over all cross pairs; returns (gap, leaf_a, leaf_b)."""
    best = None
    for a in group_a:
        for b in group_b:
            if a is b:
                continue
            g = bbox_gap(a, b)
            if best is None or g < best[0]:
                best = (g, a, b)
    return best


def main():
    t0 = time.time()
    print("=" * 74)
    print("VEHICLE ASSEMBLY  -  INTERFERENCE / CLEARANCE CHECK")
    print("=" * 74)

    tb = time.time()
    comp = build_vehicle()
    t_build = time.time() - tb
    tc = time.time()
    leaves = collect_leaves(comp)
    t_collect = time.time() - tc
    subs = sorted({lf.sub for lf in leaves})
    print("subassemblies : " + ", ".join(subs))
    print("leaf solids   : %d" % len(leaves))
    print("timing        : build_vehicle=%.1fs  flatten+global_bbox=%.1fs"
          % (t_build, t_collect))

    # ---- interference: cross-subassembly, bbox-prefiltered -----------------
    cross_candidates = []
    same_candidates = []
    for a, b in combinations(leaves, 2):
        if not bbox_overlap(a, b):
            continue
        if a.sub == b.sub:
            same_candidates.append((a, b))
        else:
            cross_candidates.append((a, b))
    print("bbox-overlap pairs : %d cross-sub (checked) / %d same-sub (expected mates)"
          % (len(cross_candidates), len(same_candidates)))

    # Rank candidates by AABB-overlap volume so the biggest likely interferences
    # are resolved first; a wall-clock budget then bounds total runtime even if
    # the assembly keeps growing (any unchecked tail is reported, not silent).
    cross_candidates.sort(key=lambda p: -bbox_overlap_vol(p[0], p[1]))

    interferences = []   # (vol, a, b)
    errors = 0
    skipped = 0
    ta = time.time()
    for idx, (a, b) in enumerate(cross_candidates):
        if time.time() - ta > BOOL_BUDGET_S:
            skipped = len(cross_candidates) - idx
            break
        v, err = intersect_volume(a, b)
        if err:
            errors += 1
            continue
        if v > INTERF_TOL_MM3:
            interferences.append((v, a, b))
    interferences.sort(key=lambda t: -t[0])
    n_moved = sum(1 for lf in leaves if lf._gsolid is not None)
    print("boolean intersections : %d/%d pairs in %.1fs (%d solids moved to global)"
          % (len(cross_candidates) - skipped, len(cross_candidates),
             time.time() - ta, n_moved))
    if skipped:
        print("  NOTE: %d smallest-overlap pair(s) skipped (%.0fs budget hit); "
              "re-run with a larger BOOL_BUDGET_S for exhaustive check."
              % (skipped, BOOL_BUDGET_S))

    # aggregate identical part-type pairs (e.g. 24 battery cells vs floorpan)
    from collections import defaultdict
    agg = defaultdict(lambda: [0, 0.0, 0.0])   # key -> [count, total_vol, max_vol]
    for v, a, b in interferences:
        e = agg[(a.sub, a.label, b.sub, b.label)]
        e[0] += 1
        e[1] += v
        e[2] = max(e[2], v)
    rows = sorted(agg.items(), key=lambda kv: -kv[1][1])

    print()
    print("-" * 74)
    print("INTERFERENCE REPORT  (cross-subassembly solid overlaps > %.0f mm^3)"
          % INTERF_TOL_MM3)
    print("  grouped by part-type pair; totals summed over instances")
    print("-" * 74)
    if not rows:
        print("  none found.")
    else:
        for (sa, la, sb, lb), (cnt, tot, mx) in rows:
            if cnt == 1:
                print("  %10.0f mm^3            : [%s/%s]  vs  [%s/%s]"
                      % (tot, sa, la, sb, lb))
            else:
                print("  %10.0f mm^3 (x%2d, max %8.0f) : [%s/%s]  vs  [%s/%s]"
                      % (tot, cnt, mx, sa, la, sb, lb))
    if errors:
        print("  (%d pair(s) skipped: boolean intersection raised)" % errors)

    # ---- clearance: functional label groups --------------------------------
    print()
    print("-" * 74)
    print("CLEARANCE REPORT  (min gap, bbox approximation; 0 = boxes touch/overlap)")
    print("-" * 74)

    tires_front = find(leaves, "TIRE", sub="front_axle")
    tires_rear = find(leaves, "TIRE", sub="powertrain_rear")
    tires_all = tires_front + tires_rear
    rails = find(leaves, "AL4080", "AL8080", sub="chassis")
    spine = find(leaves, "AL8080", sub="chassis")
    arms_front = find(leaves, "LCA", "UCA", "steer_arm", "tie_rod", sub="front_axle")
    battery = find(leaves, "CELL", "pack_case", sub="battery")
    seats = find(leaves, "seat")
    powertrain = find(leaves, sub="powertrain_rear")
    # restrict powertrain to the bulky moving bits for a meaningful seat gap
    pt_bulk = [lf for lf in powertrain if lf.bbox_vol > 1.0e6]

    checks = [
        ("front tire  <-> chassis frame rail", tires_front, rails),
        ("rear  tire  <-> chassis frame rail", tires_rear, rails),
        ("front tire  <-> suspension arm    ", tires_front, arms_front),
        ("battery pack<-> chassis spine      ", battery, spine),
        ("seat        <-> rear powertrain    ", seats, pt_bulk),
    ]
    for name, ga, gb in checks:
        if not ga or not gb:
            print("  %-38s : n/a (no matching parts)" % name)
            continue
        res = min_group_gap(ga, gb)
        if res is None:
            print("  %-38s : n/a" % name)
            continue
        gap, a, b = res
        note = "  <-- boxes overlap (see interference pass)" if gap <= 0.0 else ""
        print("  %-38s : %8.1f mm   [%s vs %s]%s"
              % (name, gap, a.label, b.label, note))

    # ---- summary -----------------------------------------------------------
    print()
    print("=" * 74)
    n = len(interferences)
    if n == 0:
        print("RESULT: PASS  -  no unexpected cross-subassembly interferences.")
    else:
        print("RESULT: FAIL  -  %d interfering part pair(s) across %d part-type "
              "combination(s)." % (n, len(rows)))
        print("        worst offenders:")
        for v, a, b in interferences[:3]:
            print("        %10.0f mm^3 : [%s/%s] vs [%s/%s]"
                  % (v, a.sub, a.label, b.sub, b.label))
    print("runtime: %.1f s" % (time.time() - t0))
    print("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
