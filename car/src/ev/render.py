"""공용 사실적 렌더러 v2 — build123d Compound -> 조명 셰이딩 PNG.

v1(정사영 + 단일광 램버트 + 면당 단색)에서 아래를 추가해 'CAD 렌더' 수준으로
올렸다. 외부 렌더엔진 없이 numpy + matplotlib 2D 만으로 자족한다.

  1) 원근투영 — 카메라를 모형반경의 dist_mult(기본 4.6)배 거리에 두고 투영한다.
     화면 범위는 투영 뒤 실측 bbox 로 다시 맞추므로 fov 는 스케일만 정하고,
     '원근 왜곡의 세기'는 오직 dist_mult 가 지배한다.
  2) 은선 제거(HLR) — 삼각형의 (깊이 | 부품ID) 를 24bit 색으로 인코딩해 화가
     알고리즘으로 1회 래스터하면 그 자체가 z-버퍼 + 부품ID 버퍼가 된다. 특징선
     (크리스)을 화면 ~9px 조각으로 쪼개 이 버퍼와 비교해 가려진 조각만 버린다.
  3) 윤곽선 — 같은 버퍼의 '배경 경계'와 '부품ID 경계'를 픽셀 단위로 잡아
     외곽 실루엣 + 부품 간 가림 경계를 얻는다. tessellation 실루엣 에지를 선으로
     뽑는 방식보다 압도적으로 완전하다(원통 1008 삼각형에 실루엣 에지는 8개뿐).
  4) 2광원 셰이딩 — key + fill + 반구 앰비언트 + 재질별 스페큘러 + 프레넬 림.
     선형공간에서 계산하고 감마 2.2 로 되돌린다. 곡면은 크리스 인지 정점법선
     평균으로 매끈하게, 각진 모서리는 각지게 남긴다.
  5) 접지 그림자 — 삼각형을 광선방향으로 z=ground 평면에 투영해 저해상도로 채운
     뒤 박스블러 3패스로 부드럽게 깐다.
  6) SSAA — dpi x ss 로 그린 뒤 PIL LANCZOS 다운샘플. 폴리곤 AA 는 끈다(인접
     폴리곤 사이에 '흰 실밥' 이음새가 생기므로). PIL 이 없으면 자동으로 1x.
  7) 후면 컬링 — 부호부피가 부품 volume 과 맞는(=폐합·외향) 부품만 안전하게.
     어긋나는 부품은 그 부품만 양면 셰이딩으로 떨어뜨린다.

API 는 v1 과 호환된다: tessellate_scene / render_view / render.
scene["tris"] 는 지연 전개돼 (T,3,3) 로 나오므로 기존 호출부도 그대로 돈다.
"""
from __future__ import annotations
import io
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
import build123d as bd

try:                                                    # SSAA 다운샘플용(선택)
    from PIL import Image
    _HAVE_PIL = True
except Exception:                                       # pragma: no cover
    _HAVE_PIL = False

# ---------------------------------------------------------------- 재질
# (base_rgb, 스페큘러 세기, 광택 지수) — 금속 계열은 스페큘러를 올려 CAD 느낌을 준다.
MATERIAL = {
    "AL":     ((0.74, 0.76, 0.80), 0.42, 40.0),
    "STEEL":  ((0.55, 0.57, 0.61), 0.50, 52.0),
    "METAL":  ((0.55, 0.57, 0.61), 0.50, 52.0),
    "MOTOR":  ((0.34, 0.36, 0.40), 0.34, 34.0),
    "COPPER": ((0.72, 0.45, 0.20), 0.46, 44.0),
    "TIRE":   ((0.11, 0.11, 0.12), 0.05, 10.0),
    "RIM":    ((0.80, 0.82, 0.86), 0.55, 60.0),
    "PLA":    ((0.16, 0.52, 0.86), 0.14, 18.0),
    "TPU":    ((0.17, 0.18, 0.22), 0.10, 14.0),
    "SEAT":   ((0.40, 0.10, 0.12), 0.08, 12.0),
    "CELL":   ((0.18, 0.60, 0.45), 0.20, 22.0),
    "BATT":   ((0.20, 0.55, 0.50), 0.20, 22.0),
}
MATCOLOR = {k: v[0] for k, v in MATERIAL.items()}       # v1 호환(외부 참조 가능)
DEFAULT = (0.58, 0.61, 0.66)
DEFAULT_MAT = (DEFAULT, 0.18, 20.0)


def _material(label):
    if label:
        up = label.upper()
        for k, v in MATERIAL.items():
            if k in up:
                return v
    return DEFAULT_MAT


def _basecolor(label):
    return _material(label)[0]


basecolor = _basecolor                                  # viewer.py 등 외부용 별칭


# ---------------------------------------------------------------- 카메라
def _camera(az_deg, el_deg):
    """(right, up, fwd). fwd 는 '원점 -> 카메라' 방향(=시선의 반대)."""
    az, el = np.radians(az_deg), np.radians(el_deg)
    f = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    up = np.array([0, 0, 1.0])
    right = np.cross(f, up)
    nr = np.linalg.norm(right)
    if nr < 1e-9:                                       # 정수직 시선 방어
        right = np.array([1.0, 0.0, 0.0])
        nr = 1.0
    right /= nr
    tup = np.cross(right, f)
    return right, tup, f


# ---------------------------------------------------------------- 부품 순회
def iter_parts(comp):
    """Compound 트리를 누적 Location 과 함께 걸어 (전역좌표 shape, label) 리스트로.

    주의: 느리다. `acc * c` 는 build123d Shape.moved 를 타는데 그 구현이
    copy.deepcopy 로 BRep 을 통째로 복제한다(실측: 차량 309부품에 210 s —
    tessellate_scene 305 s 의 69%). 형상 자체가 필요한 외부 호출자를 위해 남겨두되,
    렌더/뷰어처럼 '삼각형만' 필요한 경로는 iter_parts_local 을 써야 한다."""
    items = []

    def walk(c, acc):
        if getattr(c, "children", None):
            newacc = acc * c.location
            for ch in c.children:
                walk(ch, newacc)
        else:
            items.append((acc * c, getattr(c, "label", None)))

    walk(comp, bd.Location())
    return items


def _loc_matrix(loc):
    """build123d Location -> (3,4) 동차 변환행렬 [R|t]."""
    t = loc.wrapped.Transformation()
    return np.array([[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)],
                    dtype=np.float64)


def iter_parts_local(comp):
    """(leaf shape 원본, 부모 누적 Location, label) — 복사 없이 순회한다.

    iter_parts 와 결과가 같되 BRep 복제를 하지 않는다. leaf 를 그대로 tessellate 하면
    좌표는 'leaf 자신의 배치까지 반영된' 국소 전역좌표로 나오므로, 남은 변환은 부모
    누적 Location(acc) 하나뿐이다. 그건 정점 배열에 numpy 로 곱하면 끝이라 사실상
    공짜다(실측: 210 s -> 0.0 s)."""
    items = []

    def walk(c, acc):
        if getattr(c, "children", None):
            newacc = acc * c.location
            for ch in c.children:
                walk(ch, newacc)
        else:
            items.append((c, acc, getattr(c, "label", None)))

    walk(comp, bd.Location())
    return items


def tessellate_part_global(shape, acc, tol, fresh=False):
    """leaf 를 국소로 tessellate 한 뒤 누적 Location 을 정점에 적용. (P,F) 또는 None.

    거울(det<0) Location 이면 삼각형 와인딩이 뒤집히므로 인덱스를 맞바꿔 되돌린다."""
    r = tessellate_part(shape, tol, fresh=fresh)
    if r is None:
        return None
    P, F = r
    M = _loc_matrix(acc)
    R, t = M[:, :3], M[:, 3]
    if not (np.allclose(R, np.eye(3)) and np.allclose(t, 0.0)):
        P = P @ R.T + t
        if np.linalg.det(R) < 0:                        # 거울 변환 -> 와인딩 복구
            F = F[:, [0, 2, 1]]
    return P, np.ascontiguousarray(F)


try:                                                    # 삼각분할 캐시 무효화용
    from OCP.BRepTools import BRepTools as _BRepTools
except Exception:                                       # pragma: no cover
    _BRepTools = None


def clear_triangulation(shape):
    """shape 에 붙어 있는 기존 삼각분할을 지운다.

    OCCT 는 이미 계산된 삼각분할이 요청 편차보다 '고운' 경우 재계산하지 않고
    그대로 돌려준다. 그래서 같은 shape 에 tol 을 굵혀 다시 부르면 삼각형 수가
    전혀 줄지 않는다(실측: tol 1->1.5->2->3 전부 553814 삼각형 동일). 용량 예산
    때문에 tol 을 굵히려면 반드시 먼저 캐시를 지워야 한다."""
    if _BRepTools is None:
        return False
    try:
        _BRepTools.Clean_s(shape.wrapped)
        return True
    except Exception:                                   # pragma: no cover
        return False


def tessellate_part(shape, tol, fresh=False):
    """(P(float64 V,3), F(int32 T,3)) 또는 None. 퇴화 삼각형 제거 포함.

    fresh=True 면 기존 삼각분할을 먼저 지워 tol 이 실제로 반영되게 한다."""
    if fresh:
        clear_triangulation(shape)
    try:
        verts, faces = shape.tessellate(tol)
    except Exception:
        return None
    if not len(verts) or not len(faces):
        return None
    P = np.array([[v.X, v.Y, v.Z] for v in verts], dtype=np.float64)
    F = np.asarray(faces, dtype=np.int64)
    if F.ndim != 2 or F.shape[1] != 3:
        return None
    tri = P[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ok = np.linalg.norm(n, axis=1) > 1e-9
    if not ok.any():
        return None
    return P, F[ok].astype(np.int32)


# ---------------------------------------------------------------- 에지 맵
def _weld(P, tol):
    """격자 양자화로 좌표가 같은 정점을 하나로 용접 -> (V,) 대표 인덱스.

    build123d tessellate 는 BRep face 별로 정점을 따로 내보내 seam 에서 정점이
    중복된다. 용접하지 않으면 정확히 그 자리(=진짜 크리스)가 통째로 누락된다."""
    q = max(tol * 0.25, 1e-4)
    K = np.round(P / q).astype(np.int64)
    K -= K.min(axis=0)
    span = K.max(axis=0) + 1
    if float(span[0]) * float(span[1]) * float(span[2]) < 9e18:
        key = (K[:, 0] * span[1] + K[:, 1]) * span[2] + K[:, 2]
    else:                                               # 초대형 스팬 방어
        key = np.ascontiguousarray(K).view([('a', 'i8'), ('b', 'i8'), ('c', 'i8')]).ravel()
    _, inv = np.unique(key, return_inverse=True)
    return inv.astype(np.int64)


CREASE_COS = np.cos(np.radians(40.0))


def _smooth_normals(F, n, area, w, nv):
    """크리스(>40deg)를 넘지 않는 범위에서만 정점법선 평균 -> 삼각형당 셰이딩 법선.

    PolyCollection 은 면당 단색이라 Gouraud 가 불가능하다. 대신 '법선만 매끈하게'
    만들면 곡면의 패싯 밴딩이 눈에 띄게 줄고, 각진 모서리는 그대로 각지게 남는다."""
    acc = np.empty((nv, 3), np.float64)
    idx = w[F].ravel()
    for k in range(3):
        acc[:, k] = np.bincount(idx, weights=np.repeat(n[:, k] * area, 3), minlength=nv)
    ln = np.linalg.norm(acc, axis=1)
    acc /= np.maximum(ln, 1e-12)[:, None]
    vn = acc[w[F]]                                      # (T,3,3) 코너별 정점법선
    d = np.einsum("tkj,tj->tk", vn, n)                  # 자기 면법선과의 각
    vn = np.where((d > CREASE_COS)[:, :, None], vn, n[:, None, :])
    sn = vn.mean(axis=1)
    ln = np.linalg.norm(sn, axis=1)
    bad = ln < 1e-9
    sn[bad] = n[bad]
    return sn / np.maximum(np.linalg.norm(sn, axis=1), 1e-12)[:, None]


def _edge_map(P, F, w, base_tri):
    """반쪽에지 해시로 (에지 정점쌍, 인접 삼각형쌍) 을 O(T log T) 로 만든다.

    반환: ev(E,2 int32 원본 정점인덱스), ef(E,2 int32 전역 삼각형인덱스, 경계는 -1)
    """
    T = len(F)
    if T == 0:
        return (np.zeros((0, 2), np.int32), np.zeros((0, 2), np.int32))
    Fw = w[F]                                           # (T,3) 용접 인덱스
    a = np.concatenate([Fw[:, 0], Fw[:, 1], Fw[:, 2]])
    b = np.concatenate([Fw[:, 1], Fw[:, 2], Fw[:, 0]])
    lo = np.minimum(a, b)
    hi = np.maximum(a, b)
    nv = int(w.max()) + 1
    key = lo * np.int64(nv) + hi
    order = np.argsort(key, kind="stable")
    ks = key[order]
    starts = np.flatnonzero(np.r_[True, ks[1:] != ks[:-1]])
    counts = np.diff(np.r_[starts, len(ks)])

    ev0 = np.concatenate([F[:, 0], F[:, 1], F[:, 2]])   # 원본(비용접) 정점
    ev1 = np.concatenate([F[:, 1], F[:, 2], F[:, 0]])
    tri = np.tile(np.arange(T, dtype=np.int64), 3)

    h0 = order[starts]
    paired = counts >= 2
    h1 = np.full(len(starts), -1, dtype=np.int64)
    h1[paired] = order[starts[paired] + 1]

    ev = np.stack([ev0[h0], ev1[h0]], axis=1).astype(np.int32)
    f0 = tri[h0] + base_tri
    f1 = np.where(paired, tri[np.maximum(h1, 0)] + base_tri, -1)
    ef = np.stack([f0, f1], axis=1).astype(np.int32)
    return ev, ef


# ---------------------------------------------------------------- 씬
class _Scene(dict):
    """dict 호환 + scene["tris"] 는 요청 시에만 (T,3,3) 로 전개(v1 호환)."""

    def __missing__(self, k):
        if k == "tris":
            v = self["verts"][self["faces"]]
            self["tris"] = v
            return v
        raise KeyError(k)


def _scene_from_parts(parts, tol, quiet=True):
    """parts: [(P,F,label,volume)] -> scene dict. tessellate_scene 의 순수-numpy 코어."""
    V0, T0 = 0, 0
    vs, fs, ns, sns, bs, ss, ks, sh, pids = [], [], [], [], [], [], [], [], []
    evs, efs = [], []
    n_closed = 0
    for ip, (P, F, label, vol) in enumerate(parts):
        (col, kspec, kshin) = _material(label)
        tri = P[F]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(n, axis=1)
        area = ln * 0.5
        n = n / np.maximum(ln, 1e-12)[:, None]
        # 부호부피로 폐합·외향 판정: sum(v0 . (v1 x v2))/6 이 부품 volume 과 크기까지
        # 맞으면 닫힌 솔리드로 보고, 부호가 음이면 법선이 안쪽이므로 뒤집는다.
        sv = float(np.einsum("ij,ij->i", tri[:, 0],
                             np.cross(tri[:, 1], tri[:, 2])).sum() / 6.0)
        closed = False
        if vol > 0 and abs(abs(sv) - vol) <= 0.20 * vol:
            closed = True
            n_closed += 1
            if sv < 0:
                n = -n
        w = _weld(P, tol)
        nv = int(w.max()) + 1
        ev, ef = _edge_map(P, F, w, T0)
        evs.append(ev + V0)
        efs.append(ef)
        vs.append(P.astype(np.float32))
        fs.append((F + V0).astype(np.int32))
        ns.append(n.astype(np.float32))
        sns.append(_smooth_normals(F, n, area, w, nv).astype(np.float32))
        bs.append(np.repeat(np.asarray(col, np.float32)[None, :], len(F), axis=0))
        ss.append(np.full(len(F), closed, dtype=bool))
        ks.append(np.full(len(F), kspec, dtype=np.float32))
        sh.append(np.full(len(F), kshin, dtype=np.float32))
        # 깊이버퍼에 같이 실을 부품 식별자 = 부품 순번 그대로(1-based, 0 은 배경 예약).
        # 해시(옛 (ip*97)%251+1)가 아니라 '정확한 인덱스'여야 한다 — 251 슬롯 해시는
        # 부품이 252개째부터 충돌하고(차량 313부품에서 62개 충돌), 충돌한 두 부품은
        # 서로를 '자기 자신'으로 오인해 은선 예외를 받아 에지가 통째로 샜다.
        # 몇 비트로 실을지는 렌더 시점에 부품 수를 보고 정한다(_pack_id_bits).
        pids.append(np.full(len(F), ip + 1, dtype=np.int32))
        V0 += len(P)
        T0 += len(F)
    if not fs:
        raise RuntimeError("no triangles")
    verts = np.concatenate(vs)
    faces = np.concatenate(fs)
    normals = np.concatenate(ns)
    ev = np.concatenate(evs)
    ef = np.concatenate(efs)
    # 크리스 판정(뷰 무관): 이면각 > 40deg 또는 경계(짝 없는) 에지
    dot = np.full(len(ev), -1.0, np.float32)
    ok = ef[:, 1] >= 0
    dot[ok] = np.einsum("ij,ij->i", normals[ef[ok, 0]], normals[ef[ok, 1]])
    crease = dot < CREASE_COS
    if not quiet:
        print(f"  scene: parts={len(parts)} closed={n_closed} tris={len(faces)} "
              f"edges={len(ev)} crease={int(crease.sum())}")
    return _Scene(verts=verts, faces=faces, normals=normals,
                  snormals=np.concatenate(sns), pid=np.concatenate(pids),
                  base=np.concatenate(bs), solid=np.concatenate(ss),
                  spec=np.concatenate(ks), shin=np.concatenate(sh),
                  e_v=ev, e_f=ef, e_crease=crease, e_dot=dot,
                  bbox=np.stack([verts.min(axis=0), verts.max(axis=0)]))


def tessellate_scene(comp, tol=0.4, quiet=True):
    """comp 를 1회 tessellate -> 정점/면/법선/기본색/에지맵. 뷰 무관(다뷰 캐시용).

    v1 대비 반환 dict 에 verts/faces/e_* 가 추가됐다. scene["tris"] 는 지연 전개돼
    (T,3,3) 로 나오므로 기존 호출부(len(scene["tris"]) 등)는 그대로 동작한다."""
    parts = []
    for shape, acc, label in iter_parts_local(comp):     # BRep 복제 없는 순회
        r = tessellate_part_global(shape, acc, tol)
        if r is None:
            continue
        try:
            vol = float(shape.volume)                    # 강체변환에 불변
        except Exception:
            vol = 0.0
        parts.append((r[0], r[1], label, vol))
    return _scene_from_parts(parts, tol, quiet=quiet)


# ---------------------------------------------------------------- 그림자
def _shadow_layer(tri_world, Lw, ground_z, project, res_w=520, max_tris=140000,
                  blur=0.014):
    """삼각형을 광선방향으로 z=ground 평면에 투영 -> 저해상도 실루엣 래스터 -> 박스블러.

    v2 초판은 정점 점밀도를 히스토그램했는데, tessellation 정점이 격자로 늘어서
    동심원 얼룩이 그대로 그림자로 찍혔다(실측). 삼각형을 통째로 채워야 실루엣이
    나온다. 흐릴 것이므로 해상도는 낮게, 면적 상위 삼각형만 남겨 비용을 묶는다.

    반환 (알파(H,W) 0..1, extent) 또는 None."""
    Lz = float(Lw[2])
    if Lz < 0.25:                                       # 광원이 낮으면 그림자 무의미
        return None
    s = np.maximum((tri_world[:, :, 2] - ground_z) / Lz, 0.0)
    g = tri_world - s[:, :, None] * Lw[None, None, :]   # 지면 위 그림자 삼각형
    flat = g.reshape(-1, 3)
    sxy, zv = project(flat)
    good = (zv > 0).reshape(-1, 3).all(axis=1)
    if not good.any():
        return None
    P = sxy.reshape(-1, 3, 2)[good]
    if len(P) > max_tris:                               # 면적 상위만(실루엣 보존)
        e1, e2 = P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]
        ar = np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0])
        P = P[np.argpartition(-ar, max_tris)[:max_tris]]
    fl = P.reshape(-1, 2)
    lo, hi = fl.min(axis=0), fl.max(axis=0)
    pad = 0.10 * max(hi[0] - lo[0], hi[1] - lo[1], 1e-6)
    lo, hi = lo - pad, hi + pad
    W = int(res_w)
    H = max(16, int(round(W * (hi[1] - lo[1]) / max(hi[0] - lo[0], 1e-12))))
    H = min(H, 4 * W)
    fig = plt.figure(figsize=(W / 100.0, H / 100.0), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_facecolor((1, 1, 1))
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.axis("off")
    ax.add_collection(PolyCollection(P, facecolors=[(0, 0, 0)], edgecolors="none",
                                     antialiaseds=False))
    fig.canvas.draw()
    buf = np.asarray(fig.canvas.buffer_rgba())[::-1, :, 0].astype(np.float32) / 255.0
    plt.close(fig)
    img = 1.0 - buf                                     # 1 = 그림자
    r = max(2, int(blur * max(W, H)))
    for _ in range(3):
        img = _boxblur(img, r)
    m = float(img.max())
    if m <= 1e-4:
        return None
    return np.clip(img / m, 0, 1) ** 0.85, (lo[0], hi[0], lo[1], hi[1])


def _boxblur(img, r):
    H, W = img.shape
    p = np.pad(img, ((0, 0), (r + 1, r)), mode="constant")
    c = np.cumsum(p, axis=1)
    img = (c[:, 2 * r + 1:] - c[:, :-(2 * r + 1)]) / (2 * r + 1)
    p = np.pad(img, ((r + 1, r), (0, 0)), mode="constant")
    c = np.cumsum(p, axis=0)
    return (c[2 * r + 1:, :] - c[:-(2 * r + 1), :]) / (2 * r + 1)


# ---------------------------------------------------------------- 배경
def _bg_gradient(bg, n=192):
    """상단 어둡고 하단 밝은 세로 그라디언트 + 약한 비네트."""
    c = np.array(matplotlib.colors.to_rgb(bg), np.float32)
    top = np.clip(c * 0.88 - 0.01, 0, 1)
    bot = np.clip(c * 1.06 + 0.03, 0, 1)
    t = np.linspace(0, 1, n, dtype=np.float32)[:, None]
    col = top[None, :] * (1 - t) + bot[None, :] * t     # (n,3) 위->아래
    img = np.repeat(col[:, None, :], n, axis=1)
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float32) / (n - 1) * 2 - 1
    vig = 1.0 - 0.10 * np.clip(np.sqrt(xx ** 2 + yy ** 2) / 1.414, 0, 1) ** 2
    return np.clip(img * vig[:, :, None], 0, 1)


# ---------------------------------------------------------------- 은선 제거
def _subdivide_deep(tw, pid, project, thresh, max_level=7, budget=3500000):
    """깊이로 긴 삼각형만 중점 4분할해 '삼각형당 1깊이' 근사의 오차를 줄인다.

    깊이버퍼는 삼각형마다 색(=깊이) 하나만 실을 수 있다. 평판 바디패널은 12개
    삼각형으로 2 m 를 가로질러, 그 한 값이 패널 앞뒤 1 m 를 통째로 대표해 버린다.
    그 결과 차체 안쪽 부품의 은선이 전부 새어 나온다(실측: 차량 전체가 와이어프레임
    처럼 비쳤다). 깊이 스팬이 임계를 넘는 삼각형만 재귀 4분할하면 오차가 지수로
    줄고, 그런 삼각형은 소수라 비용도 묶인다."""
    keep_t, keep_p = [], []
    cur_t, cur_p = tw, pid
    for _ in range(max_level):
        z = project(cur_t.reshape(-1, 3))[1].reshape(-1, 3)
        span = z.max(axis=1) - z.min(axis=1)
        deep = span > thresh
        if not deep.any():
            break
        nd = int(deep.sum())
        if len(keep_t) and sum(len(a) for a in keep_t) + nd * 4 > budget:
            break
        keep_t.append(cur_t[~deep])
        keep_p.append(cur_p[~deep])
        d, dp = cur_t[deep], cur_p[deep]
        m01 = 0.5 * (d[:, 0] + d[:, 1])
        m12 = 0.5 * (d[:, 1] + d[:, 2])
        m20 = 0.5 * (d[:, 2] + d[:, 0])
        cur_t = np.concatenate([np.stack([d[:, 0], m01, m20], 1),
                                np.stack([m01, d[:, 1], m12], 1),
                                np.stack([m20, m12, d[:, 2]], 1),
                                np.stack([m01, m12, m20], 1)])
        cur_p = np.tile(dp, 4)
    keep_t.append(cur_t)
    keep_p.append(cur_p)
    return np.concatenate(keep_t), np.concatenate(keep_p)


MAX_ID_BITS = 12                                        # 4095 부품까지 정확


def _pack_id_bits(npart):
    """부품 수 -> (id_bits, depth_bits, wrapped). 24bit RGB 를 깊이|ID 로 나눈다.

    ID 를 8bit 고정으로 두면 부품 251개를 넘는 순간 서로 다른 부품이 같은 ID 를
    받아, _hlr 의 '자기 부품은 자기 에지를 가려도 예외' 규칙이 남의 부품에까지
    적용된다(= 은선 누출). 그래서 ID 폭을 부품 수에 맞춰 넓히고 남는 비트를 깊이에
    준다. 부품 313개면 id 9bit + depth 15bit = 32767 단계로, 종전 16bit(65535)
    대비 손실은 사실상 없다(은선 판정 임계 selfband 가 이미 이보다 200배 크다)."""
    id_bits = max(1, int(npart).bit_length())           # 1..npart 를 담는 최소 폭
    if id_bits > MAX_ID_BITS:                           # 비현실적 규모의 최후방어
        return MAX_ID_BITS, 24 - MAX_ID_BITS, True
    return id_bits, 24 - id_bits, False


def _depth_buffer(tri_s, dcol, lim, W, H, bgcol, id_bits, dmax):
    """삼각형을 '깊이+부품ID 를 색으로 인코딩'해 1회 래스터 -> (깊이(H,W), 부품ID(H,W)).

    화가 알고리즘(먼 것부터)으로 그리면 각 픽셀에 최종적으로 남는 색 = 가장 가까운
    삼각형의 값이다. 즉 별도 z-버퍼 구현 없이 matplotlib Agg 를 z-버퍼로 쓴다.
    24bit 를 code = (깊이 << id_bits) | 부품ID 로 채워 R(상위)/G/B(하위) 에 싣고,
    배경은 code = (dmax << id_bits) = 깊이 1.0 · ID 0(=예약값) 으로 둔다.
    AA 는 반드시 끈다(중간색이 가짜 깊이·가짜 ID 가 되므로)."""
    x0, x1, y0, y1 = lim
    fig = plt.figure(figsize=(W / 100.0, H / 100.0), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_facecolor(bgcol)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    # 같은 색으로 얇게 스트로크해 인접 삼각형 사이 래스터 이음새를 메운다.
    ax.add_collection(PolyCollection(tri_s, facecolors=dcol, edgecolors=dcol,
                                     linewidths=1.2, antialiaseds=False))
    fig.canvas.draw()
    buf = np.asarray(fig.canvas.buffer_rgba())
    plt.close(fig)
    code = ((buf[..., 0].astype(np.int64) << 16) |
            (buf[..., 1].astype(np.int64) << 8) | buf[..., 2].astype(np.int64))
    dep = ((code >> id_bits).astype(np.float32) / float(dmax))
    return dep, (code & ((1 << id_bits) - 1)).astype(np.int32)


def _dilate_max(d):
    """3x3 최대필터. 은선 판정을 관대하게 만든다.

    실루엣 에지는 정의상 물체 경계에 놓여, 1px 안쪽의 훨씬 가까운 깊이에 걸려
    통째로 지워지기 쉽다(최소필터로 했더니 원통·구 외곽선이 전부 사라졌다).
    최대필터면 이웃에 배경(1.0)이 하나라도 있는 경계 픽셀이 항상 통과한다.
    대가는 가림물 경계 1px 이내의 은선이 새는 것뿐이다."""
    o = np.maximum(np.maximum(d, np.roll(d, 1, 0)), np.roll(d, -1, 0))
    return np.maximum(np.maximum(o, np.roll(o, 1, 1)), np.roll(o, -1, 1))


def _contour_mask(dep, pidmap, bg=0.9985):
    """깊이 불연속 = 윤곽선. 배경 경계(외곽 실루엣) + 부품끼리 가리는 경계.

    tessellation 된 곡면의 '실루엣 에지'는 접선 위 한두 개뿐이라 선으로 뽑으면
    외곽선이 거의 생기지 않는다(원통 1008 삼각형에 실루엣 에지 8개). 깊이버퍼의
    불연속을 잡으면 외곽선이 픽셀 단위로 완전하게, 게다가 부품 간 가림 경계까지
    같이 나온다 — CAD 렌더 느낌의 대부분이 여기서 나온다.

    내부 경계 판정은 '깊이 차'가 아니라 '부품ID 차'로 한다. 깊이 임계로 하면
    삼각형당 최대깊이를 실은 탓에 곡면의 스침 영역에서 패싯 계단이 임계를 넘어
    원통 안쪽에 세로 '잔털' 선이 잔뜩 찍힌다(실측)."""
    isbg = dep >= bg
    m = np.zeros(dep.shape, bool)
    for ax_, sh in ((0, 1), (0, -1), (1, 1), (1, -1)):
        b2 = np.roll(isbg, sh, ax_)
        m |= (isbg != b2)                               # 배경/물체 경계 = 외곽선
        m |= (~isbg) & (~b2) & (pidmap != np.roll(pidmap, sh, ax_))
    m[0, :] = m[-1, :] = m[:, 0] = m[:, -1] = False     # roll 랩어라운드 제거
    return m


def _hlr(segw, segpid, project, dep, pidmap, lim, zrange, bias, selfband,
         px_per_seg=9.0, max_seg=700000):
    """월드 선분들을 화면 px 길이에 따라 잘게 쪼개고 깊이버퍼로 가시성 판정.

자기 부품이 자기 에지를 가리는 것으로 나오는 경우는 예외로 살린다(pidmap 비교).
    삼각형당 깊이 1개 근사의 잔여 오차가 자기 표면에서 가장 크게 나타나기 때문이다.
    예외 조건은 두 겹이다: (1) 가린 픽셀의 부품 ID 가 에지 소유 부품과 '정확히'
    같을 것 — ID 는 부품 순번 그대로이고 폭도 부품 수에 맞춰 넓히므로 충돌이 없다
    (옛 251슬롯 해시에서는 남의 부품을 자기로 오인해 은선이 샜다), (2) 깊이 차가
    selfband(= 세분 임계) 이내일 것.

    segw: (E,2,3) 월드 끝점. 반환 (visible_segments_screen (M,2,2), 통계 dict)."""
    H, W = dep.shape
    x0, x1, y0, y1 = lim
    A, B = segw[:, 0, :], segw[:, 1, :]
    pa, _ = project(A)
    pb, _ = project(B)
    lpx = np.linalg.norm(pb - pa, axis=1) / max(x1 - x0, 1e-12) * W
    nseg = np.clip(np.ceil(lpx / px_per_seg), 1, 32).astype(np.int64)
    while nseg.sum() > max_seg and px_per_seg < 200:
        px_per_seg *= 1.7
        nseg = np.clip(np.ceil(lpx / px_per_seg), 1, 32).astype(np.int64)
    tot = int(nseg.sum())
    ei = np.repeat(np.arange(len(A), dtype=np.int64), nseg)
    off = np.arange(tot, dtype=np.int64) - np.repeat(np.cumsum(nseg) - nseg, nseg)
    inv = 1.0 / nseg[ei]
    ta, tb = off * inv, (off + 1) * inv
    D = (B - A)[ei]
    P0 = A[ei] + D * ta[:, None]
    P1 = A[ei] + D * tb[:, None]
    s0, _ = project(P0)
    s1, _ = project(P1)
    sm, zm = project(0.5 * (P0 + P1))
    ix = np.clip(((sm[:, 0] - x0) / (x1 - x0) * W).astype(np.int64), 0, W - 1)
    iy = np.clip(((1.0 - (sm[:, 1] - y0) / (y1 - y0)) * H).astype(np.int64), 0, H - 1)
    zspan = max(zrange[1] - zrange[0], 1e-12)
    db = dep[iy, ix]
    vis = (zm - bias - zrange[0]) / zspan <= db
    n_plain = int(vis.sum())
    n_exempt = 0
    if segpid is not None:                               # 자기 부품 예외(깊이 근접 시)
        ex = ((pidmap[iy, ix] == segpid[ei]) &
              (((zm - zrange[0]) / zspan - db) <= selfband) & ~vis)
        n_exempt = int(ex.sum())
        vis |= ex
    # exempt 는 '깊이테스트는 떨어졌지만 자기 부품이라 살린' 조각 수다. 이 값이 크면
    # 예외가 그림을 지배한다는 뜻이므로 은선 품질을 의심할 근거가 된다(수치 게이트용).
    return (np.stack([s0[vis], s1[vis]], axis=1),
            dict(subsegs=tot, visible=int(vis.sum()), plain=n_plain,
                 exempt=n_exempt))


# ---------------------------------------------------------------- 렌더
def render_view(scene, path, az=52, el=20, title=None, light=(-0.3, -0.5, 0.8),
                bg="#eef1f5", figsize=(11, 8), *, fov=35.0, perspective=True,
                edges=True, shadow=True, cull=True, hlr=True, ss=2, dpi=130,
                edge_lw=0.5, edge_color=(0.09, 0.10, 0.13), edge_alpha=0.85,
                edge_max=260000, ground_z=None, dist_mult=4.6, depth_px=1600,
                contour=True, contour_alpha=0.9, depth_split=0.005,
                depth_budget=3500000, stats=None, verbose=False):
    """캐시된 scene 을 카메라 1대로 투영·셰이딩·정렬·그리기(tessellation 없음).

    주요 옵션
      perspective/dist_mult  원근 on/off 와 세기(작을수록 광각 왜곡이 커진다)
      edges/hlr/contour      특징선·은선제거·윤곽선. contour 와 hlr 은 같은 깊이
                             버퍼를 쓰므로 hlr=False 면 contour 도 꺼진다.
      cull                   폐합 판정된 부품만 후면 제거(안전측)
      ss/dpi/depth_px        출력 SSAA 배율, 기본 dpi, 깊이버퍼 가로 픽셀
      depth_split            깊이버퍼용 삼각형 세분 임계(깊이범위 대비 비율)
      depth_budget           세분 후 깊이버퍼 삼각형 상한. 뷰당 비용을 지배하는
                             단일 노브다 — matplotlib 래스터 비용은 캔버스 픽셀이
                             아니라 폴리곤 개수에 비례하기 때문(실측: depth_px 를
                             1600->1000 으로 줄여도 시간이 안 줄었다).

    stats 에 dict 를 주면 삼각형/에지/윤곽/그림자 통계가 채워진다(수치검증용)."""
    t0 = time.time()
    st = {} if stats is None else stats
    verts, faces = scene["verts"], scene["faces"]
    normals, base = scene["normals"], scene["base"]
    solid = scene.get("solid")
    kspec, kshin = scene.get("spec"), scene.get("shin")
    if solid is None:
        solid = np.zeros(len(faces), bool)
    if kspec is None:
        kspec = np.full(len(faces), 0.18, np.float32)
        kshin = np.full(len(faces), 20.0, np.float32)

    right, tup, fwd = _camera(az, el)
    R2c = np.stack([right, tup], axis=1)                # (3,2)
    Lw = np.array(light, float)
    Lw /= np.linalg.norm(Lw)

    lo, hi = scene["bbox"]
    center = (lo + hi) * 0.5
    radius = float(np.linalg.norm(hi - lo)) * 0.5 + 1e-6
    # 화면 범위는 투영 후 실측으로 다시 맞추므로(아래) fov 는 스케일만 정한다.
    # 실제 '원근 강도'를 지배하는 것은 카메라 거리/모형반경 비 = dist_mult 다.
    # 4.6 은 대략 표준~약망원 화각의 느낌 — 이보다 작으면 광각 왜곡이 심해진다.
    k = 1.0 / np.tan(np.radians(fov) * 0.5)
    dist = radius * (dist_mult if perspective else 1e4)
    if not perspective:
        k = dist
    eye = center + fwd * dist
    znear = max(1e-6, radius * 1e-4)

    def project(P):
        """월드점 (N,3) -> (정규화 스크린 (N,2), 카메라앞 거리 (N,))."""
        d = P - eye[None, :]
        z = -(d @ fwd)
        return (d @ R2c) * (k / np.maximum(z, znear))[:, None], z

    # --- 정점 투영 -------------------------------------------------------
    sxy, zv = project(verts)
    vis_v = zv > znear

    # --- 면 단위 -------------------------------------------------------
    tri_s = sxy[faces]                                  # (T,3,2)
    tri_z = zv[faces].mean(axis=1)
    keep = vis_v[faces].all(axis=1)
    ctr = verts[faces].mean(axis=1)
    view_dir = eye[None, :] - ctr                       # 면->눈
    view_dir /= np.maximum(np.linalg.norm(view_dir, axis=1), 1e-12)[:, None]
    nd = np.einsum("ij,ij->i", normals, view_dir)
    front = nd > 0
    if cull:
        keep &= ~(solid & ~front)                       # 닫힌 솔리드의 후면만 제거
    n_draw = int(keep.sum())
    st["tris_total"] = int(len(faces))
    st["tris_drawn"] = n_draw
    st["tris_culled"] = int(len(faces) - n_draw)
    if n_draw == 0:
        raise RuntimeError("nothing visible")

    # 셰이딩은 크리스 인지 스무딩 법선으로(패싯 밴딩 완화), 컬링/실루엣은 기하 법선으로
    n = scene.get("snormals")
    n = normals.copy() if n is None else n.astype(np.float64).copy()
    flip = (~solid) & (nd < 0)
    n[flip] *= -1
    ndv = np.abs(nd)

    # --- 셰이딩(선형공간) ------------------------------------------------
    Lf = -Lw + np.array([0.0, 0.0, 0.55])               # fill = key 반대 + 살짝 위
    Lf /= np.linalg.norm(Lf)
    NL = np.clip(n @ Lw, 0.0, 1.0)
    NF = np.clip(n @ Lf, 0.0, 1.0)
    hemi = 0.5 + 0.5 * n[:, 2]                          # 하늘/땅 앰비언트
    diff = 0.19 * hemi + 0.86 * NL + 0.26 * NF
    Hv = Lw[None, :] + view_dir
    Hv /= np.maximum(np.linalg.norm(Hv, axis=1), 1e-12)[:, None]
    NH = np.clip(np.einsum("ij,ij->i", n, Hv), 0.0, 1.0)
    spec = kspec * NH ** kshin * (NL > 0)
    fres = 0.10 * (1.0 - ndv) ** 3
    lin = base.astype(np.float64) ** 2.2 * diff[:, None] + (spec + fres)[:, None]
    bgl = np.array(matplotlib.colors.to_rgb(bg)) ** 2.2  # 공기원근(배경색 수렴)
    fz = np.clip((tri_z - (dist - radius)) / (2 * radius + 1e-9), 0, 1)
    lin = lin * (1 - 0.16 * fz)[:, None] + bgl[None, :] * (0.16 * fz)[:, None]
    cols = np.clip(lin, 0, 1) ** (1 / 2.2)

    # --- 깊이 정렬(화가 알고리즘) -----------------------------------------
    idx = np.flatnonzero(keep)
    order = idx[np.argsort(-tri_z[idx], kind="stable")]  # 먼 것부터
    polys = tri_s[order]

    # --- 화면 범위: 투영 실측 bbox + 여백. 깊이버퍼는 이 범위를 그대로 꽉 채우는
    # 자체 캔버스를 쓰므로(픽셀 매핑이 정의상 정확), 최종 그림의 종횡비와 무관하다.
    pts_all = polys.reshape(-1, 2)
    x0, x1 = float(pts_all[:, 0].min()), float(pts_all[:, 0].max())
    y0, y1 = float(pts_all[:, 1].min()), float(pts_all[:, 1].max())
    mx = (x1 - x0) * 0.05 + 1e-9
    my = (y1 - y0) * 0.07 + 1e-9
    x0, x1, y0, y1 = x0 - mx, x1 + mx, y0 - my, y1 + my
    lim = (x0, x1, y0, y1)
    dep_w = int(depth_px)
    dep_h = max(16, int(round(dep_w * (y1 - y0) / (x1 - x0))))
    if dep_h > 3 * dep_w:                               # 극단 세로형 방어
        dep_h = 3 * dep_w
        dep_w = max(16, int(round(dep_h * (x1 - x0) / (y1 - y0))))

    # --- 에지 선별(실루엣 + 크리스) ----------------------------------------
    segs = cmask = None
    st["edges_total"] = int(len(scene["e_v"])) if "e_v" in scene else 0
    st["edges_drawn"] = st["edge_subsegs"] = st["contour_px"] = 0
    st["depth_tris"] = st["pid_parts"] = st["pid_bits"] = st["depth_bits"] = 0
    st["edges_visible"] = st["edges_plain"] = st["edges_exempt"] = 0
    st["pid_wrapped"] = False
    if edges and "e_v" in scene and len(scene["e_v"]):
        ev, ef, crease = scene["e_v"], scene["e_f"], scene["e_crease"]
        f0, f1 = ef[:, 0], ef[:, 1]
        has2 = f1 >= 0
        sil = np.zeros(len(ev), bool)
        sil[has2] = front[f0[has2]] != front[f1[has2]]
        vis = front[f0].copy()
        vis[has2] |= front[f1[has2]]
        # contour(깊이 불연속) 를 쓰면 실루엣은 픽셀 단위로 완전하게 나오므로,
        # 선 패스는 크리스(진짜 형상 특징선)만 그린다. 곡면의 tessellation 실루엣
        # 에지를 같이 그리면 원통 안쪽에 짧은 '잔털' 선이 흩뿌려진다(실측).
        want = crease if contour else (sil | crease)
        sel = want & vis & vis_v[ev[:, 0]] & vis_v[ev[:, 1]]
        ei = np.flatnonzero(sel)
        if len(ei):
            slen = np.linalg.norm(sxy[ev[ei, 1]] - sxy[ev[ei, 0]], axis=1)
            pxw = (x1 - x0) / max(dep_w, 1.0)           # 출력 1픽셀의 데이터 폭
            ei, slen = ei[slen > pxw * 0.6], slen[slen > pxw * 0.6]
        if len(ei) > edge_max:                          # 긴 에지 우선
            sub = np.argpartition(-slen, edge_max)[:edge_max]
            ei = ei[sub]
        if len(ei):
            st["edges_drawn"] = int(len(ei))
            segw = verts[ev[ei]].astype(np.float64)     # (E,2,3)
            if hlr:
                zdr = zv[faces[order]]
                zrange = (float(zdr.min()), float(zdr.max()))
                zspan = max(zrange[1] - zrange[0], 1e-12)
                pid = scene.get("pid")
                pid_all = (np.ones(len(faces), np.int64) if pid is None
                           else pid.astype(np.int64))
                # ID 폭을 부품 수에 맞춰 정하고 남는 비트를 깊이에 준다. 8bit 해시
                # 고정이던 옛 방식은 252번째 부품부터 ID 가 충돌해, 충돌한 부품이
                # 서로의 은선에 '자기 가림' 예외를 내주며 에지가 새어 나왔다.
                npart = int(pid_all.max())
                id_bits, depth_bits, wrapped = _pack_id_bits(npart)
                idmask = (1 << id_bits) - 1
                dmax = (1 << depth_bits) - 1
                if wrapped:                              # 4095 부품 초과(비현실적)
                    pid_all = (pid_all - 1) % idmask + 1
                st["pid_parts"] = npart
                st["pid_bits"] = id_bits
                st["depth_bits"] = depth_bits
                st["pid_wrapped"] = bool(wrapped)
                dtw, dpid = _subdivide_deep(verts[faces[order]].astype(np.float64),
                                            pid_all[order], project,
                                            depth_split * zspan,
                                            budget=depth_budget)
                st["depth_tris"] = int(len(dtw))
                dsxy, dz = project(dtw.reshape(-1, 3))
                dsxy = dsxy.reshape(-1, 3, 2)
                dzc = dz.reshape(-1, 3).mean(axis=1)
                dord = np.argsort(-dzc, kind="stable")   # 깊이버퍼도 먼 것부터
                dn = np.clip((dzc[dord] - zrange[0]) / zspan, 0, 1)
                di = np.clip((dn * dmax).astype(np.int64), 0, dmax)
                code = (di << id_bits) | (dpid[dord] & idmask)
                dcol = np.stack([((code >> 16) & 255) / 255.0,
                                 ((code >> 8) & 255) / 255.0,
                                 (code & 255) / 255.0], axis=1)
                bgcode = dmax << id_bits                 # 깊이 1.0 · ID 0(배경 예약)
                bgcol = (((bgcode >> 16) & 255) / 255.0,
                         ((bgcode >> 8) & 255) / 255.0, (bgcode & 255) / 255.0)
                dep, pidmap = _depth_buffer(dsxy[dord], dcol, lim, dep_w, dep_h,
                                            bgcol, id_bits, dmax)
                if contour:
                    cmask = _contour_mask(dep, pidmap)
                    st["contour_px"] = int(cmask.sum())
                segpid = pid_all[ef[ei, 0]]
                segs, hst = _hlr(segw, segpid, project, _dilate_max(dep), pidmap,
                                 lim, zrange, bias=0.0025 * radius,
                                 selfband=depth_split * 1.5)
                st["edge_subsegs"] = hst["subsegs"]
                st["edges_visible"] = hst["visible"]
                st["edges_plain"] = hst["plain"]
                st["edges_exempt"] = hst["exempt"]
            else:
                segs = np.stack([sxy[ev[ei, 0]], sxy[ev[ei, 1]]], axis=1)
                st["edges_visible"] = int(len(ei))

    # --- 그림자 -------------------------------------------------------
    shadow_img = sh_ext = None
    st["shadow_tris"] = st["shadow_cells"] = 0
    if shadow:
        gz = float(lo[2]) if ground_z is None else float(ground_z)
        tri_w = verts[faces[order]].astype(np.float64)
        r = _shadow_layer(tri_w, Lw, gz, project)
        if r is not None:
            shadow_img, sh_ext = r
            st["shadow_tris"] = int(len(tri_w))
            st["shadow_cells"] = int((shadow_img > 0.02).sum())

    # --- 그리기 -------------------------------------------------------
    # 캔버스를 데이터 종횡비에 맞춰(= figsize 상자 안에 내접) 잡는다. 그래야 세로로
    # 긴 모형에서 좌우 여백이 화면의 3/4 를 먹는 v1 식 낭비가 없다.
    ytop = y1 + (y1 - y0) * 0.085 if title else y1
    sc_fit = min(figsize[0] / (x1 - x0), figsize[1] / (ytop - y0))
    fs = (max(2.0, (x1 - x0) * sc_fit), max(2.0, (ytop - y0) * sc_fit))
    eff_ss = ss if (_HAVE_PIL and ss > 1) else 1
    fig = plt.figure(figsize=fs, dpi=dpi * eff_ss)
    fig.patch.set_facecolor(bg)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_facecolor(bg)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, ytop)
    ax.axis("off")
    ax.imshow(_bg_gradient(bg), extent=(x0, x1, y0, ytop),
              interpolation="bilinear", zorder=-20, aspect="auto")
    if shadow_img is not None:
        rgba = np.zeros(shadow_img.shape + (4,), np.float32)
        rgba[..., 0:3] = np.array([0.05, 0.07, 0.11], np.float32)
        rgba[..., 3] = shadow_img * 0.42
        ax.imshow(rgba, extent=sh_ext, origin="lower", interpolation="bilinear",
                  zorder=-10, aspect="auto")
    # SSAA 를 쓰면 폴리곤 AA 는 끄는 편이 낫다: matplotlib 는 인접 폴리곤 경계에서
    # 양쪽을 배경과 블렌드해 '흰 실밥' 이음새를 남긴다(곡면 전체가 줄무늬로 보임).
    # AA 를 끄면 이음새가 사라지고, 계단은 2x 다운샘플이 없앤다. 속도도 빨라진다.
    ax.add_collection(PolyCollection(polys, facecolors=cols[order], edgecolors="none",
                                     antialiaseds=(eff_ss == 1), zorder=1))
    if segs is not None and len(segs):
        ax.add_collection(LineCollection(
            segs, colors=[tuple(np.asarray(edge_color, float)) + (edge_alpha,)],
            linewidths=edge_lw, zorder=2, capstyle="round"))
    if cmask is not None and cmask.any():
        crgba = np.zeros(cmask.shape + (4,), np.float32)
        crgba[..., 0:3] = np.asarray(edge_color, np.float32)
        crgba[..., 3] = cmask.astype(np.float32) * contour_alpha
        ax.imshow(crgba, extent=lim, origin="upper", interpolation="bilinear",
                  zorder=3, aspect="auto")
    if title:
        ax.text(0.5, 0.985, title, transform=ax.transAxes, ha="center", va="top",
                fontsize=13, color="#20242b", zorder=5)

    if eff_ss > 1:
        buf = io.BytesIO()
        fig.savefig(buf, format="png", facecolor=bg, pad_inches=0)
        plt.close(fig)
        buf.seek(0)
        im = Image.open(buf).convert("RGB")
        im = im.resize((max(1, im.width // eff_ss), max(1, im.height // eff_ss)),
                       Image.LANCZOS)
        im.save(path)
    else:
        fig.savefig(path, facecolor=bg, pad_inches=0)
        plt.close(fig)
    st["seconds"] = round(time.time() - t0, 2)
    st["ssaa"] = eff_ss
    if verbose:
        print("  [render] {p}\n    tris {d}/{t} (culled {c})  edges sel {e}/{et} "
              "subsegs {ss} visible {ev}  contour {cp}px  zbuf {dt} tris"
              "\n    shadow {n} tris / {sc} cells   {s}s  ssaa x{x}".format(
                  p=path, d=st["tris_drawn"], t=st["tris_total"], c=st["tris_culled"],
                  e=st["edges_drawn"], et=st["edges_total"], ss=st["edge_subsegs"],
                  ev=st.get("edges_visible", 0), cp=st["contour_px"],
                  dt=st["depth_tris"],
                  n=st["shadow_tris"],
                  sc=st["shadow_cells"], s=st["seconds"], x=eff_ss))
    return path


def render(comp, path, az=52, el=20, title=None, light=(-0.3, -0.5, 0.8),
           tol=0.4, bg="#eef1f5", figsize=(11, 8), **kw):
    """단일 뷰 편의 함수 = tessellate + 1뷰. 추가 옵션은 render_view 로 전달."""
    return render_view(tessellate_scene(comp, tol), path, az, el, title, light,
                       bg, figsize, **kw)
