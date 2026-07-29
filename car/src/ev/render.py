"""공용 사실적 렌더러 — build123d Compound -> 조명 셰이딩 PNG.

직접 정사영(orthographic): 카메라 회전행렬을 명시 정의 -> 삼각형 투영 -> 법선 Lambertian
음영 -> 깊이정렬(back-to-front) -> matplotlib 2D PolyCollection. mpl 3D의 방향/가림
불확실성을 제거하고 완전 제어. 외부 렌더엔진 없이 자족.
"""
from __future__ import annotations
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import build123d as bd

MATCOLOR = {
    "AL": (0.74, 0.76, 0.80), "STEEL": (0.55, 0.57, 0.61), "METAL": (0.55, 0.57, 0.61),
    "MOTOR": (0.34, 0.36, 0.40), "COPPER": (0.72, 0.45, 0.20),
    "TIRE": (0.11, 0.11, 0.12), "RIM": (0.80, 0.82, 0.86),
    "PLA": (0.16, 0.52, 0.86), "TPU": (0.17, 0.18, 0.22), "SEAT": (0.40, 0.10, 0.12),
    "CELL": (0.18, 0.60, 0.45), "BATT": (0.20, 0.55, 0.50),
}
DEFAULT = (0.58, 0.61, 0.66)


def _basecolor(label):
    if not label:
        return DEFAULT
    up = label.upper()
    for k, v in MATCOLOR.items():
        if k in up:
            return v
    return DEFAULT


def _camera(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    f = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])  # 시선(카메라->원점 반대)
    up = np.array([0, 0, 1.0])
    right = np.cross(f, up); right /= np.linalg.norm(right)
    tup = np.cross(right, f)
    return right, tup, f


def tessellate_scene(comp, tol=0.4):
    """comp를 1회 tessellate -> 전역 삼각형(tris)·법선(normals)·기본색(base). 뷰 무관.
    다뷰 렌더 시 캐시해 재사용(P8: 뷰당 재tessellation 제거)."""
    items = []
    def walk(c, acc):
        if getattr(c, "children", None):
            newacc = acc * c.location
            for ch in c.children:
                walk(ch, newacc)
        else:
            items.append((acc * c, getattr(c, "label", None)))
    walk(comp, bd.Location())

    all_tris, all_n, all_base = [], [], []
    for c, label in items:
        base = np.array(_basecolor(label))
        try:
            verts, faces = c.tessellate(tol)
        except Exception:
            continue
        if not len(verts) or not len(faces):
            continue
        P = np.array([[v.X, v.Y, v.Z] for v in verts])
        F = np.asarray(faces, dtype=np.int64)
        tris = P[F]
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        ln = np.linalg.norm(n, axis=1)
        ok = ln > 1e-9
        if not ok.any():
            continue
        tris, n = tris[ok], n[ok] / ln[ok, None]
        all_tris.append(tris); all_n.append(n)
        all_base.append(np.repeat(base[None, :], len(tris), axis=0))
    if not all_tris:
        raise RuntimeError("no triangles")
    return dict(tris=np.concatenate(all_tris), normals=np.concatenate(all_n),
                base=np.concatenate(all_base))


def render_view(scene, path, az=52, el=20, title=None, light=(-0.3, -0.5, 0.8),
                bg="#eef1f5", figsize=(11, 8)):
    """캐시된 scene을 특정 카메라로 투영·음영·정렬·그리기(tessellation 없음, 빠름)."""
    right, tup, fwd = _camera(az, el)
    L = np.array(light, float); L /= np.linalg.norm(L)
    tris, normals, base = scene["tris"], scene["normals"], scene["base"]
    n = normals.copy()
    n[n @ fwd < 0] *= -1                          # 후면 법선(뷰 의존, 저비용)
    sh = 0.28 + 0.72 * np.clip(n @ L, 0.0, 1.0)
    cols = np.clip(base * sh[:, None], 0, 1)
    R2 = np.stack([right, tup], axis=1)
    xy = tris @ R2                                # (T,3,2)
    depths = tris.mean(axis=1) @ fwd
    order = np.argsort(depths)
    polys2d = list(xy[order]); cols = cols[order]

    fig, ax = plt.subplots(figsize=figsize, dpi=130)
    fig.patch.set_facecolor(bg); ax.set_facecolor(bg)
    ax.add_collection(PolyCollection(polys2d, facecolors=cols, edgecolors="none", antialiaseds=True))
    allpts = xy.reshape(-1, 2)
    ax.set_xlim(allpts[:, 0].min(), allpts[:, 0].max())
    ax.set_ylim(allpts[:, 1].min(), allpts[:, 1].max())
    ax.set_aspect("equal"); ax.axis("off")
    if title:
        ax.set_title(title, fontsize=13, color="#1a1a1a", pad=10)
    fig.savefig(path, bbox_inches="tight", facecolor=bg, pad_inches=0.2)
    plt.close(fig)
    return path


def render(comp, path, az=52, el=20, title=None, light=(-0.3, -0.5, 0.8),
           tol=0.4, bg="#eef1f5", figsize=(11, 8)):
    """단일 뷰 편의 함수 = tessellate + 1뷰."""
    return render_view(tessellate_scene(comp, tol), path, az, el, title, light, bg, figsize)
