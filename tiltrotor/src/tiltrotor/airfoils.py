"""Airfoil resolver — lets a design use a CUSTOM (optimized) section, not just a
catalogue name, everywhere in the pipeline (aero, solid, structure, drawings).

Every consumer builds its airfoil through `resolve(name)` instead of
`asb.Airfoil(name)`. For a normal catalogue/NACA name this is exactly
`asb.Airfoil(name)` (fully backward-compatible). A custom shape (e.g. the adjoint-
optimized section, XFOIL-verified) is registered once with `register(name, coords)`
and then resolves by that name — so the SAME optimized geometry flows into the 3-D
loft, the drag polar, the structural thickness and the drawings.

In-process registry (generate.py runs the whole optimize->shape-opt->export flow in
one process); nothing is persisted to disk.
"""
from __future__ import annotations

import aerosandbox as asb

_REGISTRY: dict = {}          # name -> Nx2 coordinate array (unit chord, Selig order)


def register(name: str, coordinates) -> None:
    """Register a custom airfoil's coordinates under `name` for this process."""
    _REGISTRY[name] = coordinates


def is_custom(name: str) -> bool:
    return name in _REGISTRY


def resolve(name: str) -> asb.Airfoil:
    """Return an asb.Airfoil for `name` — the registered custom shape if present,
    otherwise the catalogue/NACA airfoil (identical to asb.Airfoil(name))."""
    if name in _REGISTRY:
        return asb.Airfoil(name=name, coordinates=_REGISTRY[name])
    return asb.Airfoil(name)
