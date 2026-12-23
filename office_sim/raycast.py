"""Ray versus axis-aligned box intersection."""

from __future__ import annotations

import numpy as np

from office_sim.world import Box


def boxes_to_arrays(boxes: list[Box]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    mins = np.array([[b.xmin, b.ymin, b.zmin] for b in boxes], dtype=np.float64)
    maxs = np.array([[b.xmax, b.ymax, b.zmax] for b in boxes], dtype=np.float64)
    refl = np.array([b.reflectivity for b in boxes], dtype=np.int32)
    return mins, maxs, refl


def cast_rays(
    origin: np.ndarray,
    directions: np.ndarray,
    mins: np.ndarray,
    maxs: np.ndarray,
    max_range: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Return hit distance and box index for each ray. Misses have index -1."""
    origin = np.asarray(origin, dtype=np.float64)
    directions = np.asarray(directions, dtype=np.float64)
    n = directions.shape[0]
    best_t = np.full(n, max_range, dtype=np.float64)
    best_i = np.full(n, -1, dtype=np.int32)

    safe = np.where(np.abs(directions) < 1e-12, 1e-12, directions)
    inv = 1.0 / safe
    for i in range(mins.shape[0]):
        t1 = (mins[i] - origin) * inv
        t2 = (maxs[i] - origin) * inv
        tmin = np.minimum(t1, t2).max(axis=1)
        tmax = np.maximum(t1, t2).min(axis=1)
        hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin < best_t) & (tmin > 0.0)
        best_t = np.where(hit, tmin, best_t)
        best_i = np.where(hit, i, best_i)
    miss = best_i < 0
    best_t = np.where(miss, np.inf, best_t)
    return best_t, best_i
