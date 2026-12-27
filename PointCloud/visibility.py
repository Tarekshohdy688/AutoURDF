"""Experimental fixed-camera masks. Metric optical-frame XYZ, depth along +Z."""
import numpy as np
from scipy.spatial.distance import cdist


def visible(xyz, depth, K, tau):
    h, w = depth.shape
    valid = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 0)
    ids = np.flatnonzero(valid)
    uvz = xyz[ids] @ K.T
    x, y = np.rint(uvz[:, :2] / uvz[:, 2:]).astype(int).T
    inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    ids, x, y = ids[inside], x[inside], y[inside]
    z = xyz[ids, 2]
    _, pixels = np.unique(y*w+x, return_inverse=True)
    front = np.full(len(ids), np.inf)
    np.minimum.at(front, pixels, z)
    d = depth[y, x]
    keep = np.zeros(len(xyz), bool)
    keep[ids] = np.isfinite(d) & (d > 0) & (z <= d+tau) & (z <= front[pixels]+tau)
    return keep


def masked_profiles(matrices, support, diagonal, minimum=3):
    """Compare distance profiles only over currently visible columns."""
    n = matrices.shape[1]
    scores = np.zeros((n, n))
    counts = np.zeros_like(scores)
    if diagonal <= 0 or support.shape != matrices.shape[:2]:
        raise ValueError("Invalid extent or support shape")
    for poses, ok in zip(matrices, support):
        ix = np.flatnonzero(ok)
        if len(ix) < 2:
            continue
        p = poses[ix, :3, 3]
        r = poses[ix, :3, :3].reshape(len(ix), 9)
        dp = cdist(p, p) / (2 * diagonal)
        dr = np.arccos(np.clip((r @ r.T - 1)/2, -1, 1)) / np.pi
        pair = np.ix_(ix, ix)
        scores[pair] += (cdist(dp, dp) + cdist(dr, dr)) * np.sqrt(n/len(ix))
        counts[pair] += 1
    if np.any(counts < minimum):
        raise ValueError("Insufficient shared frames for a dense graph. Capture more motion.")
    return scores / counts
