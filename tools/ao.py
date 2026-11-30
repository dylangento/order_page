"""Baked per-vertex ambient occlusion (approximate, point-sampled).

For every vertex we look at nearby surface samples that lie above the vertex's tangent plane and add up the
solid angle they cover, cosine-weighted. That darkens crevices, joint gaps and contact areas, which is the main
cue a real render has and a plain real-time shader lacks.
"""
import numpy as np
from scipy.spatial import cKDTree

def uniform_samples(tris, spacing, seed=1):
    rng = np.random.default_rng(seed)
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a); ar = np.linalg.norm(n, axis=1) / 2; ok = ar > 1e-14
    a, b, c, n, ar = a[ok], b[ok], c[ok], n[ok] / (2 * ar[ok, None]), ar[ok]
    lam = ar / spacing ** 2; k = np.floor(lam).astype(int); k += rng.random(len(k)) < (lam - k)
    idx = np.repeat(np.arange(len(a)), k)
    u = rng.random(len(idx)); v = rng.random(len(idx)); f = u + v > 1; u[f] = 1 - u[f]; v[f] = 1 - v[f]
    return a[idx] + (b[idx] - a[idx]) * u[:, None] + (c[idx] - a[idx]) * v[:, None], n[idx]


def bake(P, N, tris, R=0.035, spacing=0.004, k=96, strength=1.0, despeckle=False):
    S, SN = uniform_samples(tris, spacing)
    tree = cKDTree(S)
    area = spacing ** 2
    q = P + N * (R * 0.45)                       # sphere centred above the surface: favours what is in front
    out = np.empty(len(P))
    B = 40000
    for a in range(0, len(P), B):
        p, n = P[a:a + B], N[a:a + B]
        d, i = tree.query(q[a:a + B], k=k, distance_upper_bound=R)
        ok = np.isfinite(d)
        i = np.where(ok, i, 0)
        v = S[i] - p[:, None]                     # vertex -> sample
        dist = np.linalg.norm(v, axis=2) + 1e-9
        cos_p = np.einsum('ijk,ik->ij', v, n) / dist          # how far above the tangent plane
        cos_q = np.abs(np.einsum('ijk,ijk->ij', SN[i], v)) / dist  # sample facing the vertex
        w = ok & (cos_p > 0.2) & (dist > spacing * 1.2)
        occ = np.where(w, area * cos_q * cos_p / np.maximum(dist, 0.004) ** 2, 0).sum(1) / np.pi
        out[a:a + B] = np.clip(1.0 - strength * occ, 0.35, 1.0)
    # blur over nearby vertices facing the same way: removes per-vertex sampling noise (streaks on long slivers)
    vt = cKDTree(P); d, nb = vt.query(P, k=24, distance_upper_bound=0.004)
    ok = np.isfinite(d); nb = np.where(ok, nb, 0)
    w = ok & (np.einsum('ijk,ik->ij', N[nb], N) > 0.7); w[:, 0] = True
    for _ in range(2):
        out = (out[nb] * w).sum(1) / np.maximum(w.sum(1), 1)
    if despeckle:   # isolated dark spots (CAD slivers, split vertices): share AO between coincident copies, then lift lone dark vertices
        d, nb = vt.query(P, k=48, distance_upper_bound=0.006)
        ok = np.isfinite(d); nb = np.where(ok, nb, 0)
        same = ok & (d < 1e-5)
        out = np.where(same, out[nb], 0).sum(1) / np.maximum(same.sum(1), 1)
        med = np.nanmedian(np.where(ok, out[nb], np.nan), 1)
        out = np.where(out < med - 0.05, med, out)
    return out
