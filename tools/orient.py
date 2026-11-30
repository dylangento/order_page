import numpy as np
from collections import deque
def orient(pos, f, majority=False):
    """make triangle winding consistent across manifold edges; each connected piece is then flipped so its signed volume is positive"""
    f0 = f; f = f.copy(); n = len(f)
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]); fid = np.tile(np.arange(n), 3)
    key = np.minimum(e[:, 0], e[:, 1]).astype(np.int64) * (len(pos) + 1) + np.maximum(e[:, 0], e[:, 1])
    o = np.argsort(key, kind='stable'); ks = key[o]
    adj = [[] for _ in range(n)]
    i = 0
    while i < len(ks):
        j = i
        while j + 1 < len(ks) and ks[j + 1] == ks[i]: j += 1
        if j == i + 1:
            a, b = o[i], o[j]; adj[fid[a]].append((fid[b], a, b)); adj[fid[b]].append((fid[a], b, a))
        i = j + 1
    def edge_dir(face, slot):  # directed edge of face `face` that matches the stored slot index
        k = slot // n; return (f[face, k], f[face, (k + 1) % 3])
    seen = np.zeros(n, bool); comp = np.full(n, -1); c = 0; flips = 0
    for s in range(n):
        if seen[s]: continue
        seen[s] = True; comp[s] = c; q = deque([s])
        while q:
            u = q.popleft()
            for v, su, sv in adj[u]:
                if seen[v]: continue
                eu = edge_dir(u, su); ev = edge_dir(v, sv)
                if eu == ev: f[v] = f[v][[0, 2, 1]]; flips += 1
                seen[v] = True; comp[v] = c; q.append(v)
        c += 1
    if majority:   # keep whichever winding most of each piece already had
        changed = np.any(f != f0, 1).astype(float)
        frac = np.bincount(comp, changed, c) / np.bincount(comp, minlength=c)
        back = frac[comp] > 0.5; f[back] = f[back][:, [0, 2, 1]]
        return f, flips, comp
    # signed volume per component
    p = pos[f]; vol = np.einsum('ij,ij->i', p[:, 0], np.cross(p[:, 1], p[:, 2]))
    cv = np.bincount(comp, vol, c)
    neg = cv[comp] < 0; f[neg] = f[neg][:, [0, 2, 1]]
    return f, flips, c

def components(nv, f):
    """connected pieces of a welded mesh (faces sharing a vertex); returns a label per face"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    r = np.concatenate([f[:, 0], f[:, 1]]); c = np.concatenate([f[:, 1], f[:, 2]])
    g = coo_matrix((np.ones(len(r)), (r, c)), shape=(nv, nv))
    _, lab = connected_components(g, directed=False)
    return lab[f[:, 0]]

def outward(tris, patch, region_lo, region_hi, h=0.0015):
    """flip edge-connected patches whose normals point into the solid: voxelise the surface, flood-fill the outside,
    then vote per patch on which side of each triangle is outside. Only triangles inside the region box are judged."""
    from scipy import ndimage
    from ao import uniform_samples
    lo = np.asarray(region_lo) - 4 * h; hi = np.asarray(region_hi) + 4 * h
    shp = np.ceil((hi - lo) / h).astype(int) + 1
    c = tris.mean(1); inr = np.all((c > region_lo) & (c < region_hi), 1)
    S, _ = uniform_samples(tris[np.all((tris.min(1) < hi) & (tris.max(1) > lo), 1)], h * 0.35)
    S = S[np.all((S >= lo) & (S < hi), 1)]
    occ = np.zeros(shp, bool); ij = ((S - lo) / h).astype(int); occ[tuple(ij.T)] = True
    occ = ndimage.binary_dilation(occ, iterations=1)
    free = ~occ; lab, _ = ndimage.label(free)
    border = np.unique(np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(), lab[:, -1].ravel(), lab[:, :, 0].ravel(), lab[:, :, -1].ravel()]))
    outside = np.isin(lab, border[border > 0])
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    def is_out(p):
        k = np.clip(((p - lo) / h).astype(int), 0, shp - 1); return outside[tuple(k.T)]
    po = is_out(c + n * 3 * h); ne = is_out(c - n * 3 * h)
    vote = np.where(inr & po & ~ne, 1, np.where(inr & ne & ~po, -1, 0))
    s = np.bincount(patch, vote, patch.max() + 1)
    flip = s[patch] < 0
    # small undecided patches (slivers cut off by T-junctions): agree with the surface right next to them
    from scipy.spatial import cKDTree
    size = np.bincount(patch)[patch]
    und = np.where(inr & (s[patch] == 0) & (size <= 30))[0]
    n2 = np.where(flip[:, None], -n, n); tr = cKDTree(c)
    for i in und:
        nb = [j for j in tr.query_ball_point(c[i], 0.0015) if patch[j] != patch[i]]
        if nb and (n2[nb] @ n[i]).mean() < -0.3: flip[i] = True
    return flip

def hidden(tris, region_lo, region_hi, h=0.0007, off=0.0016):
    """triangles inside the region that have no outside on either side (inner walls, internal parts)"""
    from scipy import ndimage
    from ao import uniform_samples
    lo = np.asarray(region_lo) - 6 * h; hi = np.asarray(region_hi) + 6 * h
    shp = np.ceil((hi - lo) / h).astype(int) + 1
    sel = np.all((tris.max(1) > lo) & (tris.min(1) < hi), 1)
    S, _ = uniform_samples(tris[sel], h * 0.3)
    S = S[np.all((S >= lo) & (S < hi), 1)]
    occ = np.zeros(shp, bool); occ[tuple(((S - lo) / h).astype(int).T)] = True
    seed = np.zeros(shp, bool); seed[0] = seed[-1] = True; seed[:, 0] = seed[:, -1] = True; seed[:, :, 0] = seed[:, :, -1] = True
    outside = ndimage.binary_propagation(seed & ~occ, mask=~occ)
    c = tris.mean(1); n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    inr = np.all((c > region_lo) & (c < region_hi), 1)
    def is_out(p):
        k = np.clip(((p - lo) / h).astype(int), 0, shp - 1); return outside[tuple(k.T)]
    vis = np.zeros(len(tris), bool)
    for o in (off, off * 1.6):
        vis |= is_out(c + n * o) | is_out(c - n * o)
    return inr & ~vis

def inner_layer(tris, reach=0.004):
    """triangles that have another surface just outside them along their normal (inner skins of a decimated shell)"""
    from scipy.spatial import cKDTree
    c = tris.mean(1); e1 = tris[:, 1] - tris[:, 0]; e2 = tris[:, 2] - tris[:, 0]
    n = np.cross(e1, e2); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    rad = np.linalg.norm(tris - c[:, None], axis=2).max(1)
    tr = cKDTree(c); R = reach + rad.max()
    out = np.zeros(len(tris), bool)
    for i in range(len(tris)):
        nb = np.array([j for j in tr.query_ball_point(c[i], min(R, reach + 0.03)) if j != i])
        if not len(nb): continue
        o = c[i] + n[i] * 1e-5; d = n[i]
        v0 = tris[nb, 0]; a1 = e1[nb]; a2 = e2[nb]
        p = np.cross(d, a2); det = np.einsum('ij,ij->i', a1, p); ok = np.abs(det) > 1e-14
        inv = np.where(ok, 1 / np.where(ok, det, 1), 0); tv = o - v0
        u = np.einsum('ij,ij->i', tv, p) * inv; q = np.cross(tv, a1)
        v = (q @ d) * inv; s = np.einsum('ij,ij->i', a2, q) * inv
        if np.any(ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (s > 0) & (s < reach)): out[i] = True
    return out

def inside_of(shell, pts, h=0.0015):
    """True for points enclosed by the (roughly closed) shell surface, by voxel flood fill from the outside"""
    from scipy import ndimage
    from ao import uniform_samples
    p = shell.reshape(-1, 3); lo = p.min(0) - 5 * h; hi = p.max(0) + 5 * h
    shp = np.ceil((hi - lo) / h).astype(int) + 1
    S, _ = uniform_samples(shell, h * 0.3)
    occ = np.zeros(shp, bool); occ[tuple(((S - lo) / h).astype(int).T)] = True
    occ = ndimage.binary_dilation(occ)
    seed = np.zeros(shp, bool); seed[0] = seed[-1] = True; seed[:, 0] = seed[:, -1] = True; seed[:, :, 0] = seed[:, :, -1] = True
    outside = ndimage.binary_propagation(seed & ~occ, mask=~occ)
    k = ((pts - lo) / h).astype(int); ok = np.all((k >= 0) & (k < shp), 1)
    res = np.zeros(len(pts), bool); kk = k[ok]
    res[ok] = ~outside[tuple(kk.T)] & ~occ[tuple(kk.T)]
    return res

def agree_neighbours(tris, r=0.006, thr=-0.5, sel=None):
    """flip faces whose normal opposes the area-weighted normal of the surface around them (decimated meshes)"""
    from scipy.spatial import cKDTree
    c = tris.mean(1); n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); a = np.linalg.norm(n, axis=1)
    u = n / (a[:, None] + 1e-30); tr = cKDTree(c); flip = np.zeros(len(tris), bool)
    idx = np.arange(len(tris)) if sel is None else np.where(sel)[0]
    for i in idx:
        nb = [j for j in tr.query_ball_point(c[i], r) if j != i]
        if len(nb) < 3: continue
        m = (n[nb]).sum(0); m /= np.linalg.norm(m) + 1e-30
        if u[i] @ m < thr: flip[i] = True
    out = tris.copy(); out[flip] = out[flip][:, [0, 2, 1]]
    return out, int(flip.sum())

def drop_folds(pos, f):
    """decimation leaves folded-over faces on non-manifold edges (3+ faces); drop the ones that point against the rest"""
    n = np.cross(pos[f[:, 1]] - pos[f[:, 0]], pos[f[:, 2]] - pos[f[:, 0]])
    e = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1); fid = np.tile(np.arange(len(f)), 3)
    key = e[:, 0].astype(np.int64) * (len(pos) + 1) + e[:, 1]
    o = np.argsort(key, kind='stable'); ks = key[o]; drop = np.zeros(len(f), bool)
    starts = np.r_[0, np.where(np.diff(ks))[0] + 1, len(ks)]
    for a, b in zip(starts[:-1], starts[1:]):
        if b - a < 3: continue
        fs = fid[o[a:b]]; nn = n[fs]; u = nn / (np.linalg.norm(nn, axis=1, keepdims=True) + 1e-30)
        for k, i in enumerate(fs):
            rest = np.delete(nn, k, 0).sum(0)
            if u[k] @ rest / (np.linalg.norm(rest) + 1e-30) < -0.3: drop[i] = True
    return f[~drop], int(drop.sum())

def air_slivers(tris, emin=0.05, gap=0.004):
    """long thin triangles that span open air (decimation artefacts): their centroid is far from the rest of the surface"""
    from scipy.spatial import cKDTree
    from ao import uniform_samples
    e = np.stack([np.linalg.norm(tris[:, 1] - tris[:, 0], axis=1), np.linalg.norm(tris[:, 2] - tris[:, 1], axis=1), np.linalg.norm(tris[:, 0] - tris[:, 2], axis=1)], 1).max(1)
    a = np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1) / 2
    cand = (e > emin) & (a / (e * e) < 0.05)
    if not cand.any(): return cand
    S, _ = uniform_samples(tris[~cand], 0.0015); tr = cKDTree(S)
    c = tris[cand].mean(1); q = np.concatenate([c, (tris[cand][:, 0] + c) / 2, (tris[cand][:, 1] + c) / 2, (tris[cand][:, 2] + c) / 2])
    d, _ = tr.query(q); d = d.reshape(4, -1).max(0)
    out = np.zeros(len(tris), bool); out[np.where(cand)[0][d > gap]] = True
    return out

def taubin(pos, f, it=12, lam=0.5, mu=-0.53, feature_deg=55, smooth_border=False):
    """Taubin (shrink-free) smoothing of a welded mesh; open-boundary and sharp-crease vertices stay put"""
    from scipy.sparse import coo_matrix
    n = len(pos); e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    key = np.minimum(e[:, 0], e[:, 1]) * (n + 1) + np.maximum(e[:, 0], e[:, 1]); u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    fixed = np.zeros(n, bool); be = e[cnt[inv] != 2]; fixed[be.ravel()] = True
    fn = np.cross(pos[f[:, 1]] - pos[f[:, 0]], pos[f[:, 2]] - pos[f[:, 0]]); fn /= np.linalg.norm(fn, axis=1, keepdims=True) + 1e-30
    fid = np.tile(np.arange(len(f)), 3); o = np.argsort(inv)
    cs = np.cos(np.radians(feature_deg)); s = inv[o]; fo = fid[o]
    pair = np.where(np.diff(s) == 0)[0]
    sharp = np.einsum('ij,ij->i', fn[fo[pair]], fn[fo[pair + 1]]) < cs
    fixed[e[o][pair[sharp]].ravel()] = True
    A = coo_matrix((np.ones(len(e) * 2), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]])), shape=(n, n)).tocsr(); A.data[:] = 1
    deg = np.asarray(A.sum(1)).ravel(); P = pos.copy()
    # open edges are smoothed along themselves (1-D), which removes saw-tooth borders without pulling them inward
    B = coo_matrix((np.ones(len(be) * 2), (np.r_[be[:, 0], be[:, 1]], np.r_[be[:, 1], be[:, 0]])), shape=(n, n)).tocsr(); B.data[:] = 1
    bdeg = np.asarray(B.sum(1)).ravel(); onb = bdeg == 2
    for k in range(it):
        for w in (lam, mu):
            d = A @ P / np.maximum(deg, 1)[:, None] - P; d[fixed] = 0
            if smooth_border: db = B @ P / np.maximum(bdeg, 1)[:, None] - P; d[onb] = db[onb]
            P = P + w * d
    return P
