"""Clean procedural face glass for robot heads whose decimated CAD mesh is too rough to colour directly.

The panel is a rounded rectangle in the head's front (y, z) plane. Its surface is a smooth quadratic fitted to the
front of the head mesh and pushed just proud of it, with a short side wall so no edge gap shows. Grid cells where the
mesh sits well behind that surface (eye marks, slot) are coloured as features on the glass.
"""
import numpy as np
from scipy.spatial import Delaunay


def front_x(tris, ys, zs):
    """z-buffer of the largest x of the mesh over a (y, z) grid; -inf where nothing is hit"""
    H = np.full((len(zs), len(ys)), -np.inf)
    y0, dy = ys[0], ys[1] - ys[0]; z0, dz = zs[0], zs[1] - zs[0]
    for t in tris:
        a, b, c = t
        ylo, yhi = min(a[1], b[1], c[1]), max(a[1], b[1], c[1]); zlo, zhi = min(a[2], b[2], c[2]), max(a[2], b[2], c[2])
        i0 = max(int(np.ceil((ylo - y0) / dy)), 0); i1 = min(int(np.floor((yhi - y0) / dy)), len(ys) - 1)
        j0 = max(int(np.ceil((zlo - z0) / dz)), 0); j1 = min(int(np.floor((zhi - z0) / dz)), len(zs) - 1)
        if i1 < i0 or j1 < j0: continue
        Y, Z = np.meshgrid(ys[i0:i1 + 1], zs[j0:j1 + 1])
        v0 = (b[1] - a[1], b[2] - a[2]); v1 = (c[1] - a[1], c[2] - a[2]); den = v0[0] * v1[1] - v1[0] * v0[1]
        if abs(den) < 1e-14: continue
        py, pz = Y - a[1], Z - a[2]
        u = (py * v1[1] - v1[0] * pz) / den; v = (v0[0] * pz - py * v0[1]) / den
        m = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
        if not m.any(): continue
        X = a[0] + u * (b[0] - a[0]) + v * (c[0] - a[0])
        sub = H[j0:j1 + 1, i0:i1 + 1]; np.maximum(sub, np.where(m, X, -np.inf), out=sub)
    return H


def rrect_inside(y, z, hw, z0, z1, r):
    cy = np.minimum(np.abs(y), hw - r); cz = np.clip(z, z0 + r, z1 - r)
    return np.hypot(np.maximum(np.abs(y) - cy, 0), np.where((z > z0 + r) & (z < z1 - r), 0, z - cz)) <= r + 1e-12


def rrect_loop(hw, z0, z1, r, step):
    pts = []
    for cy, cz, a0 in ((hw - r, z1 - r, 0), (-(hw - r), z1 - r, np.pi / 2), (-(hw - r), z0 + r, np.pi), (hw - r, z0 + r, 1.5 * np.pi)):
        n = max(4, int(np.ceil(r * np.pi / 2 / step)))
        for k in range(n):
            a = a0 + np.pi / 2 * k / n; pts.append((cy + r * np.cos(a), cz + r * np.sin(a)))
        # straight edge to the next corner
        a = a0 + np.pi / 2; sy, sz = cy + r * np.cos(a), cz + r * np.sin(a)
        nxt = {0: (-(hw - r), z1), 1: (-hw, z0 + r), 2: (hw - r, z0), 3: (hw, z1 - r)}[int(round(a0 / (np.pi / 2)))]
        L = np.hypot(nxt[0] - sy, nxt[1] - sz); m = int(L / step)
        for k in range(m): pts.append((sy + (nxt[0] - sy) * k / max(m, 1), sz + (nxt[1] - sz) * k / max(m, 1)))
    return np.array(pts)


def glass_panel(head, hw, z0, z1, r, step=0.0011, lift=0.0007, wall=0.004, deep=0.0022, max_feat=0.0004):
    """returns (tris, feature_mask) for a panel facing +x over the given head triangles"""
    ys = np.arange(-hw - 2 * step, hw + 2 * step, step); zs = np.arange(z0 - 2 * step, z1 + 2 * step, step)
    near = head[(head[:, :, 2].max(1) > z0 - 0.01) & (head[:, :, 2].min(1) < z1 + 0.01) & (np.abs(head[:, :, 1]).min(1) < hw + 0.01)]
    H = front_x(near, ys, zs)
    Y, Z = np.meshgrid(ys, zs); ins = rrect_inside(Y, Z, hw, z0, z1, r) & np.isfinite(H)
    A = lambda y, z: np.stack([np.ones_like(y), y, z, y * y, y * z, z * z], -1)
    keep = ins.copy()
    for _ in range(4):   # robust quadratic: ignore recesses (eyes, slot) behind the glass
        c, *_ = np.linalg.lstsq(A(Y[keep], Z[keep]), H[keep], rcond=None)
        res = H - A(Y, Z) @ c; keep = ins & (res > -0.0012)
    off = np.percentile(res[ins & keep], 99.5) + lift
    surf = lambda y, z: A(y, z) @ c + off
    # 2D triangulation: interior grid + exact boundary
    loop = rrect_loop(hw, z0, z1, r, step)
    gi = rrect_inside(Y, Z, hw - step * 0.6, z0 + step * 0.6, z1 - step * 0.6, max(r - step * 0.6, 1e-4))
    P2 = np.concatenate([loop, np.stack([Y[gi], Z[gi]], 1)])
    T = Delaunay(P2).simplices; cen = P2[T].mean(1)
    T = T[rrect_inside(cen[:, 0], cen[:, 1], hw, z0, z1, r)]
    P3 = np.stack([surf(P2[:, 0], P2[:, 1]), P2[:, 0], P2[:, 1]], 1)
    tri = P3[T]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); flip = n[:, 0] < 0; tri[flip] = tri[flip][:, [0, 2, 1]]
    # feature cells: mesh well behind the glass
    cen = tri.mean(1); iy = np.clip(np.round((cen[:, 1] - ys[0]) / step).astype(int), 0, len(ys) - 1); iz = np.clip(np.round((cen[:, 2] - zs[0]) / step).astype(int), 0, len(zs) - 1)
    # small recesses only (eyes, slot): large areas behind the fit are just the glass curving away
    from scipy import ndimage
    rec = ins & (H < A(Y, Z) @ c - deep); lab, nl = ndimage.label(rec); sz = np.bincount(lab.ravel())
    small = np.zeros(nl + 1, bool); small[1:] = sz[1:] < max_feat / step ** 2; rec = small[lab] & (lab > 0)
    feat = rec[iz, iy] & rrect_inside(cen[:, 1], cen[:, 2], hw - 0.004, z0 + 0.004, z1 - 0.004, max(r - 0.004, 0.001))
    # side wall round the edge, going back into the head
    L = loop; k = len(L); W = []
    for i in range(k):
        p, q = L[i], L[(i + 1) % k]
        a = np.array([surf(p[0], p[1]), p[0], p[1]]); b = np.array([surf(q[0], q[1]), q[0], q[1]])
        a2, b2 = a - [wall, 0, 0], b - [wall, 0, 0]
        W += [[a, a2, b2], [a, b2, b]]
    W = np.array(W); wn = np.cross(W[:, 1] - W[:, 0], W[:, 2] - W[:, 0]); mid = W.mean(1)
    out = np.einsum('ij,ij->i', wn[:, 1:], mid[:, 1:] - [0, (z0 + z1) / 2]) < 0; W[out] = W[out][:, [0, 2, 1]]
    # head faces under the glass are never seen and only poke through as specks: drop them
    hc = head.mean(1)
    hide = rrect_inside(hc[:, 1], hc[:, 2], hw - 0.0005, z0 + 0.0005, z1 - 0.0005, max(r - 0.0005, 1e-4)) & (hc[:, 0] > A(hc[:, 1], hc[:, 2]) @ c - 0.02)
    return tri, feat, W, hide


def rrect_sdf(y, z, hw, z0, z1, r):
    """signed distance to a rounded rectangle in the (y, z) plane (negative inside)"""
    zc = (z0 + z1) / 2; hz = (z1 - z0) / 2
    qy = np.abs(y) - (hw - r); qz = np.abs(z - zc) - (hz - r)
    return np.hypot(np.maximum(qy, 0), np.maximum(qz, 0)) + np.minimum(np.maximum(qy, qz), 0) - r


def cut_by_field(tris, f):
    """split triangles along the zero line of a per-vertex field (f has shape (n, 3)); the surface shape is unchanged"""
    keep = ~((f.min(1) < 0) & (f.max(1) > 0)); out = [tris[keep]]
    for t, v in zip(tris[~keep], f[~keep]):
        # rotate so vertex 0 is the one alone on its side
        s = np.sign(v); i = next(k for k in range(3) if s[k] != s[(k + 1) % 3] and s[k] != s[(k + 2) % 3])
        a, b, c = t[i], t[(i + 1) % 3], t[(i + 2) % 3]; fa, fb, fc = v[i], v[(i + 1) % 3], v[(i + 2) % 3]
        p = a + (b - a) * (fa / (fa - fb)); q = a + (c - a) * (fa / (fa - fc))
        out.append(np.array([[a, p, q], [p, b, c], [p, c, q]]))
    return np.concatenate(out)


def face_mask(head, hw, z0, z1, r, depth=0.012, step=0.001, xmin=-9.0, walls=False):
    """cut the head mesh exactly along the face outline and mark the triangles that belong to the face:
    inside the outline (seen from the front, +x) and no deeper than `depth` behind the frontmost surface there.
    Returns (tris, face, behind) where behind marks face triangles set back from the front (eyes, slot)."""
    for _ in range(1):
        f = rrect_sdf(head[:, :, 1], head[:, :, 2], hw, z0, z1, r)
        head = cut_by_field(head, f)
    ys = np.arange(-hw - 0.01, hw + 0.01, step); zs = np.arange(z0 - 0.01, z1 + 0.01, step)
    H = front_x(head, ys, zs)
    c = head.mean(1)
    iy = np.clip(np.round((c[:, 1] - ys[0]) / step).astype(int), 0, len(ys) - 1); iz = np.clip(np.round((c[:, 2] - zs[0]) / step).astype(int), 0, len(zs) - 1)
    fr = H[iz, iy]
    inside = rrect_sdf(c[:, 1], c[:, 2], hw, z0, z1, r) < 0
    n = np.cross(head[:, 1] - head[:, 0], head[:, 2] - head[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    near = inside & np.isfinite(fr) & (c[:, 0] > fr - depth) & (c[:, 0] > xmin)
    deep = near & (c[:, 0] < fr - 0.0015) & (c[:, 0] > fr - 0.009) & (rrect_sdf(c[:, 1], c[:, 2], hw, z0, z1, r) < -0.015)   # eye / slot recesses, well inside the outline
    sd = rrect_sdf(c[:, 1], c[:, 2], hw, z0, z1, r)
    edge_ok = (sd < -0.008) | (c[:, 0] > fr - 0.003)          # near the outline only the very front surface counts
    face = (near & edge_ok & (n[:, 0] > 0.35)) | deep          # glass faces forward; chin / brow undersides do not
    if walls == 'all': face = inside & (c[:, 0] > xmin)
    elif walls:   # recessed face: the panel and the inner walls of the frame (they face the centre, not outwards) are black
        zc = (z0 + z1) / 2; ry = c[:, 1]; rz = (c[:, 2] - zc) * (hw / ((z1 - z0) / 2)); rl = np.hypot(ry, rz) + 1e-9
        outward = (n[:, 1] * ry + n[:, 2] * rz) / rl
        face = inside & (c[:, 0] > xmin) & (n[:, 0] > -0.2) & ((n[:, 0] > 0.2) | (outward < 0.5))
    behind = deep
    return head, face, behind
