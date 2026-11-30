"""External GMSL2 route tail for Marvin Pro / Gento Luna: from the arm's J1 base round the shoulder to the back of
the torso, two clips on the back, then down to a blue FAKRA plug hanging behind the body. Written into products.json."""
import sys, json, gzip, numpy as np
sys.path.insert(0, '/home/claude/lib')
from route import SDF, raycast, relax
M = '/home/claude/web/m/'

def load_bin(name):
    meta = json.load(open(M + name + '.json')); raw = gzip.decompress(open(M + name + '.bin', 'rb').read())
    out = {}
    for p in meta['parts']:
        v = np.frombuffer(raw, np.uint8, p['vcount'] * 16, p['voff']).reshape(-1, 16)
        q = v[:, :6].copy().view(np.uint16).astype(float) / 65535
        P = np.array(p['lo']) + q * np.array(p['ext'])
        I = np.frombuffer(raw, np.uint32 if p['idx32'] else np.uint16, p['icount'], p['ioff']).astype(int).reshape(-1, 3)
        out[p['name']] = P[I]
    return out, meta

def xf(X, p): return (X @ np.r_[p, 1])[:3]

PT = json.load(open(M + 'products.json'))
CL = 0.0062
for prod in (sys.argv[1:] or ['pro', 'luna']):
    body, _ = load_bin(prod); btris = np.concatenate(list(body.values()))
    for arm, XS in PT[prod].items():
        if arm.startswith('_'): continue
        A, ameta = load_bin('arm-' + arm)
        for s in 'LR':
            if s not in XS: continue
            X = np.array(XS[s]).reshape(4, 4).T; sg = 1.0 if s == 'L' else -1.0
            atris = A['arm' + s] @ X[:3, :3].T + X[:3, 3]
            sdf = SDF(np.concatenate([btris, atris]))
            rt = ameta['route' + s]; E = np.array([xf(X, p) for p in rt['ext']])
            bs = SDF(btris).query(E)[0] if 'bsdf' not in dir() else None
            inside = np.where(bs < 0.003)[0]; k = int(inside.max()) + 1 if len(inside) else 0
            k = min(k, len(E) - 4); S = E[k]
            # torso back: cast from behind (-x side) at a few heights next to the spine
            ox = 0.02 if prod == 'skye' else -0.6          # Skye: torso back faces the lifting column, cast from the gap
            def back(y, z):
                h, n = raycast(btris, np.array([ox, y, z]), np.array([1.0, 0, 0])); return h, n
            ys = S[1]
            ya, yb = (0.11, 0.095) if prod == 'skye' else (0.06, 0.03)
            c1h, c1n = back(sg * ya, S[2]); c2h, c2n = back(sg * yb, S[2] - 0.07)
            assert c1h is not None and c2h is not None, (prod, arm, s)
            c1 = c1h + c1n * CL; c2 = c2h + c2n * CL
            up = np.array([0, 0, 1.0]); fwd = np.array([1.0, 0, 0])
            mp = c2h + c2n * 0.03 - up * 0.13; ax = up
            boot = mp + ax * 0.042; pre = boot + ax * 0.014
            # leave the J1 base sideways-back, swing behind the shoulder, then onto the back
            o1 = S + np.array([-0.03, sg * 0.01, 0.0])
            anchors = [S, c1, c2, pre]
            knots = [S, o1]; fixed = [True, False]
            clips = []
            for i, (p, n) in enumerate(((c1, c1n), (c2, c2n))):
                t = anchors[i + 2] - anchors[i]; t = t - n * (t @ n); t /= np.linalg.norm(t)
                knots += [p - t * 0.009, p, p + t * 0.009]; fixed += [True] * 3; clips.append((p, t, n))
            knots += [pre, boot]; fixed += [True, True]
            Xp, sd = relax(knots, fixed, sdf, clear=0.0042, step=0.004, iters=400, hug=0.0)
            r5 = lambda v: [round(float(x), 5) for x in v]
            XS['back' + s] = dict(skip=k, pts=[r5(p) for p in Xp[::2]] + ([r5(Xp[-1])] if (len(Xp) - 1) % 2 else []),
                                  clips=[[r5(p), r5(t), r5(n)] for p, t, n in clips], conn=[r5(mp), r5(ax), r5(fwd)])
            print(prod, arm, s, 'skip', k, 'start', np.round(S, 3), 'clips', np.round(c1, 3), np.round(c2, 3), 'min sd', round(float(sd.min()), 4))
json.dump(PT, open(M + 'products.json', 'w'))
