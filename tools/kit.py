"""KernelMind Apex RoboTele Kit (VR teleoperation kit for Marvin Pro) as simple procedural parts.

Kit frame: box centred on the origin, bottom on z = 0, front (lid opening side) towards +x.
Every moving part is built in its own local frame:
  tk_box   tray, kit frame
  tk_lid   lid, hinge frame (hinge line along y at x = -BW/2, z = BH; lid extends towards +x)
  tk_case  Meta Quest 3 carry case (lower shell), sits in the tray; local origin at its bottom centre
  tk_clid  case lid, hinge frame (hinge along y at the case's back top edge)
  tk_quest headset + controllers, resting in the case; local origin = case bottom centre
  tk_hub   UGREEN USB-C gigabit adapter, local origin at its centre on the floor
  tk_cable green industrial Ethernet cable, coiled
  tk_usb   Kingston USB drive
"""
import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BW, BD, BH, WALL = 0.50, 0.42, 0.14, 0.006
SRC = '/home/claude/dl/tk/'
TEXOUT = '/home/claude/web/m/'


def box(lo, hi):
    x0, y0, z0 = lo; x1, y1, z1 = hi
    v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return np.array([[v[a], v[b], v[c]] for a, b, c in f], float)


def rrect_loop(w, d, r, n=10):
    pts = []
    for cx, cy, a0 in ((w / 2 - r, d / 2 - r, 0), (-w / 2 + r, d / 2 - r, 90), (-w / 2 + r, -d / 2 + r, 180), (w / 2 - r, -d / 2 + r, 270)):
        for k in range(n + 1):
            a = math.radians(a0 + 90 * k / n); pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return np.array(pts)


def prism(loop, z0, z1, top=True, bottom=True, bevel=0.0):
    """extruded closed loop with optional caps; bevel shrinks the top outline for a softer look"""
    n = len(loop); c = loop.mean(0); out = []
    L0 = np.c_[loop, np.full(n, z0)]
    L1 = np.c_[c + (loop - c) * (1 - bevel), np.full(n, z1)]
    for i in range(n):
        j = (i + 1) % n
        out += [[L0[i], L0[j], L1[j]], [L0[i], L1[j], L1[i]]]
    C0 = np.r_[c, z0]; C1 = np.r_[c, z1]
    if bottom: out += [[C0, L0[(i + 1) % n], L0[i]] for i in range(n)]
    if top: out += [[C1, L1[i], L1[(i + 1) % n]] for i in range(n)]
    return np.array(out)


def torus(R, r, n=64, m=14, sx=1.0, sy=1.0):
    out = []
    for i in range(n):
        for j in range(m):
            def P(a, b):
                return [(R + r * math.cos(b)) * math.cos(a) * sx, (R + r * math.cos(b)) * math.sin(a) * sy, r * math.sin(b)]
            a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n; b0, b1 = 2 * math.pi * j / m, 2 * math.pi * (j + 1) / m
            out += [[P(a0, b0), P(a1, b0), P(a1, b1)], [P(a0, b0), P(a1, b1), P(a0, b1)]]
    return np.array(out)


def cylinder(r, z0, z1, n=24):
    loop = np.array([(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)])
    return prism(loop, z0, z1)


def text_quads(lines, width, px):
    """rasterised text lines -> flat quads in the xy plane (text reads along +y... rotated later), centred on 0"""
    font_b = '/usr/share/fonts/truetype/google-fonts/Poppins-Bold.ttf'
    S = 4; Wpx = int(width / px)
    canvas = Image.new('L', (Wpx, 2000), 0); dr = ImageDraw.Draw(canvas); y = 0
    for txt, size, xoff in lines:
        f = ImageFont.truetype(font_b, int(size / px))
        dr.text((int(xoff / px), y), txt, fill=255, font=f); bb = dr.textbbox((0, 0), txt, font=f); y += int((bb[3] + size * 0.35 / px))
    a = np.array(canvas)[:y] > 110; H = a.shape[0]
    out = []
    for j in range(H):
        row = a[j]; i = 0
        while i < len(row):
            if not row[i]: i += 1; continue
            k = i
            while k < len(row) and row[k]: k += 1
            x0, x1 = i * px - width / 2, k * px - width / 2; y0, y1 = (H / 2 - j - 1) * px, (H / 2 - j) * px
            out += [[[x0, y0, 0], [x1, y0, 0], [x1, y1, 0]], [[x0, y0, 0], [x1, y1, 0], [x0, y1, 0]]]
            i = k
    return np.array(out), H * px



def read_textured(path, skip_hinge=False):
    """glTF triangles with node transforms; per-corner UVs and a textured flag per triangle; node index per triangle"""
    import json, struct, io
    from glb import _quat, CT, NC
    b = open(path, 'rb').read(); jl = struct.unpack('<I', b[12:16])[0]; js = json.loads(b[20:20 + jl]); B = b[20 + jl + 8:]
    def acc(i):
        a = js['accessors'][i]; bv = js['bufferViews'][a['bufferView']]
        off = bv.get('byteOffset', 0) + a.get('byteOffset', 0); n = a['count']; c = NC[a['type']]; dt = CT[a['componentType']]
        st = bv.get('byteStride'); isz = np.dtype(dt).itemsize
        if st and st != c * isz:
            arr = np.frombuffer(B[off:off + st * n], np.uint8).reshape(n, st)[:, :c * isz].copy().view(dt)
        else:
            arr = np.frombuffer(B, dt, n * c, off)
        arr = arr.reshape(n, c).astype(np.float64)
        if a.get('normalized'): arr /= {np.uint8: 255, np.uint16: 65535}[dt]
        return arr
    def local(n):
        if 'matrix' in n: return np.array(n['matrix']).reshape(4, 4).T
        M = np.eye(4); M[:3, :3] = _quat(n.get('rotation', [0, 0, 0, 1])) @ np.diag(n.get('scale', [1, 1, 1])); M[:3, 3] = n.get('translation', [0, 0, 0]); return M
    T_, C_, M_, U_, X_, N_ = [], [], [], [], [], []
    def visit(i, P):
        n = js['nodes'][i]; L = local(n)
        if skip_hinge and n.get('name', '').startswith('Lid hinge'): L = np.eye(4); L[:3, 3] = n['translation']
        M = P @ L
        if 'mesh' in n:
            for p in js['meshes'][n['mesh']]['primitives']:
                V = acc(p['attributes']['POSITION']); I = acc(p['indices']).astype(int).reshape(-1, 3) if 'indices' in p else np.arange(len(V)).reshape(-1, 3)
                V = V @ M[:3, :3].T + M[:3, 3]
                mat = js['materials'][p['material']] if 'material' in p else {}; pb = mat.get('pbrMetallicRoughness', {})
                tx = 'baseColorTexture' in pb and 'TEXCOORD_0' in p['attributes']
                UV = acc(p['attributes']['TEXCOORD_0']) if tx else np.zeros((len(V), 2))
                T_.append(V[I]); C_.append(np.tile(pb.get('baseColorFactor', [.8, .8, .8, 1])[:3], (len(I), 1)))
                M_.append(np.full(len(I), pb.get('metallicFactor', 1.0))); U_.append(UV[I]); X_.append(np.full(len(I), tx)); N_.append(np.full(len(I), i))
        for c in n.get('children', []): visit(c, M)
    for i in js['scenes'][js.get('scene', 0)]['nodes']: visit(i, np.eye(4))
    imgs = []
    for im in js.get('images', []):
        bv = js['bufferViews'][im['bufferView']]; o = bv.get('byteOffset', 0); imgs.append(Image.open(io.BytesIO(B[o:o + bv['byteLength']])))
    return dict(tris=np.concatenate(T_), col=np.concatenate(C_), metal=np.concatenate(M_), uv=np.concatenate(U_), textured=np.concatenate(X_),
                node=np.concatenate(N_), names=[n.get('name') for n in js['nodes']], images=imgs)


def conv(t): return t[..., [0, 2, 1]] * [1, -1, 1]          # glTF y-up -> z-up
def lin2s(c): return np.clip(c, 0, 1) ** (1 / 2.2)
def mats_of(c, metal, PLASTIC, GENERIC, ALU): return np.where(metal > 0.5, ALU, np.where(c.mean(1) > 0.6, PLASTIC, GENERIC))


def _nodes(path):
    import json, struct
    b = open(path, 'rb').read(); jl = struct.unpack('<I', b[12:16])[0]; return json.loads(b[20:20 + jl])['nodes']


def case_parts(path, names, PLASTIC, GENERIC, ALU):
    """clamshell VR case: lower shell, lid (hinge frame, lid flat open towards +x) and the headset kit inside"""
    Q = read_textured(path, skip_hinge=True)
    def qsel(sel, hinge_local=False):
        k = np.isin(Q['node'], [Q['names'].index(n) for n in sel]); t = Q['tris'][k]
        if hinge_local: t = t - [0.119, 0.056, 0]
        return conv(t), lin2s(Q['col'][k]), Q['metal'][k]
    shell = ['Protective shell', 'Protective shell zip', 'Hinge webbing', 'Insert', 'Carry handle']
    lidn = ['Lid inner lining', 'Lid inner lining zip', 'Lid pocket', 'Pocket zip']
    rest = [n for n in Q['names'] if n and n not in shell + lidn and not n.startswith('Lid hinge')]
    out = []
    for name, sel, hl in zip(names, (shell, lidn, rest), (False, True, False)):
        t, c, m = qsel(sel, hl); out.append((name, t, c, mats_of(c, m, PLASTIC, GENERIC, ALU), 0.00002, 35))
    return out


def floor_part(name, path, PLASTIC, GENERIC, ALU):
    """loose item on the floor: centred in x/y, resting on z = 0"""
    G = read_textured(path); t = conv(G['tris']); p = t.reshape(-1, 3)
    t = t - [(p[:, 0].min() + p[:, 0].max()) / 2, (p[:, 1].min() + p[:, 1].max()) / 2, p[:, 2].min()]
    c = lin2s(G['col']); return (name, t, c, mats_of(c, G['metal'], PLASTIC, GENERIC, ALU), 0.00002, 35)


def build_mob(PLASTIC, GENERIC, ALU):
    """Gento Luna / Skye: PICO kit for the teleoperation box, and the accessories shipped with the robot"""
    S = '/home/claude/dl/ls/'
    parts = case_parts(S + 'PICO-4-Ultra-Trackers-in-Open-Case.glb', ('tk_pcase', 'tk_pclid', 'tk_pico'), PLASTIC, GENERIC, ALU)
    # the kit has 3 motion trackers; the model holds 2 in the insert, so a third (copy of the left one) sits in the lid pocket
    G = read_textured(S + 'PICO-4-Ultra-Trackers-in-Open-Case.glb', skip_hinge=True)
    k = np.isin(G['node'], [i for i, n in enumerate(G['names']) if n in ('Folded ankle strap', 'Green strap tab', 'Tracker button')]
                + [c for i, nd in enumerate(_nodes(S + 'PICO-4-Ultra-Trackers-in-Open-Case.glb')) if nd.get('name') == 'Left PICO Motion Tracker' for c in nd.get('children', [])])
    t = conv(G['tris'][k]); q = t.reshape(-1, 3)
    t = t - [(q[:, 0].min() + q[:, 0].max()) / 2 - 0.119, (q[:, 1].min() + q[:, 1].max()) / 2 - 0.02, q[:, 2].min() + 0.018]   # pocket centre, on the pocket
    c = lin2s(G['col'][k]); m = mats_of(c, G['metal'][k], PLASTIC, GENERIC, ALU)
    n, lt, lc, lm, cell, cr = parts[1]
    parts[1] = (n, np.concatenate([lt, t]), np.concatenate([lc, c]), np.concatenate([lm, m]), cell, cr)
    for name, f in (('inc_pad', '../gs/GameSir-Controller-v2'), ('inc_dock', '../gs/GameSir-Charging-Dock-v2'), ('inc_485', 'Shengwei-USB-A-Serial-Debug-Adapter'),
                    ('inc_harness', 'Debug-Breakout-Harness'), ('inc_charger', '../ch/Portable-Charger-Assembly'), ('inc_mains', '../ch/Detachable-Mains-Cord'), ('inc_switch', 'UGREEN-9-Port-2p5GbE-Switch'),
                    ('opt_dock', '../cs/Mobile-Base-Home-Dock'), ('opt_bay', '../cs/Battery-Charging-Station'),
                    ('opt_bat_luna', '../bat/Luna-Mobile-Base-Battery'), ('opt_bat_skye', '../bat/Skye-Mobile-Base-Battery')):   # optional: auto-docking charger, battery charging station
        parts.append(floor_part(name, S + f + '.glb', PLASTIC, GENERIC, ALU))
    return parts

def build(srgb, PAINT, PLASTIC, ALU, GENERIC):
    parts = []
    BLACK_P = srgb('#151517'); WHITE = srgb('#f2f2f0')
    def add(name, items):
        t = np.concatenate([x[0] for x in items]); c = np.concatenate([np.tile(x[1], (len(x[0]), 1)) for x in items]); m = np.concatenate([np.full(len(x[0]), x[2]) for x in items])
        parts.append((name, t, c, m, 0.00002, 40))
    # tray: bottom + 4 walls (outer and inner faces)
    t = [box([-BW / 2, -BD / 2, 0], [BW / 2, BD / 2, WALL])]
    t += [box([-BW / 2, -BD / 2, 0], [BW / 2, -BD / 2 + WALL, BH]), box([-BW / 2, BD / 2 - WALL, 0], [BW / 2, BD / 2, BH]),
          box([-BW / 2, -BD / 2, 0], [-BW / 2 + WALL, BD / 2, BH]), box([BW / 2 - WALL, -BD / 2, 0], [BW / 2, BD / 2, BH])]
    add('tk_box', [(np.concatenate(t), BLACK_P, PAINT)])
    # lid (hinge frame): top plate + skirt; printing on top
    L = BW + 0.004
    lid = [box([0, -BD / 2 - 0.002, 0], [L, BD / 2 + 0.002, 0.005]),
           box([L - 0.005, -BD / 2 - 0.002, -0.03], [L, BD / 2 + 0.002, 0.005]),
           box([0, -BD / 2 - 0.002, -0.03], [L, -BD / 2 + 0.003, 0.005]), box([0, BD / 2 - 0.003, -0.03], [L, BD / 2 + 0.002, 0.005])]
    txt, h = text_quads([('KernelMind Apex', 0.04, 0.0), ('—RoboTele Kit', 0.022, 0.15)], 0.36, 0.0007)
    # text reads left-to-right when looking at the box from the front (+x): text +x -> world -y, text +y -> world +x
    txt = np.stack([-txt[..., 1] + L * 0.5, txt[..., 0], txt[..., 2] + 0.0053], -1)
    brand, _ = text_quads([('Tianji M', 0.018, 0.0)], 0.12, 0.0005)
    brand = np.stack([-brand[..., 1] + L * 0.1, brand[..., 0] + 0.13, brand[..., 2] + 0.0053], -1)
    add('tk_lid', [(np.concatenate(lid), BLACK_P, PAINT), (np.concatenate([txt, brand]), WHITE, PAINT)])
    # Meta Quest 3 kit in its clamshell case and the three retail packs, from the supplied meshes (glTF y-up -> z-up)
    parts += case_parts('/home/claude/dl/q3/Quest3-and-Touch-Plus-in-Case.glb', ('tk_case', 'tk_clid', 'tk_quest'), PLASTIC, GENERIC, ALU)
    # retail packs: photographed front as a texture, plain sides; local origin = centre of the pack on the floor
    for name, f, tex in (('tk_hub', 'UGREEN-USB-C-Gigabit-Adapter-Box', 'tk_ugreen'), ('tk_cable', 'SAMZHE-Cable-Pouch', 'tk_samzhe'),
                         ('tk_usb', 'Kingston-DataTraveler-Exodia-Blister', 'tk_kingston')):
        G = read_textured(SRC + f + '.glb')
        t = conv(G['tris']); p = t.reshape(-1, 3); t = t - [(p[:, 0].min() + p[:, 0].max()) / 2, (p[:, 1].min() + p[:, 1].max()) / 2, p[:, 2].min()]
        uv = G['uv'].copy(); uv[~G['textured']] = np.nan
        img = G['images'][0]; img.convert('RGB').save(f'{TEXOUT}{tex}.webp', quality=88)
        parts.append((name, t, lin2s(G['col']), np.full(len(t), PLASTIC), 0.00002, 35, dict(nofill=True, uv=uv, tex=tex + '.webp')))
    return parts
