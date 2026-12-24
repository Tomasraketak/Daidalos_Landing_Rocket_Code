"""Česká louka na Vysočině: posekaná tráva 5-10 cm, les ve 150-200 m, kopečky. Vše procedurálně, jednotky metry.
build(sc, c, cam_loc, look) se volá z render.py u záběrů s klíčem 'louka'."""
import bpy, math
import numpy as np
RNG = np.random.default_rng(7)

def srgb(h):
    q = [int(h[i:i+2], 16)/255 for i in (1, 3, 5)]; return [((x+.055)/1.055)**2.4 if x > .04045 else x/12.92 for x in q]+[1]
# ---------- šum a terén
_G = np.random.default_rng(3).random((256, 256))
def vn(x, y):
    xi, yi = np.floor(x).astype(int), np.floor(y).astype(int); fx, fy = x-xi, y-yi; fx, fy = fx*fx*(3-2*fx), fy*fy*(3-2*fy)
    g = lambda a, b: _G[a % 256, b % 256]
    return (g(xi, yi)*(1-fx)+g(xi+1, yi)*fx)*(1-fy)+(g(xi, yi+1)*(1-fx)+g(xi+1, yi+1)*fx)*fy
def fbm(x, y, o=4): return sum(vn(x*2**k+17*k, y*2**k+31*k)*.5**k for k in range(o))/sum(.5**k for k in range(o))
def ss(a, b, x): t = np.clip((x-a)/(b-a), 0, 1); return t*t*(3-2*t)
def height(x, y):
    d = np.hypot(x, y)
    near = ss(2, 40, d)*(1.6*(fbm(x/45, y/45, 2)-.5))-1.8*ss(30, 130, d)
    k = lambda cx, cy, a, b, H: H*np.exp(-((x-cx)/a)**2-((y-cy)/b)**2)
    hills = ss(180, 420, y)*(k(-190, 640, 260, 200, 20)+k(230, 820, 330, 230, 27)+k(-420, 1500, 700, 330, 165)+k(620, 1750, 800, 380, 200)+k(80, 2900, 1700, 600, 340)+34*(fbm(x/260+4.3, y/260+1.7, 3)-.5))
    return near+hills+.03*ss(2, 8, d)*(vn(x*1.3, y*1.3)-.5)

def mesh(name, V, F, mats, col=None, attrs=None, smooth=False, mi=None):
    V = np.asarray(V, np.float32); F = np.asarray(F, np.int32); k = F.shape[1]
    m = bpy.data.meshes.new(name); m.vertices.add(len(V)); m.vertices.foreach_set('co', V.ravel())
    m.loops.add(F.size); m.loops.foreach_set('vertex_index', F.ravel()); m.polygons.add(len(F))
    m.polygons.foreach_set('loop_start', np.arange(0, F.size, k, dtype=np.int32))
    if mi is not None: m.polygons.foreach_set('material_index', np.asarray(mi, np.int32))
    m.update(calc_edges=True); m.polygons.foreach_set('use_smooth', np.full(len(F), smooth))
    if col is not None:
        a = m.attributes.new('barva', 'FLOAT_COLOR', 'POINT'); a.data.foreach_set('color', np.c_[col, np.ones(len(V))].astype(np.float32).ravel())
    for n, (t, p, v) in (attrs or {}).items(): a = m.attributes.new(n, t, 'POINT'); a.data.foreach_set(p, np.asarray(v).ravel())
    for q in mats: m.materials.append(q)
    return bpy.data.objects.new(name, m)

# ---------- materiály
class Mat:
    def __init__(s, name):
        s.m = bpy.data.materials.new(name); s.m.use_nodes = True; s.t = s.m.node_tree; s.t.nodes.clear(); s.N, s.K = s.t.nodes, s.t.links
    def n(s, typ, **k):
        q = s.N.new(typ)
        for a, v in k.items(): setattr(q, a, v)
        return q
    def math(s, op, *a):
        q = s.n('ShaderNodeMath', operation=op)
        for i, x in enumerate(a):
            if isinstance(x, (int, float)): q.inputs[i].default_value = x
            else: s.K.new(x, q.inputs[i])
        return q.outputs[0]
    def mix(s, f, a, b, mode='MIX'):
        q = s.n('ShaderNodeMix', data_type='RGBA', blend_type=mode)
        for i, x in ((0, f), (6, a), (7, b)):
            if isinstance(x, (int, float, list)): q.inputs[i].default_value = x
            else: s.K.new(x, q.inputs[i])
        return q.outputs[2]
    def noise(s, vec, scale, det=3):
        q = s.n('ShaderNodeTexNoise'); q.inputs['Scale'].default_value = scale; q.inputs['Detail'].default_value = det; s.K.new(vec, q.inputs['Vector']); return q.outputs[0]
    def ramp(s, f, a, b): return s.math('MINIMUM', s.math('MAXIMUM', s.math('DIVIDE', s.math('SUBTRACT', f, a), b-a), 0.), 1.)
    def pos(s): return s.n('ShaderNodeNewGeometry').outputs['Position']
    def finish(s, bsdf, haze=True):
        """Vzdušný opar: s dálkou přechází do barvy oblohy u obzoru."""
        o = s.n('ShaderNodeOutputMaterial')
        if haze:
            d = s.n('ShaderNodeCameraData').outputs['View Distance']; f = s.math('SUBTRACT', 1., s.math('EXPONENT', s.math('DIVIDE', d, -HAZE)))
            f = s.math('MULTIPLY', f, s.n('ShaderNodeLightPath').outputs['Is Camera Ray'])
            e = s.n('ShaderNodeEmission'); e.inputs[0].default_value = srgb(HAZE_COL); e.inputs[1].default_value = HAZE_STR
            mx = s.n('ShaderNodeMixShader'); s.K.new(f, mx.inputs[0]); s.K.new(bsdf, mx.inputs[1]); s.K.new(e.outputs[0], mx.inputs[2]); bsdf = mx.outputs[0]
        s.K.new(bsdf, o.inputs[0]); return s.m
HAZE, HAZE_COL, HAZE_STR = 3800., '#b9cfe4', 1.

def leaf_mat(name, trans=.35, rough=.5, patches=False, haze=True, vary=.25):
    s = Mat(name); a = s.n('ShaderNodeAttribute', attribute_name='barva').outputs['Color']
    r = s.n('ShaderNodeObjectInfo').outputs['Random']
    h = s.n('ShaderNodeHueSaturation'); s.K.new(a, h.inputs['Color'])
    s.K.new(s.math('ADD', 1-vary/2, s.math('MULTIPLY', r, vary)), h.inputs['Value']); s.K.new(s.math('ADD', .5-.012, s.math('MULTIPLY', r, .024)), h.inputs['Hue']); col = h.outputs[0]
    if patches:                                  # louka není jednolitá: sušší a tmavší fleky
        p = s.pos(); f = s.ramp(s.noise(p, .55, 4), .5, .72); col = s.mix(s.math('MULTIPLY', f, .55), col, s.mix(1., col, [1.75, 1.25, .75, 1], 'MULTIPLY'))
        f = s.ramp(s.noise(p, .13, 3), .52, .68); col = s.mix(s.math('MULTIPLY', f, .5), col, s.mix(1., col, [.65, .85, .8, 1], 'MULTIPLY'))
    b = s.n('ShaderNodeBsdfPrincipled'); s.K.new(col, b.inputs['Base Color']); b.inputs['Roughness'].default_value = rough; b.inputs['Specular IOR Level'].default_value = .3
    t = s.n('ShaderNodeBsdfTranslucent'); s.K.new(s.mix(1., col, [1.3, 1.35, .7, 1], 'MULTIPLY'), t.inputs[0])
    m = s.n('ShaderNodeMixShader'); m.inputs[0].default_value = trans; s.K.new(b.outputs[0], m.inputs[1]); s.K.new(t.outputs[0], m.inputs[2])
    return s.finish(m.outputs[0], haze)

def ground_mat():
    s = Mat('zem'); p = s.pos(); d = s.n('ShaderNodeCameraData').outputs['View Distance']
    near = s.mix(s.noise(p, 9., 5), srgb('#2c3012'), srgb('#4d4a22'))
    mid = s.mix(s.ramp(s.noise(p, .12, 6), .35, .65), srgb('#5a7a2c'), srgb('#7f9440'))
    # dál mozaika polí a luk
    v = s.n('ShaderNodeTexVoronoi', distance='EUCLIDEAN'); v.inputs['Scale'].default_value = .0042; s.K.new(p, v.inputs['Vector'])
    sp = s.n('ShaderNodeSeparateColor'); s.K.new(v.outputs['Color'], sp.inputs[0])
    cr = s.n('ShaderNodeValToRGB'); cr.color_ramp.interpolation = 'CONSTANT'; el = cr.color_ramp.elements
    el[0].color = srgb('#6d8f3a'); el[1].position = .3; el[1].color = srgb('#5b8033')
    for q, h in ((.5, '#a9a75a'), (.66, '#7c9a45'), (.82, '#c2b46c'), (.92, '#688a3c')): e = el.new(q); e.color = srgb(h)
    s.K.new(sp.outputs[0], cr.inputs[0]); far = s.mix(.35, cr.outputs[0], mid)
    col = s.mix(s.ramp(d, 25., 90.), near, mid); col = s.mix(s.ramp(d, 220., 330.), col, far)
    b = s.n('ShaderNodeBsdfPrincipled'); s.K.new(col, b.inputs['Base Color']); b.inputs['Roughness'].default_value = .95; b.inputs['Specular IOR Level'].default_value = .1
    return s.finish(b.outputs[0])

# ---------- rostliny
def blades(n, rad, lmin, lmax, width, seed, cols, bend=(.15, .9), seg=4):
    """Stébla trávy: zakřivené zužující se proužky."""
    g = np.random.default_rng(seed); a = g.random(n)*2*np.pi; r = rad*np.sqrt(g.random(n)); base = np.c_[r*np.cos(a), r*np.sin(a)]
    L = g.uniform(lmin, lmax, n); W = width*g.uniform(.6, 1.3, n); az = g.random(n)*2*np.pi; tilt = g.uniform(0, .35, n); bd = g.uniform(*bend, n)
    V, C = [], []; pick = np.array([srgb(h)[:3] for h in cols])[g.integers(0, len(cols), n)]*g.uniform(.8, 1.2, (n, 1))
    cut = g.random(n) < .55                       # posečená stébla mají tupý konec
    x = np.zeros(n); z = np.full(n, -.006); th = tilt.copy()
    for i in range(seg+1):
        t = i/seg; w = W*np.where(cut, 1-.25*t, 1-t**1.6*.97)/2
        for sgn in (-1, 1):
            V.append(np.c_[base[:, 0]+x*np.cos(az)-sgn*w*np.sin(az), base[:, 1]+x*np.sin(az)+sgn*w*np.cos(az), z]); C.append(pick*(.45+.75*t)*np.where(cut & (i == seg), 1.25, 1.)[:, None])
        x = x+np.sin(th)*L/seg; z = z+np.cos(th)*L/seg; th = th+bd/seg*(1+t)
    V = np.stack(V, 1); C = np.stack(C, 1); k = 2*(seg+1); f = np.array([(2*i, 2*i+1, 2*i+3, 2*i+2) for i in range(seg)])
    return V.reshape(-1, 3), (f[None]+np.arange(n)[:, None, None]*k).reshape(-1, 4), C.reshape(-1, 3)
def join(P):
    V, F, C, o = [], [], [], 0
    for v, f, c in P: V.append(v); F.append(f+o); C.append(c); o += len(v)
    return np.concatenate(V), np.concatenate(F), np.concatenate(C)
def disc(center, nrm, r, h, n=8):
    """Kolečko z čtyřúhelníků (lístek, květ)."""
    nrm = np.array(nrm, float)/np.linalg.norm(nrm); e1 = np.cross(nrm, [.3, .9, .1]); e1 /= np.linalg.norm(e1); e2 = np.cross(nrm, e1); a = np.linspace(0, 2*np.pi, n, endpoint=False)
    V = np.r_[[center], center+r*(np.outer(np.cos(a), e1)+np.outer(np.sin(a), e2))+0]; F = [(0, 1+i, 1+(i+1) % n, 1+(i+2) % n) for i in range(0, n, 2)]
    return V, np.array(F), np.tile(srgb(h)[:3], (len(V), 1))
def stem(x, y, H, h='#5f8a34', w=.0014):
    V = np.array([(x-w, y, 0), (x+w, y, 0), (x+w*.8, y+.004, H), (x-w*.8, y+.004, H), (x, y-w, 0), (x, y+w, 0), (x, y+w+.004, H), (x, y-w+.004, H)]); return V, np.array([(0, 1, 2, 3), (4, 5, 6, 7)]), np.tile(srgb(h)[:3], (8, 1))
def flower(kind, seed):
    g = np.random.default_rng(seed); P = []
    for _ in range(1 if kind != 'jetel' else 2):
        x, y = g.normal(0, .02, 2); H = g.uniform(.06, .11); P.append(stem(x, y, H)); top = np.array([x, y+.004, H])
        if kind == 'pryskyrnik': P += [disc(top+[0, 0, .002], (g.normal(0, .3), g.normal(0, .3), 1), .009, '#f7cf1d')]
        if kind == 'kopretina':
            nr = np.array([g.normal(0, .3), -.35, 1.]); P += [disc(top, nr, .017, '#f4f3ec', 12), disc(top+.0015*nr, nr, .006, '#efb21c')]
        if kind == 'jetel':
            for _ in range(14): d = g.normal(size=3); d /= np.linalg.norm(d); P.append(disc(top+d*.006, d+[0, 0, .3], .0045, g.choice(['#efe9e2', '#e3cfd2', '#d9a7b8']), 6))
    if kind in ('jetel', 'listy'):
        for _ in range(9):
            q = np.r_[g.normal(0, .035, 2), g.uniform(.025, .06)]; P.append(stem(q[0], q[1]-.004, q[2]))
            for k in range(3): a = k*2.094+g.random(); P.append(disc(q+[.007*math.cos(a), .007*math.sin(a), .001], (math.cos(a)*.4, math.sin(a)*.4, 1), .0075, g.choice(['#3f7328', '#4d8030', '#386a28'])))
    return join(P)
def spruce(seed, H):
    g = np.random.default_rng(seed); V, C = [], []; z = H*.06
    while z < H*.985:
        t = z/H; R = (H*.19)*(1-t)**.8*g.uniform(.85, 1.12)+.1; nb = int(9+6*(1-t))
        for a in np.linspace(0, 2*np.pi, nb, endpoint=False)+g.random()*6.28:
            a += g.normal(0, .25); rr = R*g.uniform(.55, 1.18); m = max(7, int(rr*17)); s = (np.arange(m)+g.random(m))/m
            z0 = g.normal(0, .12); c = np.array([math.cos(a), math.sin(a)]); n2 = np.array([-c[1], c[0]]); drop = (.30-.55*t)*rr
            for side in (-1, 1):
                ln = (.16+.42*(1-s)*min(1, rr/2))*g.uniform(.7, 1.3, m); p = np.c_[np.outer(s*rr, c), z-drop*s**1.4+.10*rr*s**3+g.normal(0, .07, m)+z0]
                d = np.c_[np.outer(np.full(m, .75), c)+side*np.outer(np.full(m, .7), n2), -.45+g.normal(0, .2, m)]*ln[:, None]
                w = np.c_[np.outer(np.full(m, 1.), c)*.11, np.zeros(m)-.03]
                V.append(np.stack([p-w, p+w, p+d+w*.25, p+d-w*.25], 1)); col = np.array(srgb(g.choice(['#37522c', '#405f33', '#30492b', '#4b6b38']))[:3]); f = (.55+.75*s)[:, None, None]
                C.append(np.broadcast_to(col, (m, 4, 3))*f*np.array([.85, .85, 1.25, 1.25])[None, :, None])
        z += .20+.22*(1-t)*g.uniform(.4, 1.5)
    V = np.concatenate(V).reshape(-1, 3); C = np.concatenate(C).reshape(-1, 3)
    k = 6; a = np.arange(k)/k*2*np.pi; T = np.r_[np.c_[.16*np.cos(a), .16*np.sin(a), 0*a], np.c_[.02*np.cos(a), .02*np.sin(a), 0*a+H]]; TF = [(i, (i+1) % k, k+(i+1) % k, k+i) for i in range(k)]
    return join([(V, np.arange(len(V)).reshape(-1, 4), C), (T, np.array(TF), np.tile(srgb('#5a4636')[:3], (2*k, 1)))])
def broadleaf(seed, H, cols):
    g = np.random.default_rng(seed); nc = 34; cen = []
    while len(cen) < nc:
        p = g.uniform(-1, 1, 3)
        if .25 < np.linalg.norm(p) < 1: cen.append(p*[H*.3, H*.3, H*.34]+[0, 0, H*.62])
    V, C = [], []
    for q in cen:
        m = 520; r = H*g.uniform(.085, .14); d = g.normal(size=(m, 3)); d /= np.linalg.norm(d, axis=1)[:, None]; p = q+d*r*g.uniform(.65, 1.08, (m, 1))
        e = np.cross(d+g.normal(0, .5, (m, 3)), [0, 0, 1.]); e /= np.linalg.norm(e, axis=1)[:, None]; f = np.cross(d, e); s = g.uniform(.07, .16, (m, 1)); col = np.array([srgb(h)[:3] for h in cols])[g.integers(0, len(cols), m)]*(.75+.35*d[:, 2:3])
        V.append(np.stack([p-e*s, p-f*s, p+e*s, p+f*s], 1)); C.append(np.repeat(col[:, None], 4, 1))
    V = np.concatenate(V).reshape(-1, 3); C = np.concatenate(C).reshape(-1, 3); k = 6; a = np.arange(k)/k*2*np.pi; R = H*.016
    T = np.r_[np.c_[R*np.cos(a), R*np.sin(a), 0*a], np.c_[R*.4*np.cos(a), R*.4*np.sin(a), 0*a+H*.7]]
    return join([(V, np.arange(len(V)).reshape(-1, 4), C), (T, np.array([(i, (i+1) % k, k+(i+1) % k, k+i) for i in range(k)]), np.tile(srgb('#6a5a48')[:3], (2*k, 1)))])

def far_forest(x, y, mat):
    """Vzdálené lesy (od 330 m) v jedné síti: smrk = 5 zubatých pater, listnáč = hrbolatá koule. Rychlejší než instance."""
    n = len(x); z0 = height(x, y)-.5; H = RNG.uniform(15, 27, n); lf = RNG.random(n) < .2; k = 7; V, F, C, o = [], [], [], 0
    pal = np.array([srgb(h)[:3] for h in ('#37522c', '#405f33', '#30492b', '#4b6b38')])[RNG.integers(0, 4, n)]*RNG.uniform(.8, 1.2, (n, 1)); pl = np.array([srgb(h)[:3] for h in ('#567a36', '#668a42', '#4c6e30')])[RNG.integers(0, 3, n)]
    a0 = RNG.random(n)*6.28
    for part, sel in (('s', ~lf), ('l', lf)):
        X, Y, Z, h, m = x[sel], y[sel], z0[sel], H[sel], sel.sum(); col = (pal if part == 's' else pl)[sel]
        rings = [(.06+.17*j, .17*(1-.17*j)**.9, .06+.17*j+.26, .02) for j in range(5)] if part == 's' else [(.18, .14, .45, .27), (.45, .27, .72, .20), (.72, .20, .9, .03)]
        for zl, rl, zt, rt in rings:
            a = a0[sel][:, None]+np.arange(k)/k*2*np.pi; j1, j2 = RNG.uniform(.7, 1.25, (m, k)), RNG.uniform(.8, 1.2, (m, k)); hh = h[:, None]*(1 if part == 's' else .75)
            lo = np.stack([X[:, None]+np.cos(a)*rl*h[:, None]*j1, Y[:, None]+np.sin(a)*rl*h[:, None]*j1, (Z[:, None]+hh*zl).repeat(k, 1)], -1); hi = np.stack([X[:, None]+np.cos(a)*rt*h[:, None]*j2, Y[:, None]+np.sin(a)*rt*h[:, None]*j2, (Z[:, None]+hh*min(zt, 1.02)).repeat(k, 1)], -1)
            v = np.concatenate([lo, hi], 1).reshape(-1, 3); i = np.arange(k); f = np.stack([i, (i+1) % k, k+(i+1) % k, k+i], -1); V.append(v); F.append((f[None]+np.arange(m)[:, None, None]*2*k+o).reshape(-1, 4)); o += len(v)
            C.append((col[:, None]*np.r_[np.full(k, .6), np.full(k, 1.15)][None, :, None]).reshape(-1, 3))
    print('vzdálený les', n); return mesh('les_dal', np.concatenate(V), np.concatenate(F), [mat], np.concatenate(C))

# ---------- rozmístění
def scatter(sc, name, protos, P, rot, scl, idx):
    """Instance prototypů na body (geometry nodes)."""
    co = bpy.data.collections.new(name+'_vzor')
    for i, o in enumerate(protos): o.name = f'{name}_{i:02d}'; co.objects.link(o)
    n = len(P); o = mesh(name, P, np.zeros((0, 3), int), [], attrs={'rot': ('FLOAT_VECTOR', 'vector', np.asarray(rot, np.float32)), 'scl': ('FLOAT_VECTOR', 'vector', np.asarray(scl, np.float32)), 'idx': ('INT', 'value', np.asarray(idx, np.int32))})
    g = bpy.data.node_groups.new(name, 'GeometryNodeTree'); g.interface.new_socket('G', in_out='INPUT', socket_type='NodeSocketGeometry'); g.interface.new_socket('G', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    N, K = g.nodes, g.links; I = N.new('NodeGroupInput'); O = N.new('NodeGroupOutput'); ip = N.new('GeometryNodeInstanceOnPoints'); ci = N.new('GeometryNodeCollectionInfo')
    ci.inputs[0].default_value = co; ci.inputs['Separate Children'].default_value = True; ci.inputs['Reset Children'].default_value = True
    def at(nm, t): q = N.new('GeometryNodeInputNamedAttribute'); q.data_type = t; q.inputs[0].default_value = nm; return q.outputs[0]
    K.new(I.outputs[0], ip.inputs['Points']); K.new(ci.outputs[0], ip.inputs['Instance']); ip.inputs['Pick Instance'].default_value = True
    K.new(at('idx', 'INT'), ip.inputs['Instance Index']); K.new(at('rot', 'FLOAT_VECTOR'), ip.inputs['Rotation']); K.new(at('scl', 'FLOAT_VECTOR'), ip.inputs['Scale']); K.new(ip.outputs[0], O.inputs[0])
    o.modifiers.new('gn', 'NODES').node_group = g; sc.collection.objects.link(o); print(name, n, 'instancí')

def build(sc, c, cam, look):
    S = c['louka']; cam = np.array(cam); v = np.array(look)-cam; yaw = math.atan2(v[1], v[0]); half = S.get('half', 38)
    def wedge(r0, r1, dens, mode=2):
        """Náhodné body ve výseči před kamerou."""
        a = math.radians(half); n = int(a*(r1*r1-r0*r0)*dens); r = np.sqrt(RNG.uniform(r0*r0, r1*r1, n)); t = yaw+RNG.uniform(-a, a, n); return cam[0]+r*np.cos(t), cam[1]+r*np.sin(t)
    # terén: polární síť kolem kamery
    na, nr = 420, 380; r = np.r_[0.01, np.geomspace(.3, 5200, nr-1)]; a = yaw+np.linspace(-1.25, 1.25, na); RR, AA = np.meshgrid(r, a, indexing='ij'); X, Y = cam[0]+RR*np.cos(AA), cam[1]+RR*np.sin(AA)
    V = np.c_[X.ravel(), Y.ravel(), height(X, Y).ravel()]; i = np.arange(nr*na).reshape(nr, na); F = np.stack([i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]], -1).reshape(-1, 4)
    sc.collection.objects.link(mesh('teren', V, F, [ground_mat()], smooth=True))
    # tráva
    gm = leaf_mat('trava', .38, .45, patches=True, haze=False); fm = leaf_mat('kvet', .3, .6, haze=False, vary=.1)
    GR = ['#66862f', '#75943a', '#577a2c', '#849f46', '#5f7d33', '#8fa150', '#aa9f5c', '#c2b479']; HAY = ['#c9b878', '#b7a566', '#a89a5c', '#d3c48c']
    T = [mesh('t', *(lambda q: (q[0], q[1], [gm], q[2]))(join([blades(46, .055, .055, .10, .0032, 10+k, GR), blades(16, .05, .03, .06, .0022, 50+k, HAY, (.5, 1.8)), blades(8, .05, .05, .085, .0052, 80+k, GR[:4], (.6, 1.5))]))) for k in range(12)]
    H = [mesh('h', *(lambda q: (q[0], q[1], [gm], q[2]))(blades(14, .05, .06, .13, .0022, 120+k, HAY, (.0, .6), 3))) for k in range(5)]
    x, y = wedge(.35, 9, 230); x2, y2 = wedge(9, 34, 75); x = np.r_[x, x2]; y = np.r_[y, y2]; big = np.r_[np.ones(len(x)-len(x2)), np.full(len(x2), 1.0)]; wide = np.where(np.hypot(x-cam[0], y-cam[1]) > 9, 1.7, 1.)
    rk = np.hypot(x, y); az = np.arctan2(y, x); tz = RNG.random(len(x))*6.283
    # proud z motoru trávu pod raketou rozhrne ven a přimáčkne
    k = S.get('blast', 0)*np.exp(-(rk/.36)**2); tilt = 1.15*k+RNG.normal(0, .08, len(x)); ax = az+np.pi/2
    # rotace = naklonění ven kolem tečny; náhodné natočení drsnu nahrazuje výběr vzoru
    free = k < .08; rot = np.c_[np.where(free, RNG.normal(0, .1, len(x)), 0), np.where(free, RNG.normal(0, .1, len(x)), tilt), np.where(free, tz, az)]
    hs = S.get('trava', .66)+.42*fbm(x/1.1, y/1.1, 3)-.10*(np.sin((x*.35+y*.94)*2*np.pi/2.4) > .75)   # slabé řádky po sekačce
    s = hs*RNG.uniform(.85, 1.12, len(x)); scatter(sc, 'trava', T, np.c_[x, y, height(x, y)], rot, np.c_[wide, wide, s], RNG.integers(0, 12, len(x)))
    x, y = wedge(.5, 22, 20); scatter(sc, 'seno', H, np.c_[x, y, height(x, y)+.03], np.c_[RNG.uniform(1.2, 1.6, len(x)), RNG.normal(0, .3, len(x)), RNG.random(len(x))*6.28], np.ones((len(x), 3)), RNG.integers(0, 5, len(x)))
    B = [mesh('b', *(lambda q: (q[0], q[1], [gm], q[2]))(join([blades(260, .42, .06, .10, .012, 200+q, GR, (.2, 1.), 3), blades(60, .4, .05, .09, .010, 260+q, HAY, (.2, 1.), 3)]))) for q in range(6)]
    x, y = wedge(32, 150, 5.5); scatter(sc, 'trava_dal', B, np.c_[x, y, height(x, y)], np.c_[0*x, 0*x, RNG.random(len(x))*6.28], np.c_[0*x+1, 0*x+1, .9+.4*fbm(x/3, y/3, 2)], RNG.integers(0, 6, len(x)))
    kinds = ['pryskyrnik']*2+['kopretina']*2+['jetel']*3+['listy']*3; FL = [mesh('f', *(lambda q: (q[0], q[1], [fm], q[2]))(flower(q, 300+j))) for j, q in enumerate(kinds)]
    x, y = wedge(.5, 26, 11); keep = (fbm(x/1.7+9, y/1.7, 3) > .47) & (np.hypot(x, y) > .3); x, y = x[keep], y[keep]; z = RNG.uniform(.75, 1.1, len(x))
    scatter(sc, 'kvitky', FL, np.c_[x, y, height(x, y)], np.c_[RNG.normal(0, .1, (len(x), 2)), RNG.random(len(x))*6.28], np.c_[z, z, z], RNG.choice(10, len(x), p=[.05, .05, .035, .035, .06, .06, .06, .216, .217, .217]))
    # stromy
    tm = leaf_mat('strom', .15, .7, vary=.35)
    TR = [mesh('s', *(lambda q: (q[0], q[1], [tm], q[2]))(spruce(400+j, h))) for j, h in enumerate((24, 27, 21, 25, 18))]+[mesh('l', *(lambda q: (q[0], q[1], [tm], q[2]))(broadleaf(500+j, h, co))) for j, (h, co) in enumerate(((17, ['#4f7030', '#5d7f38', '#456628']), (15, ['#648a3a', '#74984a', '#557a32']), (6, ['#55793a', '#668a42', '#4a6c30'])))]
    x, y = wedge(140, 235, .055); gap = S.get('gap', (30, 70)); edge = 158+26*(fbm(x/38, 0*x+5, 2)-.4); keep = (y > edge) & ((x < gap[0]) | (x > gap[1])); x, y = x[keep], y[keep]; edge = edge[keep]
    lim = (y-edge) < 7; idx = np.where(RNG.random(len(x)) < np.where(lim, .45, .12), RNG.integers(5, 7, len(x)), RNG.integers(0, 5, len(x))); z = RNG.uniform(.7, 1.12, len(x))
    # keře a mladé stromky v lemu lesa
    xb, yb = wedge(140, 200, .05); eb = 158+26*(fbm(xb/38, 0*xb+5, 2)-.4); kb = (np.abs(yb-eb+1) < 3.0) & ((xb < gap[0]) | (xb > gap[1])); xb, yb = xb[kb], yb[kb]
    xf, yf = wedge(330, 3600, .016); m = (fbm(xf/330+2.2, yf/330+7.1, 4) > S.get('les', .53)); xf, yf = xf[m], yf[m]
    dt = np.hypot(xf, yf) < 1050; xn, yn = xf[dt], yf[dt]; xf, yf = xf[~dt], yf[~dt]   # bližší kopce ještě s detailními stromy
    P = [(x, y, z, idx), (xn, yn, RNG.uniform(.7, 1.1, len(xn)), np.where(RNG.random(len(xn)) < .22, RNG.integers(5, 7, len(xn)), RNG.integers(0, 5, len(xn)))), (xb, yb, RNG.uniform(.4, 1., len(xb)), np.full(len(xb), 7)), ]
    x, y, z, idx = (np.concatenate(q) for q in zip(*P)); scatter(sc, 'les', TR, np.c_[x, y, height(x, y)-.2], np.c_[0*x, 0*x, RNG.random(len(x))*6.28], np.c_[z*RNG.uniform(.9, 1.1, len(x)), z, z], idx)
    far = far_forest(xf, yf, tm); sc.collection.objects.link(far)
    # obloha: fyzikální model + kupovité mraky, slunce zvlášť
    sun_az, sun_el = math.radians(S.get('sun_az', 215)), math.radians(S.get('sun_el', 38)); sd = (math.cos(sun_el)*math.cos(sun_az), math.cos(sun_el)*math.sin(sun_az), math.sin(sun_el))
    L = bpy.data.lights.new('slunce', 'SUN'); L.energy = S.get('sun', 4.2); L.angle = math.radians(.6); L.color = S.get('sun_col', (1, .93, .82)); o = bpy.data.objects.new('slunce', L); sc.collection.objects.link(o)
    from mathutils import Vector; o.rotation_euler = Vector(sd).to_track_quat('Z', 'Y').to_euler()
    w = bpy.data.worlds.new('nebe'); sc.world = w; s = Mat.__new__(Mat); w.use_nodes = True; s.t = w.node_tree; s.t.nodes.clear(); s.N, s.K = s.t.nodes, s.t.links
    tc = s.n('ShaderNodeTexCoord').outputs['Generated']; sp = s.n('ShaderNodeSeparateXYZ'); s.K.new(tc, sp.inputs[0]); up = s.math('MAXIMUM', sp.outputs[2], 0.)
    g = s.math('POWER', s.math('SUBTRACT', 1., s.math('MINIMUM', up, 1.)), 5.0); sky = s.mix(g, srgb(S.get('zenit', '#2f6fc0')), srgb(S.get('obzor', '#bcd6ec')))
    den = s.math('ADD', up, .10); cv = s.n('ShaderNodeCombineXYZ'); s.K.new(s.math('DIVIDE', sp.outputs[0], den), cv.inputs[0]); s.K.new(s.math('DIVIDE', sp.outputs[1], den), cv.inputs[1]); cv.inputs[2].default_value = S.get('mraky', 3.1)
    def cloud(off):
        ad = s.n('ShaderNodeVectorMath', operation='ADD'); s.K.new(cv.outputs[0], ad.inputs[0]); ad.inputs[1].default_value = off; q = s.n('ShaderNodeTexNoise'); q.inputs['Scale'].default_value = .62; q.inputs['Detail'].default_value = 9; q.inputs['Roughness'].default_value = .53; s.K.new(ad.outputs[0], q.inputs['Vector']); return q.outputs[0]
    c0 = cloud((0, 0, 0)); c1 = cloud((sd[0]*.16, sd[1]*.16, .05)); al = s.ramp(c0, S.get('oblacnost', .53), S.get('oblacnost', .53)+.10)
    lit = s.math('ADD', .5, s.math('MULTIPLY', s.math('SUBTRACT', c0, c1), 4.5)); lit = s.math('MINIMUM', s.math('MAXIMUM', lit, 0.), 1.)
    cl = s.mix(lit, srgb('#a9b8ca'), srgb('#ffffff')); fade = s.math('MULTIPLY', al, s.math('MULTIPLY', .95, s.ramp(up, .0, .10)))
    bg = s.n('ShaderNodeBackground'); s.K.new(s.mix(fade, sky, cl), bg.inputs[0]); bg.inputs[1].default_value = S.get('nebe', .95); s.K.new(bg.outputs[0], s.n('ShaderNodeOutputWorld').inputs[0])
    sc.render.film_transparent = False
    # odrazky jen na raketu (trávu neovlivní)
    rc = bpy.data.collections.new('jen_raketa')
    for q in bpy.data.objects['rocket'].children: rc.objects.link(q)
    for loc, size, power, colr in S.get('odrazky', []):
        l = bpy.data.lights.new('odr', 'AREA'); l.size = size; l.energy = power; l.color = srgb(colr)[:3]; q = bpy.data.objects.new('odr', l); sc.collection.objects.link(q); q.location = loc; q.visible_camera = False
        q.rotation_euler = (Vector((0, 0, .6))-Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); q.light_linking.receiver_collection = rc
    if S.get('prach'): dust(sc, S['prach'])

def dust(sc, dens, R=1.05, H=.30):
    """Kouř a prach, který spaliny rozeženou po zemi do stran: řídký prstenec s chomáči."""
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=R, depth=H, location=(0, 0, H/2)); o = bpy.context.object; s = Mat('prach')
    sp = s.n('ShaderNodeSeparateXYZ'); p = s.pos(); s.K.new(p, sp.inputs[0]); r = s.math('DIVIDE', s.math('SQRT', s.math('ADD', s.math('MULTIPLY', sp.outputs[0], sp.outputs[0]), s.math('MULTIPLY', sp.outputs[1], sp.outputs[1]))), R)
    z = s.math('DIVIDE', sp.outputs[2], H); top = s.math('ADD', .12, s.math('MULTIPLY', .75, s.ramp(r, .05, .75)))
    body = s.math('SUBTRACT', 1., s.math('DIVIDE', z, top)); n = s.math('MULTIPLY', s.math('SUBTRACT', s.noise(p, 5.5, 6), .5), 4.2)
    e = s.math('MULTIPLY', s.ramp(s.math('ADD', s.math('MULTIPLY', body, .9), n), .15, 1.1), s.math('SUBTRACT', 1., s.ramp(r, .45, 1.)))
    v = s.n('ShaderNodeVolumeScatter'); v.inputs['Color'].default_value = (1, .985, .96, 1); v.inputs['Anisotropy'].default_value = 0; s.K.new(s.math('MULTIPLY', e, dens), v.inputs['Density'])
    s.K.new(v.outputs[0], s.n('ShaderNodeOutputMaterial').inputs['Volume']); o.data.materials.append(s.m)
