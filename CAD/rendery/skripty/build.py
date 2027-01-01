"""Sestaví raketu z dílů, přiřadí materiály (3D tisk, karbonová tkanina) a uloží rocket.blend.
python build.py <slozka z tools/cad/sestava.py --stl> <rocket.blend>
Objekt se jmenuje jako díl, další kusy mají _2 až _n. Polohy na rampě a při přistání má ve vlastnostech, vybírá je render.py."""
import bpy, sys, os, json, math
import numpy as np
CAD, OUT = sys.argv[-2:]
bpy.ops.wm.read_factory_settings(use_empty=True)
col = bpy.context.scene.collection

def lin(h):
    c = [int(h[i:i+2], 16)/255 for i in (1, 3, 5)]
    return [((x+.055)/1.055)**2.4 if x > .04045 else x/12.92 for x in c] + [1]

# společné parametry (mění je render.py podle záběru)
def group_value(name, v):
    g = bpy.data.node_groups.new(name, 'ShaderNodeTree')
    g.interface.new_socket('v', in_out='OUTPUT', socket_type='NodeSocketFloat')
    a = g.nodes.new('ShaderNodeValue'); a.name = 'val'; a.outputs[0].default_value = v
    g.links.new(a.outputs[0], g.nodes.new('NodeGroupOutput').inputs[0]); g.use_fake_user = True
    return g
G_LAYER = group_value('LAYER_MM', 1.2); G_DEPTH = group_value('LAYER_DEPTH', .25); G_TOW = group_value('TOW_SCALE', .5)

def base(name, h, rough, metal=0, coat=0):
    m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = lin(h); b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal; b.inputs['Coat Weight'].default_value = coat
    b.inputs['Coat Roughness'].default_value = .16
    return m

def printed(name, h, rough, flat=False):
    """Vrstvy kolmo na osu rakety; flat = plochý díl, na plochách jsou vidět dráhy výplně pod 45°."""
    m = base(name, h, rough); t = m.node_tree; N, L = t.nodes, t.links; b = N['Principled BSDF']
    def math_(op, a, c=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for i, x in enumerate((a, c)):
            if x is None: continue
            if isinstance(x, (int, float)): n.inputs[i].default_value = x
            else: L.new(x, n.inputs[i])
        return n.outputs[0]
    def val(g):
        n = N.new('ShaderNodeGroup'); n.node_tree = g; return n.outputs[0]
    tc = N.new('ShaderNodeTexCoord').outputs['Object']
    s = N.new('ShaderNodeSeparateXYZ'); L.new(tc, s.inputs[0])
    c = math_('MULTIPLY', math_('ADD', s.outputs[0], s.outputs[1]), .7071) if flat else s.outputs[1]
    # tisk není dokonalý: vrstvy se lehce vlní
    w = N.new('ShaderNodeTexNoise'); w.inputs['Scale'].default_value = .05; L.new(tc, w.inputs['Vector'])
    k = math_('ADD', math_('DIVIDE', c, val(G_LAYER)), math_('MULTIPLY', w.outputs[0], .35))
    idx = math_('FLOOR', k); f = math_('SUBTRACT', math_('FRACT', k), .5)
    prof = math_('SQRT', math_('MAXIMUM', math_('SUBTRACT', 1.0, math_('MULTIPLY', math_('MULTIPLY', f, f), 3.9)), 0.0))
    wn = N.new('ShaderNodeTexWhiteNoise'); wn.noise_dimensions = '1D'; L.new(idx, wn.inputs['W'])
    hgt = math_('ADD', prof, math_('MULTIPLY', wn.outputs[0], .45))
    bp = N.new('ShaderNodeBump'); bp.inputs['Strength'].default_value = 1
    if not flat:   # plocha rovnoběžná s vrstvou je hladká, jinak by se na ní vlnění vrstev ukázalo jako roztavený povrch
        nn = N.new('ShaderNodeSeparateXYZ'); L.new(N.new('ShaderNodeTexCoord').outputs['Normal'], nn.inputs[0])
        L.new(math_('MINIMUM', math_('MAXIMUM', math_('MULTIPLY', math_('SUBTRACT', .98, math_('ABSOLUTE', nn.outputs[1])), 8.0), 0.0), 1.0), bp.inputs['Strength'])
    L.new(val(G_DEPTH), bp.inputs['Distance']); L.new(hgt, bp.inputs['Height']); L.new(bp.outputs[0], b.inputs['Normal'])
    # vrstvy se nepatrně liší odstínem, ve spárách je tmavší
    hs = N.new('ShaderNodeHueSaturation'); hs.inputs['Color'].default_value = lin(h)
    L.new(math_('ADD', math_('ADD', .80, math_('MULTIPLY', prof, .25)), math_('MULTIPLY', wn.outputs[0], .14)), hs.inputs['Value'])
    L.new(hs.outputs[0], b.inputs['Base Color'])
    L.new(math_('ADD', rough-.06, math_('MULTIPLY', wn.outputs[0], .12)), b.inputs['Roughness'])
    return m

def twill():
    """Dlaždice 4x4 pramence, kepr 2/2: barva + výška."""
    px = 64; n = 4*px; y, x = np.mgrid[0:n, 0:n]; i, j = x//px, y//px
    fu, fv = (x % px+.5)/px-.5, (y % px+.5)/px-.5
    warp = ((i+j) % 4) < 2
    across, along = np.where(warp, fu, fv), np.where(warp, fv, fu)
    h = np.sqrt(np.clip(1-3.6*across**2, 0, 1))
    k = np.where(warp, (i+j) % 4, (i+j) % 4-2)          # poloha v dvoubuňkovém úseku
    pos = np.where(warp, k+along+.5, k+along+.5)/2
    h = h*(.55+.45*np.sin(np.pi*np.clip(pos, 0, 1))**.6)
    fib = .06*np.sin(across*2*np.pi*9)
    v = np.where(warp, .048, .012)*(0.35+.65*h)*(1+fib*3)
    def img(name, a, data):
        im = bpy.data.images.new(name, n, n, float_buffer=True, is_data=data)
        p = np.ones((n, n, 4), np.float32); p[..., :3] = a[..., None]; im.pixels.foreach_set(p.ravel()); im.pack(); return im
    return img('twill_col', v, True), img('twill_h', h+fib*.3, True)

def carbon():
    m = base('carbon', '#202226', .4, coat=.3); t = m.node_tree; N, L = t.nodes, t.links; b = N['Principled BSDF']
    c, h = twill()
    uv = N.new('ShaderNodeUVMap'); mp = N.new('ShaderNodeVectorMath'); mp.operation = 'SCALE'
    g = N.new('ShaderNodeGroup'); g.node_tree = G_TOW
    L.new(uv.outputs[0], mp.inputs[0]); L.new(g.outputs[0], mp.inputs['Scale'])
    a = N.new('ShaderNodeTexImage'); a.image = c; d = N.new('ShaderNodeTexImage'); d.image = h
    for q in (a, d): L.new(mp.outputs[0], q.inputs[0])
    L.new(a.outputs[0], b.inputs['Base Color'])
    bp = N.new('ShaderNodeBump'); bp.inputs['Strength'].default_value = .3; bp.inputs['Distance'].default_value = .3
    L.new(d.outputs[0], bp.inputs['Height']); L.new(bp.outputs[0], b.inputs['Normal'])
    b.inputs['Metallic'].default_value = .1; b.inputs['Specular IOR Level'].default_value = .22
    return m

def tube_uv(me):
    """Válcové UV kolem osy tyče; 1 jednotka u = 1/4 obvodu (4 pramence při TOW_SCALE 1)."""
    v = np.empty(len(me.vertices)*3); me.vertices.foreach_get('co', v); v = v.reshape(-1, 3)
    ax = v[np.argmax(v[:, 1])]*0
    lo, hi = v[v[:, 1] < v[:, 1].min()+12], v[v[:, 1] > v[:, 1].max()-12]
    p0, p1 = (lo.min(0)+lo.max(0))/2, (hi.min(0)+hi.max(0))/2; ax = (p1-p0)/np.linalg.norm(p1-p0)
    e1 = np.cross(ax, [1, 0, .2]); e1 /= np.linalg.norm(e1); e2 = np.cross(ax, e1)
    q = v-p0; a = np.arctan2(q@e2, q@e1)/(2*np.pi); s = q@ax
    R = np.percentile(np.hypot(q@e1, q@e2), 60)
    li = np.empty(len(me.loops), int); me.loops.foreach_get('vertex_index', li); tri = li.reshape(-1, 3)
    u = a[tri]; u = np.where(u < u.max(1, keepdims=True)-.5, u+1, u)
    uv = np.stack([u*4, s[tri]/(2*np.pi*R)*4], -1).astype(np.float32)
    lay = me.uv_layers.new(name='UVMap'); lay.uv.foreach_set('vector', uv.ravel())
    return R

M = dict(orange=printed('orange', '#ff6410', .38), black=printed('black', '#26272b', .5),
         fin=printed('fin', '#26272b', .42, flat=True), carbon=carbon(),
         alu=base('alu', '#c9ccd1', .3, 1), steel=base('steel', '#9a9ea5', .25, 1),
         graphite=base('graphite', '#2c2d30', .5, .4), servo=base('servo', '#1d1f24', .4))
def pick(n, cast):
    if n.startswith(('trup_P3', 'trup_P4', 'horni_spicka')): return 'orange'
    if n.startswith('tyc_'): return 'carbon'
    if n.startswith('kridelko_v'): return 'fin' if 'rozperka' not in n else 'black'
    if n.endswith('tryska'): return 'graphite'
    if n.startswith(('klapka', 'lozisko')): return 'steel'
    if cast == '02_klapky' and not n.startswith('servo_klapek'): return 'alu'
    if n.startswith(('cep_', 'pruzina', 'rbf_pin')) or (n.startswith('motor_') and 'trubka' in n) or n.endswith('zatka'): return 'alu'
    if n.startswith(('servo_X_', 'servo_Y_', 'servo_paka', 'odjisteni_servo_packa')): return 'black'
    if 'servo' in n or n.startswith(('baterka', 'lidar', 'ariadna', 'uwb')): return 'servo'
    return 'black'
root = bpy.data.objects.new('rocket', None); col.objects.link(root)
for d in json.load(open(CAD+'/sestava.json', encoding='utf-8')):
    n, mat = d['dil'], pick(d['dil'], d['cast'])
    bpy.ops.wm.stl_import(filepath=f'{CAD}/{n}.stl'); o = bpy.context.selected_objects[0]
    bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT'); bpy.ops.mesh.remove_doubles(threshold=1e-4); bpy.ops.object.mode_set(mode='OBJECT')
    o.data.materials.append(M[mat])
    if mat == 'carbon': print(n, 'R', round(float(tube_uv(o.data)), 1))
    for k in range(len(d['rampa'])):
        q = o if k == 0 else o.copy()
        if k: col.objects.link(q)
        q.name = n if k == 0 else f'{n}_{k+1}'; q.parent = root
        q['cast'] = d['cast']; q['rampa'] = json.dumps(d['rampa'][k])
        if d['pristani']: q['pristani'] = json.dumps(d['pristani'][k])
bpy.ops.object.select_all(action='DESELECT')
for o in root.children: o.select_set(True)
bpy.context.view_layer.objects.active = root.children[0]
bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
root.scale = (.001,)*3
bpy.ops.wm.save_as_mainfile(filepath=OUT)
