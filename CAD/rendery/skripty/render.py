"""Potřebuje pip install bpy. Pořadí: backgrounds.py bg, build.py, render.py, u záběrů s plamenem glow.py.
python render.py <zaber> <sirka_px> <vzorky> <vystup.png>   (rocket.blend z build.py, pozadí v bg/)"""
import bpy, sys, os, math
from mathutils import Vector, Matrix, Quaternion
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from shots import SHOTS
NAME, RES, SPP, OUT = sys.argv[-4], int(sys.argv[-3]), int(sys.argv[-2]), sys.argv[-1]
c = SHOTS[NAME]
PHB = ((0, 30, 60, 90, 110, 115, 116.5), (.7, 46, 82.5, 112, 129.2, 133.2, 135.5))   # úhel noh -> úhel vzpěry (kinematika)
bpy.ops.wm.open_mainfile(filepath=HERE+'/rocket.blend'); sc = bpy.context.scene; col = sc.collection
for g, k, d in (('LAYER_MM', 'layer', 1.5), ('LAYER_DEPTH', 'depth', .3), ('TOW_SCALE', 'tow', .5)):
    bpy.data.node_groups[g].nodes['val'].outputs[0].default_value = c.get(k, d)
def srgb(h):
    q = [int(h[i:i+2], 16)/255 for i in (1, 3, 5)]; return [((x+.055)/1.055)**2.4 if x > .04045 else x/12.92 for x in q]
for p in c.get('hide', []):
    for o in [o for o in bpy.data.objects if o.name.startswith(p)]: bpy.data.objects.remove(o)

# nohy: 'nohy' = vyklopení 0..1 (1 = zajištěno), pružina ve volné délce
if 'nohy' in c:
    import numpy as np
    def ctr(o):
        v = np.empty(len(o.data.vertices)*3); o.data.vertices.foreach_get('co', v); v = v.reshape(-1, 3); return (v.min(0)+v.max(0))/2
    phi = 116.5*c['nohy']; bet = np.interp(phi, *PHB) if phi < 116 else 135.5
    H, S = (47.19, -48.), (58., 97.); FREE = 37.5
    for o in [o for o in bpy.data.objects if o.name.startswith('pruzina_stlacena')]: bpy.data.objects.remove(o)
    bpy.ops.wm.stl_import(filepath=HERE+'/pruzina_volna.stl'); s0 = bpy.context.selected_objects[0]; s0.data.materials.append(bpy.data.materials['alu']); s0.parent = bpy.data.objects['rocket']; s0.name = 'pruzina_volna'
    bpy.ops.object.shade_smooth()
    dm = bpy.data.objects['spring_damper']
    for src in (s0, dm):
        for k in range(1, 4):
            q = src.copy(); q.data = src.data.copy(); q.name = src.name+f'_{k}'; q.data.transform(Matrix.Rotation(k*math.pi/2, 4, 'Y')); col.objects.link(q)
    for o in list(bpy.data.objects):
        n = o.name; leg = n.startswith(('drzic_secondary_rod', 'uhlikova_tycka', 'Noha_konec')); st = n.startswith(('pouzdro_pruziny', 'pist', 'carbon_rod1', 'spring_damper', 'pruzina_volna'))
        if not (leg or st): continue
        x = ctr(o); th = math.pi/4+math.pi/2*round((math.atan2(x[2], x[0])-math.pi/4)/(math.pi/2))
        C, a, sh = (H, phi, 0) if leg else (S, bet, FREE if n.startswith(('pist', 'carbon_rod1')) else 0)
        p = Vector((C[0]*math.cos(th), C[1], C[0]*math.sin(th))); t = Vector((-math.sin(th), 0, math.cos(th)))
        o.matrix_local = Matrix.Translation(p) @ Matrix.Rotation(-math.radians(a), 4, t) @ Matrix.Translation(-p) @ Matrix.Translation((0, sh, 0))

# poloha: bod CADu y=cy (mm) leží v počátku, osa špičky míří do 'axis', 'roll' otáčí kolem osy
root = bpy.data.objects['rocket']; ax = Vector(c['axis']).normalized()
q = Vector((0, -1, 0)).rotation_difference(ax)
R = Quaternion(ax, math.radians(c.get('roll', 0))) @ q
T = Matrix.Translation(Vector(c.get('pos', (0, 0, 0)))) @ R.to_matrix().to_4x4() @ Matrix.Scale(.001, 4) @ Matrix.Translation((0, -c.get('cy', 328), 0))
root.matrix_world = T
P = lambda y: T @ Vector((0, y, 0))

def nodes(m): 
    m.use_nodes = True; t = m.node_tree; t.nodes.clear(); return t
def flame(exit_y, d, L=.30, strength=1.0):
    """Plamen jako svítící objem. Začíná na průměru ústí trysky (18 mm), nejširší místo je 1,25x."""
    r0 = .009; dom = r0*2.2
    bpy.ops.mesh.primitive_cylinder_add(vertices=32, radius=dom, depth=L); o = bpy.context.object
    o.rotation_mode = 'QUATERNION'; o.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(d); o.location = P(exit_y)+d*(L/2-.002)
    m = bpy.data.materials.new('plamen'); t = nodes(m); N, K = t.nodes, t.links
    def f(op, *a):
        n = N.new('ShaderNodeMath'); n.operation = op
        for i, x in enumerate(a):
            if isinstance(x, (int, float)): n.inputs[i].default_value = x
            else: K.new(x, n.inputs[i])
        return n.outputs[0]
    s = N.new('ShaderNodeSeparateXYZ'); K.new(N.new('ShaderNodeTexCoord').outputs['Object'], s.inputs[0])
    z = f('ADD', f('DIVIDE', s.outputs[2], L), .5)                       # 0 tryska, 1 konec
    cv = N.new('ShaderNodeCombineXYZ')
    for i, (a, k) in enumerate(((s.outputs[0], 90), (s.outputs[1], 90), (s.outputs[2], 22))): K.new(f('MULTIPLY', a, k), cv.inputs[i])
    ns = N.new('ShaderNodeTexNoise'); ns.inputs['Scale'].default_value = 1; ns.inputs['Detail'].default_value = 3; K.new(cv.outputs[0], ns.inputs['Vector'])
    tur = f('MULTIPLY', f('SUBTRACT', ns.outputs[0], .5), f('ADD', .15, f('MULTIPLY', z, 1.5)))
    fc = N.new('ShaderNodeFloatCurve'); cu = fc.mapping.curves[0]
    for x, y in ((.18, .625), (.5, .46), (.8, .22)): cu.points.new(x, y)
    cu.points[0].location = (0, .5); cu.points[-1].location = (1, .03); fc.mapping.update(); K.new(z, fc.inputs['Value'])
    rad = f('MULTIPLY', fc.outputs[0], 2*r0)
    r = f('DIVIDE', f('SQRT', f('ADD', f('MULTIPLY', s.outputs[0], s.outputs[0]), f('MULTIPLY', s.outputs[1], s.outputs[1]))), rad)
    e = f('SUBTRACT', 1.0, f('ADD', r, tur)); e = f('MINIMUM', f('MAXIMUM', e, 0), 1)
    heat = f('MULTIPLY', e, f('SUBTRACT', 1.15, f('MULTIPLY', z, .75)))
    cr = N.new('ShaderNodeValToRGB'); el = cr.color_ramp.elements
    el[0].position = 0; el[0].color = srgb('#ff6a08')+[1]; el[1].position = .55; el[1].color = srgb('#ffeeb8')+[1]
    a = el.new(.3); a.color = srgb('#ffa51f')+[1]; K.new(heat, cr.inputs[0])
    dia = f('ADD', 1, f('MULTIPLY', f('SINE', f('MULTIPLY', z, 60)), f('MULTIPLY', .35, f('SUBTRACT', 1, z))))
    st = f('MULTIPLY', f('MULTIPLY', f('POWER', e, 1.1), dia), 680*strength)
    em = N.new('ShaderNodeEmission'); K.new(cr.outputs[0], em.inputs[0]); K.new(st, em.inputs[1])
    ab = N.new('ShaderNodeVolumeAbsorption'); ab.inputs['Color'].default_value = (0, 0, 0, 1); K.new(f('MULTIPLY', e, 350), ab.inputs['Density'])
    su = N.new('ShaderNodeAddShader'); K.new(em.outputs[0], su.inputs[0]); K.new(ab.outputs[0], su.inputs[1])
    K.new(su.outputs[0], N.new('ShaderNodeOutputMaterial').inputs['Volume']); o.data.materials.append(m); o.visible_shadow = False
    c['_flame'] = (P(exit_y), P(exit_y)+d*L)
    pl = bpy.data.lights.new('zar', 'POINT'); pl.energy = c.get('flame_light', 3); pl.color = srgb('#ffb060'); pl.shadow_soft_size = .02
    po = bpy.data.objects.new('zar', pl); col.objects.link(po); po.location = P(exit_y)+d*.07
def smoke(exit_y, d, start, L, r1, dens):
    """Řídká kouřová stopa, začíná až za plamenem."""
    bpy.ops.mesh.primitive_cylinder_add(vertices=32, radius=r1*1.3, depth=L); o = bpy.context.object
    o.rotation_mode = 'QUATERNION'; o.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(d); o.location = P(exit_y)+d*(start+L/2)
    m = bpy.data.materials.new('kour'); t = nodes(m); N, K = t.nodes, t.links
    def f(op, *a):
        n = N.new('ShaderNodeMath'); n.operation = op
        for i, x in enumerate(a):
            if isinstance(x, (int, float)): n.inputs[i].default_value = x
            else: K.new(x, n.inputs[i])
        return n.outputs[0]
    tc = N.new('ShaderNodeTexCoord').outputs['Object']; s = N.new('ShaderNodeSeparateXYZ'); K.new(tc, s.inputs[0])
    z = f('ADD', f('DIVIDE', s.outputs[2], L), .5)
    n = N.new('ShaderNodeTexNoise'); n.inputs['Scale'].default_value = 11; n.inputs['Detail'].default_value = 5; K.new(tc, n.inputs['Vector'])
    rad = f('ADD', .010, f('MULTIPLY', f('POWER', z, .8), r1))
    r = f('DIVIDE', f('SQRT', f('ADD', f('MULTIPLY', s.outputs[0], s.outputs[0]), f('MULTIPLY', s.outputs[1], s.outputs[1]))), rad)
    e = f('SUBTRACT', f('ADD', 1.0, f('MULTIPLY', f('SUBTRACT', n.outputs[0], .52), 4.5)), r)
    e = f('MULTIPLY', f('MINIMUM', f('MAXIMUM', e, 0), 1), f('MINIMUM', f('MULTIPLY', z, 6), 1))
    v = N.new('ShaderNodeVolumeScatter'); v.inputs['Color'].default_value = (.93, .93, .95, 1); K.new(f('MULTIPLY', e, dens), v.inputs['Density'])
    K.new(v.outputs[0], N.new('ShaderNodeOutputMaterial').inputs['Volume']); o.data.materials.append(m)
if c.get('flame') == 'start':  flame(898.0, -ax, c.get('flame_len', .36), c.get('flame_str', 1))
if c.get('flame') == 'pristani': flame(-132.5, ax, c.get('flame_len', .26), c.get('flame_str', 1))
if 'smoke' in c: smoke(898.0, -ax, *c['smoke'])

# svět: osvětlení HDRI z Blenderu, kamera vidí obrázek pozadí
w = bpy.data.worlds.new('w'); sc.world = w; t = nodes(w); N, K = t.nodes, t.links
out = N.new('ShaderNodeOutputWorld'); mx = N.new('ShaderNodeMixShader'); b1 = N.new('ShaderNodeBackground'); b2 = N.new('ShaderNodeBackground')
hd = N.new('ShaderNodeTexEnvironment'); hd.image = bpy.data.images.load(os.path.join(bpy.utils.resource_path('LOCAL'), 'datafiles/studiolights/world', c.get('hdri', 'studio')+'.exr'))
mp = N.new('ShaderNodeMapping'); mp.inputs['Rotation'].default_value[2] = math.radians(c.get('hdri_rot', 0))
tc = N.new('ShaderNodeTexCoord'); K.new(tc.outputs['Generated'], mp.inputs[0]); K.new(mp.outputs[0], hd.inputs[0]); K.new(hd.outputs[0], b1.inputs[0]); b1.inputs[1].default_value = c.get('hdri_str', .6)*1.6
if c.get('bg'):
    im = N.new('ShaderNodeTexImage'); im.image = bpy.data.images.load(f"{HERE}/bg/{c['bg']}.png"); im.extension = 'EXTEND'
    K.new(tc.outputs['Window'], im.inputs[0]); K.new(im.outputs[0], b2.inputs[0])
else: sc.render.film_transparent = True
K.new(N.new('ShaderNodeLightPath').outputs['Is Camera Ray'], mx.inputs[0]); K.new(b1.outputs[0], mx.inputs[1]); K.new(b2.outputs[0], mx.inputs[2]); K.new(mx.outputs[0], out.inputs[0])
def aim(o, a, b): o.location = a; o.rotation_euler = (Vector(b)-Vector(a)).to_track_quat('-Z', 'Y').to_euler()
for loc, size, power, color in c['lights']:
    L = bpy.data.lights.new('l', 'AREA'); L.size = size; L.energy = power*c.get('gain', 2); L.color = srgb(color)
    o = bpy.data.objects.new('l', L); col.objects.link(o); aim(o, loc, c.get('light_at', (0, 0, 0))); o.visible_camera = False
cam = bpy.data.cameras.new('c'); cam.lens = c['lens']; cam.clip_start = .01; o = bpy.data.objects.new('c', cam); col.objects.link(o); sc.camera = o; aim(o, c['cam'], c['look'])
if 'dof' in c:
    cam.dof.use_dof = True; cam.dof.aperture_fstop = c['dof']; fp = Vector(c.get('focus', c['look'])); cam.dof.focus_distance = (fp-o.location).length
if 'louka' in c:
    import louka; louka.build(sc, c, c['cam'], c['look'])
r = sc.render; r.engine = 'CYCLES'; cy = sc.cycles; cy.device = 'CPU'; cy.samples = SPP; cy.use_denoising = True; cy.max_bounces = 4; cy.volume_bounces = 1
cy.use_adaptive_sampling = True; cy.adaptive_threshold = .03
r.resolution_x = RES; r.resolution_y = int(RES*c.get('aspect', 9/16)); r.image_settings.file_format = 'PNG'; r.image_settings.color_mode = 'RGB' if c.get('bg') or 'louka' in c else 'RGBA'
sc.view_settings.view_transform = 'Khronos PBR Neutral'; sc.view_settings.exposure = c.get('exp', 0)
if os.environ.get('CROP'):                      # náhled výřezu v plném rozlišení: x0,y0,x1,y1 (0-1, zdola)
    r.use_border = r.use_crop_to_border = True; r.border_min_x, r.border_min_y, r.border_max_x, r.border_max_y = map(float, os.environ['CROP'].split(','))
if '_flame' in c:                               # poloha plamene v obraze pro glow.py
    import json; from bpy_extras.object_utils import world_to_camera_view as wv
    bpy.context.view_layer.update(); json.dump([[v[0], 1-v[1]] for v in (wv(sc, o, Vector(p)) for p in c['_flame'])], open(OUT+'.json', 'w'))
if os.environ.get('DBG'):
    for n in os.environ['DBG'].split(','):
        for o in [o for o in sc.objects if o.name.startswith(n)]: bpy.data.objects.remove(o)
    cy.time_limit = float(os.environ.get('TL', 0))
r.filepath = OUT; bpy.ops.render.render(write_still=True)
