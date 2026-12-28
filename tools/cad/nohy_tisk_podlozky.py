"""Projekty pro PrusaSlicer: díly noh rozmístěné na podložce MK4, s nastavením a blokátory podpěr uvnitř děr."""
import trimesh,shapely,numpy as np,re,zipfile,sys
P=sys.argv[1]+'/'
NAZEV={'SupportBlocker':'blokator podper','SupportEnforcer':'podpery jen tady','ParameterModifier':'most, 1 perimetr','ModelPart':'sloupek pod rohy, po tisku vytahni'}
def threemf(objs, path):
    md = lambda t, k, v: f'<metadata type="{t}" key="{k}" value="{v}"/>'
    res = build = cfg = ''
    for i, (n, m, mod, (x, y), opt) in enumerate(objs, 1):
        mod = [] if mod is None else mod if isinstance(mod, list) else [(mod, 'SupportBlocker', {})]; ms = [m] + [q[0] for q in mod]; nv = 0; v = []; f = []
        for k in ms: v.append(k.vertices); f.append(k.faces + nv); nv += len(k.vertices)
        res += (f'<object id="{i}" type="model"><mesh><vertices>' + ''.join('<vertex x="%.5f" y="%.5f" z="%.5f"/>' % tuple(q) for q in np.vstack(v))
                + '</vertices><triangles>' + ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(q) for q in np.vstack(f)) + '</triangles></mesh></object>')
        build += f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x} {y} 0" printable="1"/>'
        k = len(m.faces)
        cfg += f'<object id="{i}" instances_count="1">' + md('object', 'name', n) + ''.join(md('object', a, b) for a, b in opt.items())
        cfg += f'<volume firstid="0" lastid="{k-1}">' + md('volume', 'name', n) + md('volume', 'volume_type', 'ModelPart') + '</volume>'
        for g, typ, op in mod:
            cfg += (f'<volume firstid="{k}" lastid="{k+len(g.faces)-1}">' + md('volume', 'name', NAZEV[typ]) + (md('volume', 'modifier', 1) if typ != 'ModelPart' else '')
                    + md('volume', 'volume_type', typ) + ''.join(md('volume', a, b) for a, b in op.items()) + '</volume>'); k += len(g.faces)
        cfg += '</object>'
    H = '<?xml version="1.0" encoding="UTF-8"?>\n'; o = 'http://schemas.openxmlformats.org/package/2006/'
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', H + f'<Types xmlns="{o}content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels', H + f'<Relationships xmlns="{o}relationships"><Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model', H + '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06"><metadata name="slic3rpe:Version3mf">1</metadata><metadata name="Application">PrusaSlicer-2.7.2</metadata><resources>' + res + f'</resources><build>{build}</build></model>')
        z.writestr('Metadata/Slic3r_PE_model.config', H + '<config>' + cfg + '</config>')
b=lambda a,c:trimesh.creation.box(bounds=[a,c]);L=lambda n:trimesh.load(P+n+'_poloha_tisku.stl')
V=.32
def most(m,z0,z1=None,p=1):   # celá vrstva stropu, který začíná v z0: přes díru jen obrysový perimetr, zbytek rovné mosty od stěny ke stěně
    a,c=m.bounds;return (b([a[0]-1,a[1]-1,z0],[c[0]+1,c[1]+1,z1 or z0+V]),'ParameterModifier',dict(perimeters=p))
blok=lambda g:(g,'SupportBlocker',{})
o=np.array([92.,51.29,-10.]);bp=trimesh.util.concatenate([b(np.array([109,53.3,-8.])-o,np.array([198,69.0,9.2])-o),b(np.array([198.01,53.3,-8.])-o,np.array([214,66.,9.2])-o)])
o=np.array([130.5,53.95,-7.34]);bi=trimesh.util.concatenate([b(np.array([148.7,56.1,-5.2])-o,np.array([224,66.5,6.3])-o),b([19,12.6,1.],[78,15.7,13.7])])   # díra na tyč a kapsy zubů
pev=dict(fill_density='100%',fill_pattern='rectilinear');sup=dict(support_material=1,support_material_auto=1,support_material_threshold=40,support_material_style='snug',support_material_buildplate_only=0)
br=dict(brim_type='outer_only',brim_width=5)
pz,pi,A,BB=[L(n) for n in('pouzdro_pruziny_v3','pist_v5','drzak_vzpery_A_v5','drzak_vzpery_B_v5')]
O=[('pouzdro_pruziny_v3 %d'%(k+1),pz,[blok(bp),most(pz,17.74)],(8,12+44*k),dict(perimeters=5,**pev,**sup)) for k in range(4)]
O+=[('pist_v5 %d'%(k+1),pi,bi,(142,12+21*k),dict(perimeters=5,**pev,**sup)) for k in range(4)]
O+=[('drzak_vzpery_%s_v5 %d'%(n,k+1),m,None,(142+48*c,102+18*k),dict(perimeters=4,**pev,brim_type='outer_only',brim_width=2)) for c,(n,m) in enumerate((('A',A),('B',BB))) for k in range(4)]
# blokátor podpěr v otvoru na hřídel serva (strop se přemostí)
bt=trimesh.creation.cylinder(radius=3.2,height=3.6,sections=32);bt.apply_translation([6.,10.,1.8])
dr=lambda n,x,y,**k:(n,L(n),bt if 'tocitko' in n else None,(x,y),dict(perimeters=4,**pev,**sup,brim_type='outer_only',brim_width=2,raft_first_layer_expansion=0,**k))
O+=[dr(n,x,178) for n,x in(('odjisteni_pin_v2',142),('odjisteni_tocitko_v2',182),('podlozka_bocnice',205))]
threemf(O,P+'nohy_podlozka_1.3mf')
threemf([dr('odjisteni_pin_v2',100,97,layer_height=.2),dr('odjisteni_tocitko_v2',142,97,layer_height=.2)],P+'odjisteni_nohou.3mf')   # jen pin a točítko
# dva rohy patky začínají ve výšce 39 mm ve vzduchu: sloupek v otvoru na tyč, 0,5 mm od stěn a o vrstvu níž než rohy.
# Podpěry ze sliceru by tam byly dva samostatné sloupky 4 x 2 mm, vysoké 39 mm.
pa=L('patka_v2')
rez=lambda z:shapely.unary_union(pa.section([0,0,1],[0,0,z]).to_2D(to_2D=trimesh.transformations.translation_matrix([0,0,-z]))[0].polygons_full)
st=shapely.unary_union([rez(z) for z in np.arange(.1,38.9,1.6)]).buffer(.5)
sl=max(shapely.get_parts(shapely.box(-9.8,-8,-2.8,8).difference(st)),key=lambda q:q.area);sl=trimesh.creation.extrude_polygon(sl.simplify(.02),38.65)
roh=[(sl,'ModelPart',dict(perimeters=1,fill_density='10%',top_solid_layers=3,bottom_solid_layers=2))]
threemf([('patka_v2 %d'%(k+1),pa,[most(pa,z) for z in(6.4,39.,49.)]+roh,(60+65*(k%2),45+65*(k//2)),dict(perimeters=4,fill_density='40%',fill_pattern='gyroid',**br)) for k in range(4)],P+'nohy_podlozka_2_patky.3mf')
# přední stěnka držáku lidaru začíná nad oknem čoček dvěma proužky, jeden z nich se ničeho nedrží: podpěra jen pod nimi
li=L('drzak_lidaru_na_tyc');ok=b([-12.5,-1.5,0],[12.5,1.5,37.]);ok.apply_transform(trimesh.transformations.rotation_matrix(np.pi/4,[0,0,1]));ok.apply_translation([29.4,13.3,0])
threemf([('drzak_lidaru',li,[(ok,'SupportEnforcer',{})],(105,85),dict(perimeters=2,fill_density='5%',fill_pattern='gyroid',**{**sup,'support_material_auto':0},**br))],P+'nohy_podlozka_3_lidar.3mf')
