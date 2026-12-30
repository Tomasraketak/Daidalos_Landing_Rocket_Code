"""Tiskový projekt dvirka_ariadna_v4 naležato vnější stranou nahoru, s namalovanými podpěrami.
    python dvirka_v4_tisk.py dvirka_ariadna_v4.stl vystupni_slozka     (vedle musí být trupy_tisk.py jako modul)"""
import sys,re,zipfile,numpy as np,trimesh,trupy_tisk as tt
src,O=sys.argv[1:3];INI='/usr/share/PrusaSlicer/profiles/PrusaResearch.ini'
m=trimesh.load(src);m.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2,(0,1,0)));m.apply_translation(-m.bounds[0]);xy=((np.array([250,210])-m.extents[:2])/2).round(1)
def zapis(out,paint,**z):
    k=dict(support_material=1,support_material_style='snug',support_material_threshold=40,support_material_buildplate_only=0,support_material_contact_distance=.2,support_material_interface_layers=3,support_material_spacing=2.5);k.update(z)
    tt.projekt([('dvirka_ariadna_v4',m,xy,dict(perimeters=3,fill_density='20%',fill_pattern='gyroid',brim_type='outer_only',brim_width=4))],out,tt.profil(INI,k))
    if paint is not None:
        a=zipfile.ZipFile(out);F={n:a.read(n) for n in a.namelist()};a.close();i=iter(range(10**9))
        F['3D/3dmodel.model']=re.sub(r'(<triangle [^>]*?)/>',lambda g:g[1]+(' slic3rpe:custom_supports="4"' if next(i) in paint else '')+'/>',F['3D/3dmodel.model'].decode()).encode()
        with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as a:
            for n,b in F.items():a.writestr(n,b)
zapis(O+'/auto.3mf',None,support_material_auto=1,binary_gcode=0);tt.slic(O+'/auto.3mf',O+'/auto.gcode')
f=tt.vynutit(m,None,xy,np.zeros(len(m.faces),bool),tt.podpery(O+'/auto.gcode'))
print('vynuceno',len(f),'cm2',m.area_faces[f].sum()/100);zapis(O+'/dvirka_ariadna_v4.3mf',set(map(int,f)),support_material_auto=0)
