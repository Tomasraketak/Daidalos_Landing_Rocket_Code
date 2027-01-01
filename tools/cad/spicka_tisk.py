"""Tiskové projekty 3MF špičky pro PrusaSlicer (MK4, tryska 0,6 mm, PETG), podpěry namalované, automatické vypnuté.

    python spicka_tisk.py vystupni_slozka [slozka_s_STL]

Potřebuje trimesh, scipy a prusa-slicer. Podepře se každá plocha ležatější než 40°, kromě těch v BLOK (krátké mosty,
vodorovné díry, vnitřky drážek a kapes). Souřadnice v BLOK jsou v poloze pro tisk od rohu obálky dílu."""
import sys,os,re,zipfile,numpy as np,trimesh
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import trupy_tisk as TT
INI='/usr/share/PrusaSlicer/profiles/PrusaResearch.ini'
VSE=(-1e3,1e3)
# z od,do  x od,do  y od,do
BLOK=dict(
 horni_spicka_v4=[(150,190,*VSE,*VSE),              # strop v hrotu, most 4 mm
  (14.4,15.4,*VSE,*VSE),                            # kapsy magnetů
  (15.8,16.9,40,70,84,88),                         # díry na čep páky
  (17.0,20.6,20,45,80,92),(0,.6,*VSE,*VSE)],        # stříška kapsy u čepu 45°, zkosení kolejniček
 dolni_spicka_v4=[(6,7.2,*VSE,*VSE),                # díry M4
  (24.5,29.6,7,15,*VSE),(24.5,29.6,87,95,*VSE)],    # drážky kolejniček a vývrty pružin
 horni_spicka_dvirka_v4=[(0,77,*VSE,*VSE)],         # kapsy magnetů, jinak nic nevisí
 odjisteni_paka_v2=[(0,1.35,*VSE,*VSE),(5,7,*VSE,*VSE)],   # oblina u podložky, díra na čep
 odjisteni_servo_packa_v3=[(0,5,*VSE,*VSE)])        # blána nad drážkováním, most 6 mm
DOLE=[(49.3,0),(51.5,0),(51.5,.7),(49.8,.7),(49.3,.4)]   # sražení zasouvaného konce proti sloní noze
def dil(cesta,uhel,at,opt,rozsahy=(),sraz=None):
    n=os.path.basename(cesta);m=trimesh.load(cesta+'.stl');m.merge_vertices();assert m.is_watertight and m.volume>0,n
    m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(uhel),(1,0,0)));osa=-m.bounds[0];m.apply_translation(osa);c=m.triangles_center;B=np.zeros(len(c),bool)
    for a,b,x0,x1,y0,y1 in BLOK.get(re.sub('_[123]_te.*','',n),[]):B|=(c[:,2]>=a)&(c[:,2]<=b)&(c[:,0]>=x0)&(c[:,0]<=x1)&(c[:,1]>=y0)&(c[:,1]<=y1)
    nz=m.face_normals[:,2];f=(nz<-.76)&(m.triangles[:,:,2].max(1)>.35)&~B
    V=[(n,'ModelPart',m)]
    if sraz:q=TT.rot(sraz);q.apply_translation((osa[0],osa[1],0));V.append(('srazeni hrany u podlozky','NegativeVolume',q))
    return dict(n=n,V=V,f=set(np.where(f)[0]),b=set(np.where(B&(nz<-.3))[0]),xy=(at[0]-m.extents[0]/2,at[1]-m.extents[1]/2),opt=opt,r=rozsahy)
def zapis(D,out,**zm):
    """Víc dílů, každý s namalovanými podpěrami, zápornými objemy a rozsahy výšek."""
    O=[]
    for d in D:
        vo=np.cumsum([0]+[len(q.vertices) for *_,q in d['V']])
        class S:vertices=np.vstack([q.vertices for *_,q in d['V']]);faces=np.vstack([q.faces+k for (*_,q),k in zip(d['V'],vo)])
        O.append((d['n'],S,tuple(np.round(d['xy'],3)),d['opt']))
    TT.projekt(O,out,TT.profil(INI,{**TT.KLIC,'support_material_auto':0,'brim_type':'outer_only','brim_width':5,**zm}))
    z=zipfile.ZipFile(out);F={n:z.read(n) for n in z.namelist()};z.close()
    P=F['3D/3dmodel.model'].decode().split('<object ');Q=F['Metadata/Slic3r_PE_model.config'].decode().split('<object ')
    for i,d in enumerate(D,1):
        c=iter(range(10**9));P[i]=re.sub(r'(<triangle [^>]*?)/>',lambda g:(lambda j:g[1]+(' slic3rpe:custom_supports="4"' if j in d['f'] else ' slic3rpe:custom_supports="8"' if j in d['b'] else '')+'/>')(next(c)),P[i])
        fo=np.cumsum([0]+[len(q.faces) for *_,q in d['V']])
        v=''.join(f'<volume firstid="{fo[k]}" lastid="{fo[k+1]-1}"><metadata type="volume" key="name" value="{a}"/><metadata type="volume" key="volume_type" value="{t}"/></volume>' for k,(a,t,_) in enumerate(d['V']))
        Q[i],k=re.subn(r'<volume .*</volume>',v,Q[i]);assert k==1
    F['3D/3dmodel.model']='<object '.join(P).encode();F['Metadata/Slic3r_PE_model.config']='<object '.join(Q).encode()
    R=''.join(f'<object id="{i}">'+''.join(f'<range min_z="{a}" max_z="{b}">'+''.join(f'<option opt_key="{k}">{w}</option>' for k,w in q.items())+'</range>' for a,b,q in d['r'])+'</object>' for i,d in enumerate(D,1) if d['r'])
    if R:F['Metadata/Prusa_Slicer_layer_config_ranges.xml']=('<?xml version="1.0" encoding="utf-8"?>\n<objects>'+R+'</objects>').encode()
    with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
        for n,b in F.items():z.writestr(n,b)
def slic(a,g):TT.subprocess.run(['prusa-slicer','--export-gcode','--dont-arrange','--binary-gcode=0','--arc-fitting','disabled',a,'-o',g],check=True,capture_output=True)   # bez přerovnání, jako v okně PrusaSliceru
def main(O,S):
    os.makedirs(O+'/pracovni',exist_ok=True);G=lambda p,v:dict(perimeters=p,fill_density=v,fill_pattern='gyroid')
    maly=dict(perimeters=4,fill_density='100%',fill_pattern='rectilinear',layer_height=.2)
    T={'1_horni_spicka':[dil(S+'horni_spicka_v4',-90,(125,105),G(3,'25%'),[(0,45,dict(layer_height=.32,perimeters=4,fill_density='40%'))])],
       '2_dolni_spicka_paka_packy':[dil(S+'dolni_spicka_v4',-90,(85,105),G(4,'40%'),sraz=DOLE),dil(S+'odjisteni_paka_v2',90,(172,105),maly)]
         +[dil(S+f'odjisteni_servo_packa_v3_{a}_poloha_tisku',0,(215,65+40*k),maly) for k,a in enumerate(('1_tecka','2_tecky','3_tecky'))],
       '3_dvirka':[dil(S+'horni_spicka_dvirka_v4',90,(125,105),G(3,'25%'))]}
    for n,D in T.items():
        f=f'{O}/{n}.3mf';zapis(D,f);slic(f,f'{O}/pracovni/{n}.gcode');t=open(f'{O}/pracovni/{n}.gcode',errors='replace').read()
        print(n,re.search(r'filament used \[g\] = ([\d.]+)',t)[1],'g',re.search(r'printing time \(normal mode\) = (.*)',t)[1],[(d['n'],len(d['f']),'%.1f cm2'%(d['V'][0][2].area_faces[list(d['f'])].sum()/100 if d['f'] else 0)) for d in D],flush=True)
if __name__=='__main__':main(sys.argv[1],(sys.argv[2] if len(sys.argv)>2 else TT.CAD+'01_spicka/k_vyrobe').rstrip('/')+'/')
