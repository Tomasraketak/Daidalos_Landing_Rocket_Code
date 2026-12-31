"""Animace rozsahu TVC ±5° v obou osách: co se hýbe a co se proti předchozímu návrhu změnilo.

    xvfb-run -a python animace_tvc.py snimky|video vystup [cislo snimku ...]"""
import sys,os,subprocess,numpy as np,pyvista as pv,multiprocessing as mp
from PIL import Image,ImageDraw,ImageFont
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import kolize_tvc as K
from kolize_tvc import P,pose,L,SX,tr,rot,O,Y
W,H,FPS=1600,900,25; BG='#f4f2ee'
SEDA,TMAVA='#b9bec5','#6d747d'
C3='03_tvc_a_motor_pristani/nepouzivat/'
ZMENA={'P1':('#e8873a','trup P1: plytké vybrání zevnitř'),'servo_X_paka_v5':('#2f6fc4','páka serva X: čep o 5 mm vedle'),'servo_X_tahlo_v2':('#3fa34d','táhlo X: o 1 mm níž'),
 'tvc_drzak_motoru_v3':('#17a2b8','držák motoru: čep o 5 mm vedle'),'krytka_motor':('#8e44ad','krytky táhel: nižší'),'dolni_spicka_v4':('#d4b02a','dolní špička: oblé vybrání')}
for k in('krytka_pakaX','krytka_ram','krytka_pakaY'): ZMENA[k]=('#8e44ad',None)
CEP='#d6336c'
NIC={'P2','dvirka_ariadna_v3','rbf_kryt','rbf_pin','hlava_X','hlava_Y','servo_spicky','odjisteni_servo_packa_v3'}
def barva(n):
    if n in ZMENA: return ZMENA[n][0]
    if n.startswith('cep_'): return CEP
    return TMAVA if n.startswith(('motor_','servo_klapek','pripojeni','servo_X','servo_Y')) and 'paka' not in n and 'tahlo' not in n else SEDA
def stare():
    D={n:P[n] for n in P}; D['servo_X_paka_v5']=('XH',L(C3+'servo_X_paka_v4',SX)); D['servo_X_tahlo_v2']=('XL',L(C3+'servo_X_tahlo_v1')); D['tvc_drzak_motoru_v3']=('M',L(C3+'tvc_drzak_motoru_v2'))
    D['dolni_spicka_v4']=('B',L('01_spicka/nepouzivat/dolni_spicka_v2_drazky25'))
    for k in('krytka_motor','krytka_pakaX'): D[k]=(P[k][0],P[k][1].copy().apply_transform(tr(5,0,1)))
    return D
def poseold(x,y):
    b=dict(K.FBX); K.FBX.update(P0=(14,95.,30),Q0=(0,95.,30)); T=pose(x,y)[0]; K.FBX.update(b); return T
def rozsah(m,o,n): return pv.wrap(m).clip(normal=n,origin=o,invert=False)
class Pohled:
    """Jeden výřez obrazu; díly drží jako aktéry a jen jim mění matici."""
    def __init__(s,D,w,h,jen=None,rez=(),pruhledne={}):
        s.p=pv.Plotter(off_screen=True,window_size=(w,h),lighting='three lights'); s.p.set_background(BG); s.p.enable_anti_aliasing('msaa',multi_samples=8); s.a={}; s.D=D; s.rez=None
        for n,(g,m) in D.items():
            if n in NIC or (jen and n not in jen): continue
            q=pv.wrap(m)
            if g=='B':
                for o,nr in rez: q=q.clip(normal=nr,origin=o,invert=False)
                if not q.n_points: continue
            q=q.extract_surface() if not isinstance(q,pv.PolyData) else q
            q=q.compute_normals(split_vertices=True,feature_angle=35)
            s.a[n]=(g,s.p.add_mesh(q,color=barva(n),smooth_shading=True,specular=.15,opacity=pruhledne.get(n,1.),show_edges=False))
    def snimek(s,T,cam,zoom=None):
        for n,(g,a) in s.a.items():
            if s.rez and g!='B':                                   # pohyblivé díly řízne ve stejné rovině jako trup
                m=rez_plny(s.D[n][1].copy().apply_transform(T[g]),*s.rez); a.visibility=len(m.faces)>0
                if len(m.faces): a.mapper.dataset=pv.wrap(m).compute_normals(split_vertices=True,feature_angle=35)
            else: a.user_matrix=T[g]
        s.p.camera.position,s.p.camera.focal_point,s.p.camera.up=cam[0],cam[1],cam[2]; s.p.camera.view_angle=cam[3]; s.p.renderer.ResetCameraClippingRange()
        s.p.render(); return Image.fromarray(s.p.screenshot(return_img=True)[...,:3])
F=lambda v,t='Regular':ImageFont.truetype(f'/usr/share/fonts/opentype/inter/Inter-{t}.otf',v)
Q=lambda s:'Bold' if s else 'Regular'
D1={'P1','servo_X_paka_v5','servo_X_tahlo_v2','tvc_drzak_motoru_v3','krytka_motor','krytka_pakaX'}
D2={'dolni_spicka_v4','servo_klapek','pripojeni_k_motoru_1','pripojeni_k_motoru_2','motor_pristani_trubka'}
def rez_plny(m,o,n):
    import trimesh; return trimesh.intersections.slice_mesh_plane(m,n,o,cap=True)
def detail(D,o,n,co):
    E={}
    for k in co:
        g,m=D[k]; E[k]=(g,rez_plny(m,o,n) if g=='B' else m)
    return E
CAM1=((14,400,40),(14,92,40),(0,0,1),8); CAM2=((-13,-400,-40),(-13,-74,-40),(0,0,1),9)
_v={}
def pohledy(co):
    if co not in _v:
        if co=='hlavni':
            a=Pohled({n:q for n,q in P.items() if n!='servo_Y'},600,840,rez=[((0,0,0),(-.35,0,-1))]); _v[co]=a
            s=pv.wrap(P['servo_Y'][1]).compute_normals(split_vertices=True); a.a['servo_Y']=('B',a.p.add_mesh(s,color=TMAVA,smooth_shading=True))
        else:
            D=stare() if co[0]=='s' else P; o,n,j=((0,92,0),(0,-1,0),D1) if co[1]=='1' else ((0,-74.2,0),(0,1,0),D2)
            _v[co]=Pohled(detail(D,o,n,j),700,400); _v[co].rez=(o,n) if co[1]=='2' else None
    return _v[co]
def prunik(T,co):
    """Kde se předchozí díly prolínají, jako jedna síť (None = nikde)."""
    import trimesh
    D=stare() if 'D' not in _v else _v['D']; _v['D']=D
    if 'kus' not in _v:
        a=P['P1'][1]
        for o,n in (((0,70,0),(0,1,0)),((0,130,0),(0,-1,0)),((0,0,15),(0,0,1))): a=trimesh.intersections.slice_mesh_plane(a,n,o,cap=True)
        _v['kus']={'1':a,'2':D['dolni_spicka_v4'][1]}
    o=[]
    for k in (('servo_X_paka_v5','servo_X_tahlo_v2','krytka_pakaX','krytka_motor') if co=='1' else ('servo_klapek',)):
        g,m=D[k]; r=trimesh.boolean.intersection([m.copy().apply_transform(T[g]),_v['kus'][co]],engine='manifold',check_volume=False)
        if len(r.faces) and r.volume>.02: o.append(r)
    return trimesh.util.concatenate(o) if o else None
def cervene(im,T,co,cam):
    m=prunik(T,co)
    if m is None: return im
    p=pv.Plotter(off_screen=True,window_size=im.size,lighting='none'); p.set_background('black'); p.add_mesh(pv.wrap(m),color='white',lighting=False)
    p.camera.position,p.camera.focal_point,p.camera.up=cam[:3]; p.camera.view_angle=cam[3]; p.renderer.ResetCameraClippingRange(); k=Image.fromarray(p.screenshot(return_img=True)[...,0]); p.close()
    im=im.copy(); im.paste(Image.new('RGB',im.size,'#e01010'),mask=k); return im
def cesta():
    """Seznam (scéna, x, y, podíl scény)."""
    o=[]; S=lambda t:t*t*(3-2*t); n=lambda s:int(s*FPS)
    o+=[('zmeny',0,0,i/n(6)) for i in range(n(6))]
    for sc in 'xy': o+=[(sc,*((v,0) if sc=='x' else (0,v)),i/n(5)) for i in range(n(5)) for v in [5*np.sin(2*np.pi*i/n(5))]]
    B=[(0,0),(-5,5),(5,5),(5,-5),(-5,-5),(-5,5),(0,0)]; d=[1.2,2.4,2.4,2.4,2.4,1.2]
    for a,b,t in zip(B,B[1:],d): o+=[('obvod',a[0]+(b[0]-a[0])*S(i/n(t)),a[1]+(b[1]-a[1])*S(i/n(t)),0) for i in range(n(t))]
    N=n(9); o+=[('nahodne',5*np.sin(2*np.pi*3*i/N),5*np.sin(2*np.pi*4*i/N),0) for i in range(N)]
    for i in range(n(8)): t=min(1,i/n(3)); o.append(('drive',-5*S(t),5*S(t),i/n(8)))
    return o
NAD=dict(zmeny='Barevně díly, které se změnily',x='Osa X: −5° až +5°',y='Osa Y: −5° až +5°',obvod='Obvod čtverce: obě osy naráz až do rohů',nahodne='Libovolná kombinace X a Y uvnitř ±5°',drive='Nejhorší roh X −5°, Y +5°: předchozí návrh a teď')
st=lambda v:('%+.1f°'%(v if abs(v)>.05 else 0)).replace('.',',').replace('-','−').replace('+0,0','0,0')
def vule(q,D=None):
    """Nejmenší vůle v mm mezi díly, které se k sobě nemají dostat (nad 2 mm vrací 2)."""
    return min([t[0] for t in K.near(*q,2.)]+[2.])
def vule_stara(q):
    b=dict(P),dict(K.FBX); P.update(stare()); K.OB.clear(); K.FBX.update(P0=(14,95.,30),Q0=(0,95.,30)); r=vule(q); P.clear(); P.update(b[0]); K.FBX.update(b[1]); K.OB.clear(); return r
def ram(i):
    sc,x,y,u=CES[i]; im=Image.new('RGB',(W,H),BG); d=ImageDraw.Draw(im); INK='#22262b'; SE='#5d646c'
    d.text((36,20),NAD[sc],font=F(34,'Bold'),fill=INK); T=pose(x,y)[0]
    def stitek(p,t,c='#ffffff',b=INK):
        w=d.textlength(t,font=F(19,'SemiBold')); d.rounded_rectangle((p[0],p[1],p[0]+w+22,p[1]+34),8,fill=b); d.text((p[0]+11,p[1]+5),t,font=F(19,'SemiBold'),fill=c)
    if sc=='drive':
        To=poseold(x,y); kol=VS[i]<=0
        for r,(c1,cam) in enumerate((('1',CAM1),('2',CAM2))):
            im.paste(cervene(pohledy('s'+c1).snimek(To,cam),To,c1,cam),(60,96+r*400)); im.paste(pohledy('n'+c1).snimek(T,cam),(840,96+r*400))
        stitek((76,104),'Předchozí návrh'); stitek((856,104),'Teď')
        if kol: stitek((270,104),'díly do sebe narážejí (červeně)',b='#c62828')
        stitek((930,104),f'nejmenší vůle {VU[i]:.1f} mm'.replace('.',','),b='#2e7d32')
        d.rectangle((60,492,W-60,500),fill=BG); d.line((800,100,800,880),fill='#c9c5bd',width=2)
        for r,t in enumerate(('Páka serva X, táhlo a trup P1 (pohled shora)','Servo klapek a dolní špička (řez, pohled zdola)')): 
            for xx in(76,856): stitek((xx,452+r*400-(8 if r else 0)),t,c=INK,b='#ffffff')
        d.text((W-300,30),f'X {st(x)}   Y {st(y)}',font=F(30,'Bold'),fill=INK); return im
    a=np.radians(32+10*np.sin(2*np.pi*i/(FPS*16))); im.paste(pohledy('hlavni').snimek(T,((620*np.sin(a),180,620*np.cos(a)),(0,12,0),(0,1,0),26.5)),(330,60))
    im.paste(pohledy('n1').snimek(T,CAM1),(900,60)); im.paste(pohledy('n2').snimek(T,CAM2),(900,480))
    d.rectangle((900,60,1599,459),outline='#c9c5bd'); d.rectangle((900,480,1599,879),outline='#c9c5bd')
    stitek((912,70),'Páka serva X a trup P1, pohled shora'); stitek((912,490),'Servo klapek a dolní špička, řez zdola')
    yy=92
    for n,(c,t) in ZMENA.items():
        if t:
            t1,t2=t.split(': '); d.rounded_rectangle((36,yy+3,58,yy+25),5,fill=c); d.text((70,yy),t1,font=F(20,'SemiBold'),fill=INK); d.text((70,yy+25),t2,font=F(17),fill=SE); yy+=58
    d.rounded_rectangle((36,yy+3,58,yy+25),5,fill=CEP); d.text((70,yy),'hliníkové čepy os',font=F(20,'SemiBold'),fill=INK); d.text((70,yy+25),'hotové, beze změny',font=F(17),fill=SE); yy+=58
    cx,cy,k=150,yy+128,20; d.rectangle((cx-5*k,cy-5*k,cx+5*k,cy+5*k),fill='#fff',outline=INK,width=2); d.line((cx-5*k,cy,cx+5*k,cy),fill='#d5d1c9'); d.line((cx,cy-5*k,cx,cy+5*k),fill='#d5d1c9')
    j=i
    while j>0 and CES[j-1][0]==sc: j-=1
    if i-j>1: d.line([(cx+CES[q][1]*k,cy-CES[q][2]*k) for q in range(j,i+1)],fill='#9bb4d8',width=3,joint='curve')
    d.ellipse((cx+x*k-8,cy-y*k-8,cx+x*k+8,cy-y*k+8),fill='#c62828')
    d.text((cx-5*k,cy+5*k+5),'čtverec ±5° × ±5°',font=F(17),fill=SE)
    d.text((266,cy-52),'X '+st(x),font=F(28,'Bold'),fill=INK); d.text((266,cy-14),'Y '+st(y),font=F(28,'Bold'),fill=INK)
    v=VU[i]; d.text((36,cy+5*k+32),'nejmenší vůle '+('nad 2 mm' if v>=2 else f'{v:.1f} mm'.replace('.',',')),font=F(22,'SemiBold'),fill='#2e7d32' if v>0 else '#c62828')
    return im
CES=cesta(); VU={}; VS={}
def _v1(q): return q,vule(q)
def _v2(q): return q,vule_stara(q)
def _r(i): return ram(i).tobytes()
if __name__=='__main__':
    co,out,*c=sys.argv[1:]; idx=[int(q) for q in c] or list(range(len(CES))); kl=lambda i:(round(CES[i][1],1),round(CES[i][2],1)); G=mp.get_context('fork')
    with G.Pool(4) as p:
        a=dict(p.imap_unordered(_v1,sorted({kl(i) for i in idx}),chunksize=8)); b=dict(p.imap_unordered(_v2,sorted({kl(i) for i in idx if CES[i][0]=='drive'}),chunksize=2))
    VU={i:a[kl(i)] for i in idx}; VS={i:b[kl(i)] for i in idx if CES[i][0]=='drive'}; print(len(CES)/FPS,'s, nejmenší vůle',min(VU.values()),'dřív',{CES[i][1:3]:v for i,v in list(VS.items())[-1:]})
    if co=='snimky':
        for i in idx: ram(i).save(f'{out}_{i}.png')
    else:
        ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-c:v','libx264','-preset','medium','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',out],stdin=subprocess.PIPE)
        with G.Pool(4) as p:
            for f in p.imap(_r,idx,chunksize=4): ff.stdin.write(f)
        ff.stdin.close(); print('ffmpeg',ff.wait())
