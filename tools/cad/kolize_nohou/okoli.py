from zaklad import *
import sys
K=np.load('kin_s.npy');co=sys.argv[1]
L={n:leg(n) for n in LEG}
T={n:man(tm(p)) for n,p in STR.items()}
be=lambda ph:max(np.interp(ph,K[:,0],K[:,1]),0) if ph<120 else 137.2+(ph-120)*.8
def noha(ph,b=None,lid=True):
    b=be(ph) if b is None else b
    r={n:tr(m,np.radians(ph),H) for n,m in L.items() if lid or 'lidar' not in n};r.update({n:tr(m,np.radians(b),S,0 if n=='pouzdro' else FREE) for n,m in T.items()});return r
G={}
def test(a,b,key,ph):
    p,q=a.bounding_box(),b.bounding_box()
    if any(p[i]-8>q[i+3] or q[i]-8>p[i+3] for i in range(3)):return
    v=(a^b).volume();g=-v if v>.05 else a.min_gap(b,8);k=G.get(key)
    if k is None or g<k[0]:G[key]=(round(g,2),float(ph))
angs=np.r_[0:120:6,118:127:2]
if co=='drzak':     # řezy a P1 podrobně, i za zaklapnutím
    P1=man(tm('04_trup_P1/k_vyrobe/trup_P1_v6.stl'));P1=[ry(P1,k).trim_by_plane([1,0,0],35) for k in range(4)]
    for n in 'AB':
        o=man(tm(N+'nepouzivat/drzak_vzpery_%s_v2.stl'%n)).translate(POS('držák '+n));print(n,[(y,round(o.rotate([90,0,0]).slice(y).area(),1),round(L['držák '+n].rotate([90,0,0]).slice(y).area(),1)) for y in(-48,-45,-44,-43,-42,-41,-40,-39,-37)],round(L['držák '+n].volume()/o.volume(),3))
    for k in range(4):
        for ph in np.r_[0:112:14,113:126:2.]:
            for n in('držák A','držák B','boční tyč A','boční tyč B','patka'):test(tr(L[n],np.radians(ph),H),P1[k],(n,'P1 noha %d'%k),ph)
elif co=='soused':  # sousední nohy v libovolných úhlech
    N0={ph:noha(ph) for ph in angs[::2]};N1={ph:{n:ry(m,1) for n,m in noha(ph).items()} for ph in angs[::2]}
    for a,x in N0.items():
        for b,y in N1.items():
            for n,m in x.items():
                for o,w in y.items():test(m,w,(n,'soused '+o),a*1000+b)
elif co=='lidar':
    B={n:ry(man(tm(p)),3).trim_by_plane([1,0,0],5) for n,p in (('P1','04_trup_P1/k_vyrobe/trup_P1_v6.stl'),('P2','06_trup_P2_ariadna/k_vyrobe/trup_P2_v5.stl'),('spicka','01_spicka/k_vyrobe/dolni_spicka_v2_drazky25.stl'))}
    for ph in angs:
        x=noha(ph)
        for n in('lidar','držák lidaru'):
            for o,b in B.items():test(x[n],b,(n,o),ph)
            for o,b in x.items():
                if 'lidar' not in o:test(x[n],b,(n,o),ph)
elif co=='gumicka': # gumička Ø3 mezi čepem závěsu a háčkem pouzdra
    PT=np.array([52.4,-45.]);PC=np.array([82.4,145.5])
    for ph in angs:
        for b in(be(ph),max(be(ph)-4,0)):
            ca,sa=np.cos(np.radians(b)),np.sin(np.radians(b));q=S+np.array([[ca,sa],[-sa,ca]])@(PC-S);v=q-PT;l=np.linalg.norm(v);u=v/l
            g=mf.Manifold.cylinder(l-14,1.5,1.5,24);R=np.array([[0,u[1],u[0]],[0,-u[0],u[1]],[1,0,0]]).astype(float)
            g=g.transform(np.c_[R,[*(PT+7*u),0]])
            for n,m in noha(ph,b).items():test(g,m,('gumička',n),ph)
elif co=='motor':  # motor s tryskou, klapkami a sponou vychýlený do +-5 st, dolní špička, trupy
    F=['03_tvc_a_motor_pristani/k_vyrobe/motor_pristani_tryska.stl','02_klapky/k_vyrobe/pripojeni_k_motoru_1.stl','02_klapky/k_vyrobe/pripojeni_k_motoru_2.stl','02_klapky/dalsi_kusy/klapka_A_v6_v_sestave.stl','02_klapky/dalsi_kusy/klapka_B_v6_v_sestave.stl','02_klapky/nakoupene/servo_klapek.stl','02_klapky/k_vyrobe/servo_paka_v3_12mm.stl']
    mot=[man(tm(f)) for f in F];cil=[]
    for i in(-5,0,5):
        for j in(-5,0,5):
            for f,m in zip(F,mot):cil.append((f.split('/')[-1],m.rotate([i,45,0]).rotate([0,-45,0]).rotate([0,45,j]).rotate([0,-45,0])))
    for ph in angs[::2]:
        x=noha(ph,lid=False)
        for n in('držák A','držák B','boční tyč A','boční tyč B','patka'):
            for f,m in cil:
                for k in range(4):test(x[n],ry(m,k),(n,f),ph)
for k,g in sorted(G.items(),key=lambda q:q[1])[:16]:print(k,g)
print(len(G),'dvojic do 8 mm')
