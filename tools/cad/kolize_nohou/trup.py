import sys;from zaklad import *
k=int(sys.argv[1]);K=np.load('kin_s.npy')
B={'P1':'04_trup_P1/k_vyrobe/trup_P1_v5.stl','P2':'06_trup_P2_ariadna/k_vyrobe/trup_P2_v6.stl','P3':'07_trup_P3_uwb/k_vyrobe/trup_P3_v5.stl','P4':'08_trup_P4_a_motor_start/k_vyrobe/trup_P4_v8.stl','dolni spicka':'01_spicka/k_vyrobe/dolni_spicka_v2_drazky25.stl','horni spicka':'01_spicka/k_vyrobe/horni_spicka_v3.stl','dvirka Ariadna':'06_trup_P2_ariadna/k_vyrobe/dvirka_ariadna_v5.stl','rbf pin':'06_trup_P2_ariadna/k_vyrobe/rbf_pin.stl','rbf kryt':'06_trup_P2_ariadna/k_vyrobe/rbf_kryt.stl','odj pin':N+'k_vyrobe/odjisteni_pin.stl','klapka A':'02_klapky/dalsi_kusy/klapka_A_v6_v_sestave.stl','klapka B':'02_klapky/dalsi_kusy/klapka_B_v6_v_sestave.stl','servo klapek':'02_klapky/nakoupene/servo_klapek.stl','pripojeni':'02_klapky/k_vyrobe/pripojeni_k_motoru_1.stl','usb1':'06_trup_P2_ariadna/k_vyrobe/dvirka_usb_c_1.stl'}
sek=mf.Manifold.cube([120,1000,150]).translate([28,-300,-75])
def otoc(m): return ry(m,k)^sek
B={n:otoc(man(tm(p))) for n,p in B.items()};B={n:m for n,m in B.items() if not m.is_empty()}
L={n:leg(n) for n,p in LEG.items() if 'lidar' not in n};pass;T={n:man(tm(p)) for n,p in STR.items()}
print('noha',k,'spodek tělesa',{n:(m.status().name,[round(x,1) for x in m.bounding_box()]) for n,m in B.items()} if k==0 else '',flush=True)
hit={};gap={}
def bb(a,b,e): 
    p,q=a.bounding_box(),b.bounding_box();return all(p[i]-e<q[i+3] and q[i]-e<p[i+3] for i in range(3))
def test(n,m,o,b,ph):
    if not bb(m,b,6):return
    v=(m^b).volume();key=(n,o)
    if v>.05: hit.setdefault(key,[]).append((float(ph),round(v,2)))
    else:
        g=m.min_gap(b,6);gap[key]=min(gap.get(key,(9,0)),(round(g,2),float(ph)))
for ph in np.r_[0:6:1,6:102:6,102:126:2]:
    be=np.interp(ph,K[:,0],K[:,1]) if ph<116.5 else 135.5+(ph-116.5)*.8
    be=max(be,0)
    LL={n:tr(m,np.radians(ph),H) for n,m in L.items()}
    TT={n:tr(m,np.radians(be),S,0 if n=='pouzdro' else FREE) for n,m in T.items()}
    for n,m in {**LL,**TT}.items():
        for o,b in B.items(): test(n,m,o,b,ph)
    if k==0:
        for n,m in LL.items():
            for o,b in TT.items(): test(n,m,o,b,ph)
        if 'lidar' in LL:
            for o in('boční tyč A','boční tyč B'):test('lidar',LL['lidar'],o,LL[o],ph)
for a,r in hit.items():print('DOTYK',a,r if len(r)<12 else r[:4]+['...']+[max(r,key=lambda q:q[1])]+['...']+r[-3:])
for a,r in sorted(gap.items(),key=lambda q:q[1]):print('mezera',a,r)
