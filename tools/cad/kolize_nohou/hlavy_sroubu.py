from zaklad import *
K=np.load('kin_s.npy')
L={n:leg(n) for n in LEG};T={n:man(tm(p)) for n,p in STR.items()}
def hl(y,a,R=3.8,h=2.2,r0=50.8):  # půlkulatá hlava M4 ISO 7380 Ø7,6 x 2,2 v soustavě nohy; a = úhel od osy nohy
    m=mf.Manifold.cylinder(h,R,R,32).rotate([0,90,0]).translate([r0,y,0]);return m.rotate([0,a,0])
# úhly nohou 45,135,-135,-45; šrouby 38+60k. Kladný místní z = směr k většímu úhlu
for noha in(45,135,-135,-45):
    for y in(144,327,510):
        for s in range(-142,180,60):
            d=(s-noha+180)%360-180
            if abs(d)>40:continue
            h=hl(y,-d)      # rotace kolem +y o -d posune x k +z
            zc=h.bounding_box();o=[]
            for ph in(0,2,5,10):
                b=max(np.interp(ph,K[:,0],K[:,1]),0)
                for n,m in {**{n:tr(m,np.radians(ph),H) for n,m in L.items() if noha==-45 or 'lidar' not in n},**{n:tr(m,np.radians(b),S,0 if n=='pouzdro' else FREE) for n,m in T.items()}}.items():
                    v=(m^h).volume()
                    if v>.05:o.append((ph,n,round(v,1)))
                    elif ph==0 and m.min_gap(h,3)<3:o.append((n,'mezera %.2f'%m.min_gap(h,3)))
            if o:print('noha',noha,'šroub y',y,'úhel',d,'z %.1f..%.1f'%(zc[2],zc[5]),o)
p=T['pouzdro'];
for y in(130,137,144,150):
    s=p.rotate([90,0,0]).slice(y);print('pouzdro y',y,[(np.array(c).min(0).round(1).tolist(),np.array(c).max(0).round(1).tolist()) for c in s.to_polygons()])
