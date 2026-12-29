"""Zadní aerokryt v3: dutá skořepina se zaobleným začátkem místo plného kužele. Sedí na trup_kridelek_v11 beze změny trupu.
Osa rakety +Y, konec trupu y = 887,5. Použití: python aerokryt_v3.py délka poloměr_konce úhel_začátku výstup.step"""
import sys,numpy as np,cadquery as cq
V=cq.Vector;O=V(0,0,0);Y=V(0,1,0)
Y0=887.5;R=50.8;RI=23.2             # konec trupu, poloměr trupu, poloměr otvoru na motor
def rot(s,a):return s.rotate(O,Y,a)
def rev(w):return w.close().revolve(360,(0,0,0),(0,1,0)).val()
def kryt(L=41,Re=28,a0=8,t=1.3,tt=1.3,zeb=1.3):
    A=np.tan(np.radians(a0))*L;B=R-Re-A                                    # začíná pod úhlem a0, dál parabola
    f=lambda s:R-A*s-B*s*s;d=lambda s:-(A+2*B*s)/L
    ven=[(f(s),Y0+L*s) for s in np.linspace(0,1,15)];ye=Y0+L
    def vni(s):k=np.hypot(1,d(s));return f(s)-t/k,Y0+L*s+t*d(s)/k          # vnitřní plocha, kolmo t
    from scipy.optimize import brentq
    sk=brentq(lambda s:min(vni(s)[0]-(RI+tt+1.2),ye-1.3-vni(s)[1]),.3,1)      # konec dutiny: 1,2 mm od trubky nebo dno 1,3 mm
    vn=[vni(s) for s in np.linspace(3/L,sk,15)]                      # začíná 3 mm za trupem, tam je přechod do lemu
    W=lambda:cq.Workplane('XY')
    # jeden rotační profil: lem + plášť + trubka kolem motoru + objímka zadního kroužku trupu
    p=W().moveTo(24.7,881.5).lineTo(26.0,881.5).lineTo(26.0,Y0+1.5).lineTo(RI+tt,Y0+3).lineTo(RI+tt,vn[-1][1]).lineTo(*vn[-1])
    p=p.spline(vn[-2::-1],includeCurrent=True).lineTo(47.9,Y0+1.2).lineTo(47.9,881.5)
    p=rev(p.lineTo(48.9,881.5).lineTo(49.4,882).lineTo(49.4,Y0).lineTo(R,Y0).spline(ven[1:],includeCurrent=True).lineTo(RI,ye).lineTo(RI,Y0).lineTo(24.7,Y0))
    # obal pro oříznutí žeber: o 0,3 mm uvnitř povrchu, aby se plochy nepřekrývaly
    e=.3;ob=rev(W().moveTo(24.7+e,881.5).lineTo(48.9,881.5).lineTo(48.9,Y0).lineTo(R-e-.4,Y0).spline([(a-e-.4,b) for a,b in ven[1:]],includeCurrent=True).lineTo(RI+e,ye-2).lineTo(RI+e,Y0+.4).lineTo(24.7+e,Y0+.4))
    for i in range(4):
        z=cq.Solid.makeBox(28,L+10,zeb,V(23.3,881.5,-zeb/2))
        n=cq.Workplane('ZY',origin=(41.4,0,0)).polyline([(-4.2,881.5),(4.2,881.5),(4.2,888.5),(zeb/2,893.5),(-zeb/2,893.5),(-4.2,888.5)]).close().extrude(-9).val()
        p=p.fuse(rot(z.fuse(n).clean().intersect(ob),45+90*i))             # žebro s nálitkem na vložku M3
    for i in range(4):
        s=cq.Solid.makeBox(28,7,2.3,V(23,880.5,-1.15))                     # drážky na ramena kroužku trupu
        g=cq.Workplane('YZ',origin=(23,0,0)).polyline([(881.4,-1.9),(882.2,-1.1),(882.2,1.1),(881.4,1.9)]).close().extrude(28).val()
        p=p.cut(rot(s,90*i),rot(g,90*i),rot(cq.Solid.makeCylinder(2.0,8,V(42.9,884.5,0),V(1,0,0)),45+90*i))
    return p.clean()
if __name__=='__main__':
    L,Re,a0,out=*map(float,sys.argv[1:4]),sys.argv[4]
    p=kryt(L,Re,a0);print(L,Re,'těles',len(p.Solids()),p.isValid(),'V',round(p.Volume()),'plné',round(p.Volume()*1.24e-3,1),'g')
    q=cq.Workplane(obj=p.Solids()[0]);cq.exporters.export(q,out);cq.exporters.export(q,out.replace('.step','.stl'),tolerance=.02,angularTolerance=.05)
