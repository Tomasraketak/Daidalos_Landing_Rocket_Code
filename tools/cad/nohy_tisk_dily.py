"""Pouzdro v3, píst v3 a držáky tyčí v2: díry s plochým stropem místo kulatého (bez podpěr uvnitř), držák s plochou patkou na podložku."""
import cadquery as cq,numpy as np,trimesh
N=__import__("sys").argv[1]+"/05_nohy/";S=cq.Solid;V=cq.Vector;q2=2**-.5
import os
L=lambda f:max(cq.importers.importStep(N+(('k_vyrobe/' if os.path.exists(N+'k_vyrobe/'+f+'.step') else 'nepouzivat/')+f+'.step')).val().Solids(),key=lambda q:q.Volume())
def rovina(up):   # místní x = CAD +Y, z = směr tisku nahoru
    return cq.Plane(origin=(0,0,0),xDir=(0,1,0),normal=up)
def fuse(s,k):
    for t in(None,1e-3,1e-2):
        r=s.fuse(k,tol=t) if t else s.fuse(k)
        if r.isValid() and len(r.Solids())==1:return r.Solids()[0]
    raise SystemExit('fuse')
def uloz(l,pl,n,v0):
    l=max(l.Solids(),key=lambda q:q.Volume());g=l.transformShape(pl.rG);a=cq.Assembly();a.add(g,name=n);a.export(n+'.step')
    for t in((.01,.08),(.02,.1),(.03,.15)):
        g.exportStl(n+'.stl',*t);m=trimesh.load(n+'.stl')
        if m.is_watertight:break
    l.exportStl(n+'_poloha_tisku.stl',*t);p=trimesh.load(n+'_poloha_tisku.stl');p.apply_translation(-p.bounds[0]);p.export(n+'_poloha_tisku.stl');b=l.BoundingBox()
    print(n,'platny',l.isValid(),'uzavreny',m.is_watertight,p.is_watertight,'teles',len(m.split()),'zmena %.2f g'%((l.Volume()-v0)*1.24e-3),'mistni pocatek',[round(x,2) for x in(b.xmin,b.ymin,b.zmin)])
def strop(x0,x1,cy,cz,r,h):   # kapka: tečny 45° z válce r, uříznutá ve výšce h nad osou
    a=r*q2;w=2*a-h;pts=[V(x0,cy-a,cz+a),V(x0,cy-w,cz+h),V(x0,cy+w,cz+h),V(x0,cy+a,cz+a)];return S.extrudeLinear(cq.Wire.makePolygon(pts+[V(x0,cy,cz)],close=True),[],V(x1-x0,0,0))
def valce(s,lo,hi):
    o=[]
    for f in s.Faces():
        if f.geomType()=='CYLINDER':
            c=f._geomAdaptor().Cylinder();d=c.Axis().Direction();p=c.Axis().Location()
            if lo<c.Radius()<hi and abs(d.X())>.98:b=f.BoundingBox();o.append((round(c.Radius(),2),round(p.Y(),3),round(p.Z(),3),round(b.xmin,2),round(b.xmax,2),round(d.X(),3),round(d.Z()/d.X(),3)))
    return o
if __name__=='__main__':
    pl=rovina((q2,0,-q2))
    s=L('pouzdro_pruziny_v2').transformShape(pl.fG);v=s.Volume();c=valce(s,7.5,8.2);print('pouzdro',c);r,cy,cz,x0,x1,_,_=max(c,key=lambda k:k[4]-k[3]);s=s.cut(strop(x0,x1,cy,cz,r,8.4));uloz(s,pl,'pouzdro_pruziny_v3',v)
    s=L('pist_v2').transformShape(pl.fG);v=s.Volume();c=valce(s,4.9,5.3);print('pist',c);r,cy,cz,x0,x1,_,_=[k for k in c if k[0]==5.08][0];s=s.cut(strop(x0,x1,cy,cz,r,5.75));uloz(s,pl,'pist_v3',v)
    for n,u in(('A',-1),('B',1)):
        pd=rovina((u*q2,0,-u*q2));s=L('drzak_vzpery_'+n+'_v1').transformShape(pd.fG);v=s.Volume();c=valce(s,4.9,5.1);b=s.BoundingBox();h=valce(s,3.,3.1);print('drzak',n,c,h,b.xmin,b.xmax,b.zmin,b.zmax)
        r,cy,cz,x0,x1,dx,tz=c[0];print([ (f.geomType(),round(f.Center().x,2),round(f.Center().z,2)) for f in s.Faces()])
        s.exportBrep('drz%s.brep'%n)
        zb=min(f.Center().z for f in s.Faces() if f.geomType()=='PLANE' and abs(f.normalAt().z)>.99);x=lambda q:q;e=b.xmax-.62
        s=fuse(s,S.makeBox(e-(-38.5),8,(-32.6-zb),V(-38.5,cy-4,zb)));p0=V(-43.33,cy,-32.751+(-43.33-0)*0) if 0 else None
        # osa díry na tyč: bod a směr z původního válce
        f=[f for f in L('drzak_vzpery_'+n+'_v1').transformShape(pd.fG).Faces() if f.geomType()=='CYLINDER' and abs(f._geomAdaptor().Cylinder().Radius()-3.05)<.02][0];k=f._geomAdaptor().Cylinder();P=k.Axis().Location();D=k.Axis().Direction();sg=1 if D.X()>0 else -1
        D=V(D.X()*sg,D.Y()*sg,D.Z()*sg);P=V(P.X(),P.Y(),P.Z());bb=f.BoundingBox();t0=(bb.xmin+3.05*abs(D.z)-P.x)/D.x
        s=s.cut(S.makeCylinder(3.05,60,P+D*t0,D));uloz(s,pd,'drzak_vzpery_%s_v2'%n,v)
