"""Zatížení západky: 2D rovinná napjatost, velké posuvy, explicitní řešení (snese i vyskočení). Píst tuhý, kontakt s třením.
Tisk: zaoblení rohů R, posun obrysu d (+ = víc plastu), vůle pístu v pouzdře, nedosednutí zubu."""
import numpy as np, gmsh, numba as nb
from shapely.geometry import Polygon, box, Point
from shapely.ops import unary_union
def tisk(p,R,d):   # tryska neumí ostrý roh: vnější i vnitřní rohy se zaoblí, obrys se posune o d
    q=p.buffer(-R,quad_segs=8).buffer(R+d,quad_segs=8); q=q.buffer(.1,quad_segs=4).buffer(-.1,quad_segs=4); return max(q.geoms,key=lambda a:a.area) if q.geom_type=='MultiPolygon' else q
t10=np.tan(np.radians(10))
def pist(v):
    top=[(120,60),(120,68.65)]
    for f in [150.95+7.5*i for i in range(7)]+[202.45]:
        if v==1: x=f+.35; top+=[(x,68.65),(x,66.65),(x+2.4,66.65),(x+5.26,68.65)]
        elif v==5: top+=[(f-.68,68.65),(f+.22,67.9),(f,66.65),(f+2.75,66.65),(f+5.61 if f<202 else f+4.63,68.65)]
        elif v==6: top+=[(f+.35,68.65),(f,66.65),(f+2.75,66.65),(f+5.61 if f<202 else f+4.63,68.65)]
    return Polygon(top+[(222.5,68.65),(222.5,60)])
def zapadka(v):
    if v==1: return Polygon([(148,68.85),(203,68.85),(203,66.85),(205,66.85),(207,68.85),(210,68.85),(210,76),(201,76),(198,74.3),(148,74.3)]),('x<',152),10
    if v==3:
        a=Polygon([(152,69.05),(202,69.05),(202.8,68.3),(202.83,67.96),(202.64,66.85),(205,66.85),(207.2,68.9),(210,68.9),(210,76),(152,76)]);return a,('x<',157.5),10
    # v4: rameno otočené, kořen u ústí, v tlaku
    import json;g=json.load(open('v4.json'));return Polygon(g['p']),('x>',g['kor']),g['w']
def mesh(p,cx,h):
    gmsh.initialize();gmsh.option.setNumber('General.Terminal',0);o=gmsh.model.geo
    c=list(p.simplify(.01).exterior.coords)[:-1];k=[c[0]]
    for q in c[1:]:
        if np.hypot(q[0]-k[-1][0],q[1]-k[-1][1])>.06:k.append(q)
    P=[o.addPoint(x,y,0) for x,y in k];l=[o.addLine(P[i],P[(i+1)%len(P)]) for i in range(len(P))];o.addPlaneSurface([o.addCurveLoop(l)]);o.synchronize()
    f=gmsh.model.mesh.field;f.add('Box',1)
    for a,b in dict(VIn=h,VOut=.8,XMin=cx-1,XMax=cx+5,YMin=60,YMax=69,Thickness=3).items():f.setNumber(1,a,b)
    f.setAsBackgroundMesh(1)
    for a in('ExtendFromBoundary','FromPoints','FromCurvature'):gmsh.option.setNumber('Mesh.MeshSize'+a,0)
    gmsh.model.mesh.generate(2);t,x,_=gmsh.model.mesh.getNodes();_,e=gmsh.model.mesh.getElementsByType(2);gmsh.finalize()
    m={int(a):i for i,a in enumerate(t)};X=np.array(x).reshape(-1,3)[:,:2];T=np.array([m[int(a)] for a in e]).reshape(-1,3)
    u=np.unique(T);r=-np.ones(len(X),int);r[u]=np.arange(len(u));X=X[u];T=r[T]
    A=np.cross(np.c_[X[T[:,1]]-X[T[:,0]],0*T[:,0]],np.c_[X[T[:,2]]-X[T[:,0]],0*T[:,0]])[:,2];T[A<0]=T[A<0][:,::-1];return X,T
@nb.njit(cache=True,fastmath=True)
def run(X,T,Q,Bi,w,lam,mu,m,fix,S,poly,fr,F,ns,kp,dt,M,ma,cp,xs0,dr,pry,Fpry,every):
    n=len(X);x=X.copy();v=np.zeros((n,2));f=np.zeros((n,2));px=xs0;pv=0.;out=np.zeros((ns//every+1,6));io=0;sm=0.;k=0;nx,ny=poly.shape[0],0
    A=np.zeros((len(S),2));lt=np.zeros(len(S))
    for s in range(ns):
        f[:]=0
        for e in range(len(T)):
            a,b,c=T[e];d11=x[b,0]-x[a,0];d21=x[b,1]-x[a,1];d12=x[c,0]-x[a,0];d22=x[c,1]-x[a,1]
            B=Bi[e];g11=d11*B[0]+d12*B[2];g12=d11*B[1]+d12*B[3];g21=d21*B[0]+d22*B[2];g22=d21*B[1]+d22*B[3]
            E1=.5*(g11*g11+g21*g21-1);E2=.5*(g12*g12+g22*g22-1);E3=.5*(g11*g12+g21*g22);tr=lam*(E1+E2)
            s1=tr+2*mu*E1;s2=tr+2*mu*E2;s3=2*mu*E3
            p11=g11*s1+g12*s3;p12=g11*s3+g12*s2;p21=g21*s1+g22*s3;p22=g21*s3+g22*s2;V=Q[e]*w
            h1x=(p11*B[0]+p12*B[1])*V;h1y=(p21*B[0]+p22*B[1])*V;h2x=(p11*B[2]+p12*B[3])*V;h2y=(p21*B[2]+p22*B[3])*V
            f[b,0]-=h1x;f[b,1]-=h1y;f[c,0]-=h2x;f[c,1]-=h2y;f[a,0]+=h1x+h2x;f[a,1]+=h1y+h2y
        Fx=0.;Fy=0.;lift=-9.
        for q in range(len(S)):
            i=S[q];X0=x[i,0]-px;Y0=x[i,1]-dr
            if Y0>70 : lt[q]=0;continue
            ins=False;best=1e9;bx=0.;by=0.;j=nx-1
            for h in range(nx):
                ax,ay=poly[j,0],poly[j,1];ex,ey=poly[h,0],poly[h,1]
                if (ey>Y0)!=(ay>Y0) and X0<(ax-ex)*(Y0-ey)/(ay-ey)+ex:ins=not ins
                if min(ax,ex)-1.2<X0<max(ax,ex)+1.2:
                    ux,uy=ex-ax,ey-ay;l=ux*ux+uy*uy;z=((X0-ax)*ux+(Y0-ay)*uy)/l if l>0 else 0.;z=min(1.,max(0.,z));gx=X0-ax-z*ux;gy=Y0-ay-z*uy;D=gx*gx+gy*gy
                    if D<best:best=D;bx=gx;by=gy
                j=h
            if ins and best<1.:
                D=best**.5+1e-12;nxx=-bx/D;nyy=-by/D;N=kp*D
                tx,ty=-nyy,nxx;vr=(v[i,0]-pv)*tx+v[i,1]*ty;lt[q]-=kp*vr*dt
                lim=fr*N
                if lt[q]>lim:lt[q]=lim
                elif lt[q]<-lim:lt[q]=-lim
                cx=N*nxx+lt[q]*tx;cy=N*nyy+lt[q]*ty;f[i,0]+=cx;f[i,1]+=cy;Fx-=cx;Fy-=cy
            else:lt[q]=0
        prog=s/ns
        if F>0:Fa=F*min(1.,prog/.85)
        else:Fa=-F
        fp=Fpry*max(0.,(prog-.35)/.6) if Fpry>0 else 0.
        if fp>0:f[pry,1]+=fp
        for i in range(n):
            if fix[i]:continue
            for d in range(2):v[i,d]=(v[i,d]*(1-ma*dt)+f[i,d]/m[i]*dt);x[i,d]+=v[i,d]*dt
        pv=pv*(1-cp*dt)+(Fa+Fx)/M*dt;px+=pv*dt
        if s%every==0:
            out[io,0]=Fa;out[io,1]=px;out[io,2]=x[pry,1]-X[pry,1];out[io,3]=Fx;out[io,4]=Fy;out[io,5]=fp;io+=1
            if px-xs0>3.2:break
    return out[:io],x
def sim(v,pv,R=.3,d=0.,vule=.4,fr=.2,F=400.,E=1800.,ned=0.,ns=90000,h=.3,shift=0,pry=None,Fpry=0.,sir=0.):
    z,k,w=zapadka(v);z=tisk(z,R,d);p=tisk(pist(pv),R,d)
    tip={1:203,3:202.64,4:196.14}[v];X,T=mesh(z,tip,h);nu=.38;mu=E/2/(1+nu);lam=E*nu/(1-nu*nu)
    D=np.stack([X[T[:,1]]-X[T[:,0]],X[T[:,2]]-X[T[:,0]]],2);Bi=np.linalg.inv(D).reshape(-1,4);Q=np.linalg.det(D)/2;y=X[T].mean(1)[:,1];Q0=Q
    if w>12:Q=Q*np.where(y<69.05,2*np.maximum(.6,7.3+sir-np.sqrt(np.maximum(0,7.75**2-(y-61.3)**2))),np.where(y>75.4,10,14.6))/w   # v5: skutečná šířka zubu (jen rohy)
    ed=np.linalg.norm(X[T]-X[np.roll(T,1,1)],axis=2);hm=(2*Q0/ed.max(1))
    rho=1.;c=np.sqrt(E/(1-nu*nu)/rho);dt=1.;ms=np.zeros(len(X))
    # hmotnosti elementů škálované, aby krok byl 1 pro všechny
    me=Q*w*rho*(c*dt/(.55*hm))**2
    for j in range(3):np.add.at(ms,T[:,j],me/3)
    en=np.sort(np.r_[T[:,[0,1]],T[:,[1,2]],T[:,[2,0]]],1);uq,ct=np.unique(en,axis=0,return_counts=True);S=np.unique(uq[ct==1]);S=S[(X[S,1]<69.4)]
    fix=X[:,0]<k[1] if k[0]=='x<' else X[:,0]>k[1]
    if pry is None:pry=np.argmin(np.hypot(X[:,0]-tip,X[:,1]-66.85))
    else:pry=np.argmin(np.hypot(X[:,0]-pry[0],X[:,1]-pry[1]))
    kp=600.;kp=min(kp,.15*ms[S].min());M=ms.sum()*.5;f0=202.45 if v!=4 else 195.95
    # výchozí poloha: píst odsunutý dozadu, aby byl v kontaktu až po rozjezdu; ned = zub nedosedl o ned
    o,x=run(X,T.astype(np.int64),Q,Bi,w,lam,mu,ms,fix,S.astype(np.int64),np.array(p.exterior.coords)[:-1],fr,F,ns,kp,dt,M,4e-4,2e-3,-(d>0)*2*d-.0,-vule+0.-ned,int(pry),Fpry,200)
    j=o[:,1]-o[0,1]>2.8;return (o[np.argmax(j),0] if j.any() else np.inf),o,x,T
