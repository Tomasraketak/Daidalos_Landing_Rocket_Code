"""MKP pouzdra v5 při 254 N, ve složce s STEPem: python3 mkp5.py 0 obe|jedna (zatížené oba rohy zubu, nebo jeden)"""
import gmsh,sys,numpy as np,subprocess,os,math
F=254.;N=float(sys.argv[1]);E=1800;STR=sys.argv[2];tag='f5'+STR
gmsh.initialize();gmsh.option.setNumber("General.Terminal",0);gmsh.option.setString("Geometry.OCCTargetUnit","MM")
gmsh.model.occ.importShapes('./pouzdro_pruziny_v5.step');gmsh.model.occ.rotate(gmsh.model.occ.getEntities(3),0,0,0,0,1,0,math.pi/4);gmsh.model.occ.synchronize();f=gmsh.model.mesh.field
f.add('Box',1)
for k,v in dict(VIn=.9,VOut=2.6,XMin=66,XMax=76.5,YMin=190,YMax=234,ZMin=-10,ZMax=10,Thickness=6).items():f.setNumber(1,k,v)
f.setAsBackgroundMesh(1)
for k,v in {"Mesh.MeshSizeExtendFromBoundary":0,"Mesh.MeshSizeFromPoints":0,"Mesh.MeshSizeFromCurvature":0,"Mesh.ElementOrder":2,"Mesh.SecondOrderLinear":1,"General.NumThreads":2,"Mesh.Algorithm3D":10}.items():gmsh.option.setNumber(k,v)
gmsh.model.mesh.generate(3);t,x,_=gmsh.model.mesh.getNodes();X=np.array(x).reshape(-1,3);ix={int(n):i for i,n in enumerate(t)}
_,en=gmsh.model.mesh.getElementsByType(11);en=np.array([ix[int(n)] for n in en]).reshape(-1,10)[:,[0,1,2,3,4,5,6,7,9,8]];us=np.unique(en);mp=-np.ones(len(X),int);mp[us]=np.arange(len(us))
_,tn=gmsh.model.mesh.getElementsByType(9);T=mp[np.array([ix[int(n)] for n in tn])].reshape(-1,6);en=mp[en];X=X[us];r,y,w=X.T
P=X[T[:,:3]];C=P.mean(1);n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]);A=np.linalg.norm(n,axis=1)/2;n/=2*A[:,None]
bot=(np.abs(P[:,:,1]-110)<.05).all(1);B=np.zeros(len(X),bool);B[T[bot].ravel()]=1
def ld(m,q):
    L=np.zeros(len(X))
    for e in np.where(m)[0]:L[T[e,3:]]+=A[e]/3
    return L/L.sum()*q,A[m].sum()
N=max(N,1e-6);ce=(C[:,1]>195.8)&(C[:,1]<196.8)&(C[:,0]<68.7)&(n[:,1]<-.9);tp=(np.abs(C[:,0]-66.25)<.02)&(C[:,1]>195.9)&(C[:,1]<198.6)&(np.abs(C[:,2])<7.3)
ce&=(C[:,2]>0) if STR=='jedna' else True;l1,a1=ld(ce,F);l0,a0=ld(tp,N);G=(np.abs(r-53.55)<.05)&(np.abs(w)<7)&(y>120);M=B&(np.abs(w)<1)
ns=lambda k,m:f"*NSET,NSET={k}\n"+"\n".join(str(i+1) for i in np.where(m)[0])+"\n"
with open(tag+'.inp','w') as o:
    o.write("*NODE,NSET=ALLN\n"+"".join(f"{i+1},{a:.5f},{b:.5f},{d:.5f}\n" for i,(a,b,d) in enumerate(X))+"*ELEMENT,TYPE=C3D10,ELSET=EA\n"+"".join(f"{k+1},"+",".join(str(q+1) for q in e)+"\n" for k,e in enumerate(en)))
    # píst vede zdola: pouzdro opřené o píst na dně vedení jen v okolí y 150..220 (posuv 0 v r)
    o.write(ns('BOT',B)+ns('G',G&((np.abs(y-150)<2)|(np.abs(y-215)<2)))+ns('MID',M)+ns('TIP',l0>0)+f"*MATERIAL,NAME=M\n*ELASTIC\n{E},0.38\n*SOLID SECTION,ELSET=EA,MATERIAL=M\n*BOUNDARY\nBOT,2,2\nG,1,1\nTIP,1,1\nMID,3,3\n*STEP\n*STATIC\n1.,1.\n*CLOAD\n"+"".join(f"{i+1},2,{l1[i]:.7f}\n" for i in np.where(l1)[0])+"".join(f"{i+1},1,{l0[i]:.7f}\n" for i in np.where(l0)[0])+"*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")
subprocess.run(['ccx',tag],stdout=open(tag+'.log','w'),env={**os.environ,'OMP_NUM_THREADS':'2'})
D={};c=None
for l in open(tag+'.frd'):
    if l.startswith(' -4'):
        c=l[5:11].strip()
        if c in('DISP','STRESS'):D[c]=np.zeros((len(X),3 if c=='DISP' else 6))
    elif l.startswith(' -3'):c=None
    elif l.startswith(' -1') and c in D:q=D[c].shape[1];D[c][int(l[3:13])-1]=[float(l[13+12*k:25+12*k]) for k in range(q)]
U,S=D['DISP'],D['STRESS'];m=np.zeros((len(X),3,3))
for k,(a,b) in enumerate(((0,0),(1,1),(2,2),(0,1),(1,2),(0,2))):m[:,a,b]=m[:,b,a]=S[:,k]
p=np.linalg.eigvalsh(m);vm=np.sqrt(((p[:,0]-p[:,1])**2+(p[:,1]-p[:,2])**2+(p[:,2]-p[:,0])**2)/2)
print('dno',N,'plocha zubu %.1f'%a1,'uzlů',len(X),'zub: ven %.2f mm, podél %.2f mm'%((l1*U[:,0]).sum()/F,(l1*U[:,1]).sum()/F))
for nm,q in(('zub',(y<199)&(r<69.5)&(np.abs(w)<7.4)&(y>195.5)&(r>66.4)),('rameno',(y>199)&(y<225)&(r>69)&(np.abs(w)<7.4)),('koren',(y>225)&(r>69)),('boky',(y>195)&(np.abs(w)>7.5)&(y<226)),('telo',(y<195)&(y>112)),('ucho',y<109)):
    j=np.where(q)[0];i=j[vm[j].argmax()];ne=np.linalg.norm(X-X[i],axis=1)<.75;print('  %-7s vM max %.1f, prumer v 0,75 mm %.1f, tah S1 %.1f, mezi vrstvami Szz %.1f'%(nm,vm[i],vm[ne].mean(),p[j,2].max(),S[j,2].max()),X[i].round(1))
