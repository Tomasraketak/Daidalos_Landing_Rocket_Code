import re,sys,numpy as np
# plocha skutečně nanesená v každé vrstvě uvnitř r<49 (nosná plocha přepážky proti roztržení po vrstvách)
f,lh=sys.argv[1],float(sys.argv[2]);Z=0;x=y=0;e0=0;A={};ty='';cx=cy=None;P=[]
for l in open(f):
    if l.startswith(';TYPE:'):ty=l[6:].strip()
    elif l.startswith('G92'):e0=0.
    elif l.startswith('G1'):
        d=dict((a,float(b)) for a,b in re.findall(r'([XYZE])(-?\d*\.?\d+)',l));Z=d.get('Z',Z);nx,ny=d.get('X',x),d.get('Y',y)
        if 'E' in d:
            de=d['E']-e0;e0=d['E']
            if de>0 and ('X' in d or 'Y' in d) and not ty.startswith('Support') and not ty.startswith('Skirt'):P.append((Z,(x+nx)/2,(y+ny)/2,de*2.405/lh))
        x,y=nx,ny
P=np.array(P);c=[(P[:,1].min()+P[:,1].max())/2,(P[:,2].min()+P[:,2].max())/2];r=np.hypot(P[:,1]-c[0],P[:,2]-c[1]);yy=697.5-P[:,0]
o=[]
for z in np.unique(P[:,0]):
    m=(P[:,0]==z);q=697.5-z
    if 641<q<672:o.append((q,P[m&(r<48.8),3].sum()))
o=np.array(o);i=o[:,1].argmin();print(f,'stred',np.round(c,2),'nejmensi plocha %.0f mm2 v y=%.1f, prumerny tah pri 300 N %.2f MPa, unese pri 15 MPa %.0f N'%(o[i,1],o[i,0],300/o[i,1],15*o[i,1]),[(round(a),round(b)) for a,b in o[::10]])
