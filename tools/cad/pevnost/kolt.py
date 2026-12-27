"""Krytky a hlavy šroubů na táhlech: kolize v celém rozsahu. TVC Y = rám kolem X přes počátek, TVC X = držák kolem Z."""
import trimesh,numpy as np
from trimesh.creation import cylinder
C='/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/';B=trimesh.boolean;K=C+'03_tvc_a_motor_pristani/'
L=lambda f:trimesh.load(f)
rot=lambda a,ax,p=(0,0,0):trimesh.transformations.rotation_matrix(np.radians(a),ax,p)
def cap(p,d):m=cylinder(5.3,1.9);m.apply_transform(trimesh.geometry.align_vectors([0,0,1],d));m.apply_translation(np.array(p)+np.array(d)*.95);return m
P1=L(C+'04_trup_P1/k_vyrobe/trup_P1_v5.stl');sY=L(K+'nakoupene/servo_Y.stl');sX=L(K+'nakoupene/servo_X.stl');ram=L('tvc_ram_osy_Y_v3.stl');dr=L('tvc_drzak_motoru_v2.stl');pX=L('servo_X_paka_v3.stl');pY=L('servo_Y_paka_v2.stl');tY=L(K+'k_vyrobe/servo_Y_tahlo.stl');tX=L(K+'k_vyrobe/servo_X_tahlo.stl')
P2=L(C+'05_trup_P2/k_vyrobe/trup_P2_v5.stl') if __import__('os').path.exists(C+'05_trup_P2/k_vyrobe/trup_P2_v5.stl') else L(__import__('glob').glob(C+'*/k_vyrobe/trup_P2_v5.stl')[0])
R5=rot(5,[1,0,0]);inv=rot(5,[1,0,0])   # servo X a páka se v CADu narovnávají o 5° kolem X
cY=cap((36.4,-26,0),(1,0,0));cYs=cap((23.1,-26,34.9),(1,0,0));cX=cap((0,95,32.3),(0,0,1));cXs=cap((14,95,32.3),(0,0,1))
v=lambda a,b:round(float(B.intersection([a,b],engine='manifold').volume),2)
for m in(pX,sX):
    pass

s=[q.apply_transform(rot(-5,[1,0,0])) for q in(pX,sX)]
print('klid: krytka tahla X u drzaku x paka X',v(cX,pX),'servo X',v(cX,sX),'| krytka u paky x drzak',v(cXs,dr),'| krytka x krytka vzdal. 14 mm')
for a in(-6,-3,0,3,4.6):
    r=rot(a,[1,0,0]);M=lambda m:m.copy().apply_transform(r)
    print('Y',a,'krytka ram x P1',v(M(cY),P1),'servo Y',v(M(cY),sY),'| X krytky x P1',v(M(cX),P1),v(M(cXs),P1),'x P2',v(M(cX),P2),v(M(cXs),P2),'| nejvetsi r krytek X',np.hypot(*M(cXs).vertices[:,[0,2]].T).max().round(1),'ram x P1',v(M(ram),P1))
# servo Y: čtyřkloub rám - táhlo - páka
print('krytka paky Y x P1',v(cYs,P1),'servo Y',v(cYs,sY),'ram',v(cYs,ram),'drzak',v(cYs,dr))
for a in(-8,-4,4,8):
    r=rot(a,[0,0,1]);d=dr.copy().apply_transform(r);c=cX.copy().apply_transform(r);print('X',a,'krytka x paka X',v(c,pX),'servo',v(c,sX),'ram x krytka',v(c,ram),'ram x drzak',v(d,ram))
print('krytky x tahla: Y ram',v(cY,tY),'Y paka',v(cYs,tY),'X',v(cX,tX),v(cXs,tX))
i=B.intersection([cYs,tY],engine='manifold');print(i.bounds if len(i.faces) else '')
print('paka Y',pY.bounds.round(1).tolist())
for a in(-30,-15,15,30):
    h=[0,pY.bounds[1][1]-6 if abs(pY.bounds[1][1]+26)>abs(pY.bounds[0][1]+26) else pY.bounds[0][1]+6,34.9];c=cYs.copy().apply_transform(rot(a,[1,0,0],h))
    print('paka Y',a,h,'x P1',v(c,P1),'servo Y',v(c,sY),'ram',[v(c,ram.copy().apply_transform(rot(b,[1,0,0]))) for b in(-5.9,0,4.6)],'drzak',v(c,dr))
from trimesh.proximity import closest_point
for b in(-5.9,4.6):
    r=rot(b,[1,0,0])
    for n,c in(('ram Y',cY),('X drzak',cX),('X paka',cXs)):
        q=c.copy().apply_transform(r);w=min(closest_point(m,q.vertices)[1].min() for m in(P1,P2) if True);print(b,n,'mezera k trupu %.1f'%w)
