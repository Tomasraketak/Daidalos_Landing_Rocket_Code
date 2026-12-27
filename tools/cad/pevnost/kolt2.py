exec(open('kolt.py').read().split("print('klid")[0].replace("k_vyrobe/servo_Y_tahlo.stl","../../../../../../w/pev/servo_Y_tahlo_v2.stl") if 0 else open('kolt.py').read().split("print('klid")[0])
tY=L('servo_Y_tahlo_v2.stl');h=[0,-41.1,34.9]
print('krytka paky x tahlo',v(cYs,tY),'krytka ram x tahlo',v(cY,tY))
# táhlo se vůči páce natočí; krytka sama je kulatá, stačí klid. Skutečný pohyb páky −8,1 až +10,4°
for a,b in((-8.1,4.6),(-4,2.3),(5,-2.9),(10.4,-5.9)):
    r=rot(a,[1,0,0],h);c=cYs.copy().apply_transform(r);p=pY.copy().apply_transform(r);print(a,'krytka x P1',v(c,P1),'paka x P1',v(p,P1),'krytka x ram',v(c,ram.copy().apply_transform(rot(b,[1,0,0]))),'krytka x servo',v(c,sY))
o=L(K+'k_vyrobe/servo_Y_paka.stl');print('puvodni paka x P1 v klidu',v(o,P1),'nova',v(pY,P1))
