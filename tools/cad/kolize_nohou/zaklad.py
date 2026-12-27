"""Vyklápění nohou, kolize. Pořadí: kinematika.py, trup.py 0..3, okoli.py drzak|soused|gumicka|lidar|motor, hlavy_sroubu.py.
 díly nohy v místní soustavě (x radiálně, y osa rakety, z tečně), Manifold."""
import numpy as np,trimesh,manifold3d as mf,glob
import os
C=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../CAD/Daidalos_V2/');c=.5**.5
M=np.eye(4);M[:3,:3]=[[c,0,c],[0,1,0],[-c,0,c]]
H=np.array([47.19,-48.]);S=np.array([58.,97.]);FREE=37.5
def man(m): return mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
def tm(p):
    m=trimesh.load(glob.glob(C+p)[0]);m.apply_transform(M);return m
def tr(m,ang,o,sh=0):
    ca,sa=np.cos(ang),np.sin(ang);a=np.array([[ca,sa,0],[-sa,ca,0],[0,0,1]]);o3=np.array([o[0],o[1],0]);t=o3-a@o3+a@np.array([0,sh,0]);return m.transform(np.c_[a,t])
def ry(m,k):  # otočení o k*90° kolem osy rakety
    a=np.radians(90*k);return m.transform(np.array([[np.cos(a),0,np.sin(a),0],[0,1,0,0],[-np.sin(a),0,np.cos(a),0]]))
N='05_nohy/'
LEG={'držák A':N+'k_vyrobe/drzak_vzpery_A_v5.stl','držák B':N+'k_vyrobe/drzak_vzpery_B_v5.stl','boční tyč A':N+'nakoupene/tyc_vzpera_A_karbon.stl','boční tyč B':N+'nakoupene/tyc_vzpera_B_karbon.stl','patka':N+'k_vyrobe/patka_v2.stl','držák lidaru':N+'k_vyrobe/drzak_lidaru_na_tyc.stl','lidar':N+'nakoupene/lidar_tf_luna.stl'}
STR={'pouzdro':N+'k_vyrobe/pouzdro_pruziny_v3.stl','píst':N+'k_vyrobe/pist_v4.stl','hlavní tyč':N+'nakoupene/tyc_hlavni_karbon.stl'}
# v CADu sedí oka držáků vedle děr v P1 (A o 0,83/0,92 mm, B o 1,28/1,00), na čepu musí být souosé
DA=np.array([47.2-46.37,-48+47.08,0]);DB=np.array([47.2-45.92,-48+47.0,0]);DP=(DA+DB)/2
H=np.array([47.2,-48.])
# tyč A sedí v držáku B a naopak (jména z CADu); držák lidaru je v CADu na tyči A sousední nohy
POS=lambda n:DA if n in('držák A','boční tyč B') else DB if n in('držák B','boční tyč A') or 'lidar' in n else DP
def leg(n):
    m=man(tm(LEG[n]))
    if 'patka' in n:m=m.simplify(.005)
    if 'lidar' in n:m=ry(m,-1)
    return m.translate(POS(n))
