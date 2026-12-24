"""Pozadí náhledů (procedurální, žádné cizí fotky). python backgrounds.py <vystupni_slozka>"""
import sys, os
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
W, H = 1920, 1080
rng = np.random.default_rng(7)
Y, X = np.mgrid[0:H, 0:W].astype(np.float32); X /= W; Y /= H
def hx(s): return np.array([int(s[i:i+2], 16) for i in (1, 3, 5)], np.float32)
def ramp(t, stops):
    p = [a for a, _ in stops]; c = np.array([hx(b) for _, b in stops])
    return np.stack([np.interp(t, p, c[:, k]) for k in range(3)], -1).astype(np.float32)
def fbm(fx, fy, octs=7, gain=.55, seed=0):
    r = np.random.default_rng(seed); out = np.zeros((H, W), np.float32); a = 1; tot = 0
    for o in range(octs):
        nx, ny = max(2, int(fx*2**o))+3, max(2, int(fy*2**o))+3
        im = Image.fromarray(r.random((min(ny, H), min(nx, W)), np.float32)).resize((W, H), Image.BICUBIC)
        out += a*np.asarray(im); tot += a; a *= gain
    return out/tot
def ss(x, a, b): t = np.clip((x-a)/(b-a), 0, 1); return t*t*(3-2*t)
def save(a, n, big=None):
    a = a+rng.normal(0, .9, a.shape[:2])[..., None]          # dither proti pruhům
    Image.fromarray(a.clip(0, 255).astype(np.uint8)).save(f'{OUT}/{n}.png')
def clouds(sky, cover, light, shade, seed, fx=3, fy=4, soft=.16, sun=(-26, -40)):
    d = fbm(fx, fy, seed=seed); d = d+(fbm(fx*.5, fy*.5, 3, seed=seed+1)-.5)*.5
    a = ss(d, cover, cover+soft)
    iy = np.clip(np.arange(H)+sun[1], 0, H-1); ix = np.clip(np.arange(W)+sun[0], 0, W-1)
    lit = np.clip((d-d[iy][:, ix])*5+.55, 0, 1)[..., None]
    lit = lit*(1-.35*ss(d, cover+.1, cover+.32))[..., None]
    c = hx(shade)*(1-lit)+hx(light)*lit
    a = (a*.96)[..., None]; return sky*(1-a)+c*a
def ridge(img, y0, amp, seed, color, fx):
    r = np.random.default_rng(seed); t = np.zeros(W); 
    for o in range(6):
        n = int(fx*2**o)+3; t += np.interp(np.linspace(0, n-1, W), np.arange(n), r.random(n)-.5)*.5**o
    m = ss(Y-(y0+amp*t[None]).astype(np.float32), -.0012, .0012)[..., None]; return img*(1-m)+hx(color)*m
if __name__ == '__main__':
    OUT = sys.argv[1]; os.makedirs(OUT, exist_ok=True)
    save(clouds(ramp(Y, [(0, '#1766b8'), (.6, '#4a9fe0'), (1, '#a5d4f2')]), .56, '#ffffff', '#93aecb', 11), 'obloha')
    s = ramp(Y, [(0, '#2b3558'), (.35, '#6d5577'), (.6, '#c97b68'), (.8, '#f2b077'), (1, '#ffe0a8')])
    g = np.exp(-(((X-.24)*1.78)**2+(Y-.84)**2)/.05)[..., None]; s = s+g*np.array([90, 70, 35])
    s = clouds(s, .56, '#f0b08a', '#62506f', 23, 2, 9, .2, (-10, 22))
    s = ridge(s, .885, .05, 3, '#4d3f58', 4); s = ridge(s, .93, .05, 5, '#292335', 7); s = ridge(s, .965, .035, 8, '#13111b', 14)
    save(s, 'zapad')
    def studio(c0, c1, cx=.68, cy=.42):
        r = np.hypot((X-cx)*1.78, Y-cy); return ramp(np.clip(r/1.25, 0, 1), [(0, c0), (1, c1)])
    save(studio('#22b7c4', '#07495c'), 'tyrkys'); save(studio('#ffffff', '#b9c0c9'), 'svetle'); save(studio('#ffc04a', '#c8690a'), 'jantar')
    save(studio('#2c3150', '#090a12'), 'tmave')
    n = ramp(Y, [(0, '#050814'), (.6, '#0e1a36'), (1, '#25365a')])
    band = np.exp(-((Y-.75+X*.75)/.17)**2)*fbm(5, 5, seed=4); n += (band*70)[..., None]*np.array([.75, .8, 1.])
    st = np.zeros((H, W, 3), np.float32); k = 2600; mag = rng.pareto(1.6, k).clip(0, 9)*26+40
    sx, sy = rng.integers(1, W-1, k), rng.integers(1, H-1, k); tint = 1+rng.normal(0, .1, (k, 3))
    st[sy, sx] = mag[:, None]*tint
    big = mag > 90; 
    for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)): st[sy[big]+dy, sx[big]+dx] += mag[big][:, None]*.35
    n = ridge(n+st, .93, .05, 5, '#070b16', 6); save(n, 'noc')
    # výkres
    B = Image.fromarray(ramp(np.hypot(X-.6, Y-.5), [(0, '#14509a'), (1, '#0a2c5e')]).astype(np.uint8)).resize((3840, 2160)); d = ImageDraw.Draw(B, 'RGBA')
    for i in range(0, 3840, 48):
        a = 60 if i % 240 == 0 else 24
        d.line([(i, 0), (i, 2160)], fill=(190, 220, 255, a), width=3 if a > 30 else 2)
        if i < 2160: d.line([(0, i), (3840, i)], fill=(190, 220, 255, a), width=3 if a > 30 else 2)
    B.save(f'{OUT}/vykres.png')
