"""Záře kolem plamene. python glow.py <render.png> <vystup.png>   (polohu bere z render.png.json)"""
import sys, json
import numpy as np
from PIL import Image, ImageFilter
src, out = sys.argv[1:3]; im = Image.open(src).convert('RGB'); W, H = im.size
(ax, ay), (bx, by) = json.load(open(src+'.json')); w, h = W//4, H//4
s = np.asarray(im.resize((w, h), Image.BOX)).astype(np.float32); y, x = np.mgrid[0:h, 0:w]
dx, dy = (bx-ax)*w, (by-ay)*h; t = ((x-ax*w)*dx+(y-ay*h)*dy)/(dx*dx+dy*dy); d = np.hypot(x-ax*w-np.clip(t, 0, 1)*dx, y-ay*h-np.clip(t, 0, 1)*dy)
m = ((s[..., 0] > 215) & (s[..., 0]-s[..., 2] > 25) & (t > .0) & (d < w*.012)).astype(np.float32)
M = Image.fromarray((m*255).astype(np.uint8)); g = 0
for rad, k in ((w/220, .45), (w/60, .9), (w/18, 1.1)): g = g+np.asarray(M.filter(ImageFilter.GaussianBlur(rad))).astype(np.float32)/255*k
g = Image.fromarray((np.clip(g, 0, 1)*255).astype(np.uint8)).resize((W, H), Image.BICUBIC)
a = np.asarray(im).astype(np.uint16); g = np.asarray(g).astype(np.uint16); o = np.empty_like(im)
for i, c in enumerate((255, 150, 45)): o[..., i] = 255-((255-a[..., i]).astype(np.uint32)*(65025-g.astype(np.uint32)*c)//65025)
Image.fromarray(o).save(out)
