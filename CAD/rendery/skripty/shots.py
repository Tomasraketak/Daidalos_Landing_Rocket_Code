"""Záběry. Kamera se dívá zhruba do +Y, +X je vpravo, +Z nahoru; jednotky metry."""
KEY, AMB, AZU = '#fff3e6', '#f5a51c', '#4cc9e8'
SHOTS = {
 'start-obloha': dict(bg='obloha', hdri='courtyard', hdri_str=.7, axis=(.5, -.3, 1), roll=20, cy=420, pos=(.12, 0, .1), lens=30, cam=(-.35, -1.6, -.55), look=(-.12, 0, .055),
    flame='start', smoke=(.22, .8, .10, 35), lights=[((-1.5, -1.6, 2.2), .5, 95, '#fff6e8'), ((1.6, 1.0, .8), 1, 25, '#bfe2ff'), ((-.5, -1.4, -1.3), 1, 32, '#dcecff')]),
 'start-zapad': dict(bg='zapad', hdri='sunset', hdri_str=.7, axis=(.30, .05, 1), roll=45, cy=330, pos=(.26, 0, .1), lens=46, cam=(0, -3.2, -.25), look=(0, 0, .02),
    flame='start', smoke=(.24, .7, .06, 30), lights=[((-1.8, .9, -.1), .7, 110, '#ff9a45'), ((-1.2, -2.0, 1.2), 1.2, 45, '#ffd9b8'), ((1.6, 1.0, 1.0), .8, 16, '#b07cff')]),
 'studio-tyrkys': dict(bg='tyrkys', hdri='studio', hdri_str=.6, axis=(.75, -.55, .9), roll=30, cy=300, pos=(.24, 0, 0), lens=45, cam=(0, -2.0, 0), look=(0, 0, 0),
    lights=[((-1.4, -1.7, 1.6), .8, 75, KEY), ((1.5, .9, 1.1), .6, 60, '#ffe2b0'), ((-1.2, 1.2, .2), .8, 40, AZU)]),
 'studio-svetle': dict(bg='svetle', hdri='studio', hdri_str=.9, axis=(-.62, -.35, 1), roll=10, cy=330, pos=(.32, 0, 0), lens=50, cam=(0, -2.75, .1), look=(0, 0, 0),
    lights=[((-1.6, -1.8, 1.8), 1.2, 90, KEY), ((1.8, -.4, .8), .9, 45, '#ffffff')]),
 'noc-start': dict(bg='noc', hdri='night', hdri_str=.5, axis=(.12, -.1, 1), roll=45, cy=380, pos=(.32, 0, .1), lens=36, cam=(-.1, -2.4, -.5), look=(0, 0, .06),
    flame='start', flame_light=8, smoke=(.24, .7, .09, 40), lights=[((-1.6, 1.2, 1.4), .8, 70, '#6fa8ff'), ((1.5, 1.0, .4), .7, 60, AMB), ((-1.2, -1.8, .6), 1.2, 38, '#c9d8ff')]),
 'vykres': dict(bg='vykres', hdri='studio', hdri_str=.7, axis=(1, -.12, .32), roll=25, cy=328, pos=(0, 0, -.05), lens=60, cam=(0, -2.35, .1), look=(0, 0, 0),
    lights=[((-1.2, -1.8, 1.8), 1.0, 80, KEY), ((1.2, 1.0, 1.0), .7, 50, '#bfe2ff')]),
 'detail-nohy': dict(bg='tmave', hdri='studio', hdri_str=.5, layer=.6, depth=.13, tow=1, axis=(.45, -.1, 1), roll=22, cy=255, pos=(.06, 0, 0), lens=70, cam=(-.25, -.75, -.1), look=(0, 0, 0), dof=5.6, focus=(.03, -.06, 0),
    lights=[((-.8, -.9, .9), .5, 16, KEY), ((.8, .4, .5), .4, 22, AMB), ((-.7, .6, .1), .4, 14, AZU), ((.1, -1.3, .3), .8, 7, KEY)], gain=2.2),
 'detail-spicka': dict(bg='jantar', hdri='studio', hdri_str=.6, layer=.6, depth=.13, tow=1, axis=(-.35, -.75, .75), roll=15, cy=0, pos=(.12, 0, -.06), lens=40, cam=(-.05, -.8, .02), look=(.02, 0, .0), dof=8, focus=(.05, -.2, .05),
    lights=[((-.9, -1.0, 1.0), .5, 22, KEY), ((.9, .3, .7), .4, 18, '#ffffff')]),
 'pristani': dict(bg='zapad', hdri='sunset', hdri_str=.8, axis=(-.14, -.08, -1), roll=30, cy=370, pos=(.33, 0, .14), lens=50, cam=(-.1, -3.3, -.25), look=(0, 0, .03),
    hide=['horni_spicka', 'odjisteni_paka'], flame='pristani', smoke=None, lights=[((-1.8, .9, -.1), .7, 110, '#ff9a45'), ((-1.2, -2.0, 1.2), 1.2, 45, '#ffd9b8'), ((1.6, 1.0, 1.0), .8, 16, '#b07cff')]),
 'pruhledne': dict(bg=None, aspect=1.1, hdri='studio', hdri_str=.8, axis=(.7, -.4, 1), roll=20, cy=350, lens=50, cam=(0, -2.05, 0), look=(0, 0, 0),
    lights=[((-1.4, -1.7, 1.6), 1, 85, KEY), ((1.5, .9, 1.1), .6, 50, '#ffe2b0')]),
}
SHOTS['pristani'].pop('smoke')

# --- vyklopené nohy: špička a odjišťovač jsou pryč, raketa letí špičkou (motorem pro přistání) dolů
_ZAP = [((-1.8, .9, -.1), .7, 110, '#ff9a45'), ((-1.2, -2.0, 1.2), 1.2, 45, '#ffd9b8'), ((1.6, 1.0, 1.0), .8, 16, '#b07cff')]
_ST = [((-1.4, -1.7, 1.6), .8, 75, KEY), ((1.5, .9, 1.1), .6, 60, '#ffe2b0'), ((-1.2, 1.2, .2), .8, 40, AZU)]
SHOTS.update({
 'nohy-zapad': dict(nohy=1, bg='zapad', hdri='sunset', hdri_str=.8, axis=(-.10, -.10, -1), roll=22, cy=330, pos=(.28, 0, .12), lens=46, cam=(-.1, -3.3, -.45), look=(0, 0, .0), flame='pristani', lights=_ZAP),
 'nohy-obloha': dict(nohy=1, bg='obloha', hdri='courtyard', hdri_str=.8, axis=(-.12, -.28, -1), roll=18, cy=120, pos=(.16, 0, .02), lens=32, cam=(-.35, -1.75, -.75), look=(-.02, 0, .0), flame='pristani',
    lights=[((-1.5, -1.6, 2.2), .5, 95, '#fff6e8'), ((1.6, 1.0, .8), 1, 25, '#bfe2ff'), ((-.5, -1.4, -1.3), 1, 32, '#dcecff')]),
 'nohy-noc': dict(nohy=1, bg='noc', hdri='night', hdri_str=.5, axis=(.10, -.12, -1), roll=30, cy=200, pos=(.26, 0, .08), lens=36, cam=(-.1, -2.4, -.5), look=(0, 0, .02), flame='pristani', flame_light=8,
    lights=[((-1.6, 1.2, 1.4), .8, 70, '#6fa8ff'), ((1.5, 1.0, .4), .7, 60, AMB), ((-1.2, -1.8, .6), 1.2, 38, '#c9d8ff')]),
 'nohy-studio': dict(nohy=1, bg='tyrkys', hdri='studio', hdri_str=.6, axis=(.12, -.25, -1), roll=24, cy=250, pos=(.24, 0, .0), lens=42, cam=(0, -2.5, .25), look=(0, 0, 0), lights=_ST),
 'nohy-detail': dict(nohy=1, bg='tmave', hdri='studio', hdri_str=.5, layer=.6, depth=.13, tow=1, axis=(0, -.12, -1), roll=0, cy=20, pos=(-.16, 0, 0), lens=48, cam=(.25, -1.15, .12), look=(0, 0, -.03), dof=8, focus=(.02, -.12, 0),
    lights=[((-.9, -1.1, 1.0), .5, 22, KEY), ((.9, .5, .6), .4, 26, AMB), ((-.8, .7, .1), .4, 16, AZU), ((.2, -1.4, .2), .8, 9, KEY)], gain=2.2),
})

def _u(n, **k): SHOTS[n].update(k)
_u('nohy-zapad', lens=54, cy=290, pos=(.32, 0, .10), lights=_ZAP+[((-.6, -1.8, -.6), 1.2, 45, '#ffd0a0')])
_u('nohy-obloha', cy=170, axis=(-.10, -.12, -1), lens=33, look=(-.02, 0, .03), lights=[((-1.5, -1.6, 2.2), .5, 95, '#fff6e8'), ((1.6, 1.0, .8), 1, 25, '#bfe2ff'), ((-.7, -1.6, -.3), 1, 70, '#eef5ff')])
_u('nohy-noc', cy=260, pos=(.27, 0, .06), lens=38, cam=(-.1, -2.6, -.5), look=(0, 0, .0), lights=[((-1.6, 1.2, 1.4), .8, 90, '#6fa8ff'), ((1.5, 1.0, .4), .7, 60, AMB), ((-1.2, -1.8, .6), 1.2, 75, '#c9d8ff')])
_u('nohy-studio', cy=305, pos=(.28, 0, 0), lens=44, cam=(0, -2.8, .25), lights=_ST+[((.4, -1.8, .2), 1, 50, '#ffffff')])
_u('nohy-detail', cy=40, pos=(-.10, 0, -.02), roll=25, lens=40, cam=(.2, -1.15, .1), dof=11, lights=[((-.8, -1.1, .8), .6, 34, KEY), ((1.0, -.3, .5), .5, 14, KEY), ((.8, .8, .4), .4, 22, AMB), ((-.8, .7, .1), .4, 20, AZU)])
_u('nohy-zapad', cy=325, lens=51)
_u('nohy-detail', roll=5, pos=(-.14, 0, -.0), cy=20, lens=42)

# zaoblený aerokryt v3 a špička v4 jsou delší, ať se vejdou do záběru
_u('start-obloha', lens=28.7); _u('studio-tyrkys', lens=43.2); _u('nohy-zapad', lens=49.3)

# --- louka na Vysočině. Země je z=0, pata nohy (CAD y=-268) stojí v počátku; pos z = výška nad zemí
SHOTS.update({
 'louka-dosed': dict(louka=dict(blast=1, sun_az=205), nohy=1, axis=(-.02, -.01, -1), roll=20, cy=-268, pos=(0, 0, .12), lens=32, cam=(-.75, -2.55, .42), look=(-.42, 0, .62), flame='pristani', flame_len=.27, lights=[]),
})

SHOTS['louka-dosed'].update(louka=dict(blast=1, sun_az=228, sun_el=40, sun=5.2, gap=(-22, 40), prach=5), pos=(0, 0, .03), cam=(-.75, -2.55, .5), exp=.15, dof=5.6, focus=(0, 0, .4))

_L = dict(blast=1, sun_az=228, sun_el=40, sun=5.2, gap=(-22, 40), prach=2.6)
SHOTS['louka-dosed'].update(louka=_L, depth=.12)
SHOTS['louka-priblizeni'] = dict(SHOTS['louka-dosed'], louka=dict(_L, blast=.8, prach=1.6, gap=(-10, 45)), axis=(-.06, .02, -1), roll=8, pos=(0, 0, .42), cam=(-.55, -2.1, .2), look=(-.36, 0, .74), lens=27, flame_len=.42, dof=8, focus=(0, 0, .8))
SHOTS['louka-podvecer'] = dict(SHOTS['louka-dosed'], louka=dict(_L, sun_az=196, sun_el=13, sun=5.0, sun_col=(1, .68, .40), zenit='#4d78b4', obzor='#f3d3a8', nebe=.75, gap=(-40, 26), oblacnost=.50), roll=28, cam=(-1.5, -4.3, .8), look=(-.75, 0, .66), lens=36, pos=(0, 0, .05), exp=.25, dof=5.6, focus=(0, 0, .5))

_O = [((-1.9, -1.1, 1.6), .7, 130, '#fff1dc'), ((1.6, -.9, .9), .8, 30, '#d5e6ff')]
SHOTS['louka-dosed']['louka']['odrazky'] = _O; SHOTS['louka-priblizeni']['louka']['odrazky'] = _O
SHOTS['louka-podvecer']['louka']['odrazky'] = [((-2.0, -.6, 1.0), .7, 130, '#ffb573'), ((1.4, -1.6, .9), .9, 32, '#cfdcff')]
SHOTS['louka-dosed']['louka'].update(gap=(-34, 40)); SHOTS['louka-priblizeni']['louka'].update(gap=(-30, 40))
SHOTS['louka-podvecer']['louka'].update(sun_az=205, sun_el=15, sun=9.0, sun_col=(1, .66, .36), zenit='#3a76c8', obzor='#ffd9a6', nebe=.95, gap=(-52, 22), oblacnost=.55, mraky=5.4)
SHOTS['louka-podvecer'].update(cam=(-1.25, -3.6, .7), look=(-.62, 0, .64), exp=.2)
