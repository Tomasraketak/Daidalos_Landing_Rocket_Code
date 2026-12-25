# Rendery Daidalosu

![Dosednutí na louce](louka-dosed.jpg)

Rendery z původních dílů (v1) z [`../Daidalos_V2`](../Daidalos_V2/README.md) s většími křidélky (rozpětí 110 mm), Blender Cycles, 3840 × 2160. Tráva, stromy, mraky i pozadí jsou procedurální, takže v nich nejsou cizí fotky ani modely.

| Soubor | Co na něm je |
|---|---|
| `louka-dosed.jpg` | dosednutí na posekané louce, les ve 160 m, kopečky |
| `louka-priblizeni.jpg` | asi 40 cm nad loukou, pohled od země |
| `louka-podvecer.jpg` | dosednutí při nízkém slunci |
| `nohy-*.jpg` | vyklopené nohy: obloha, západ slunce, noc, studio, detail |
| `start-obloha.jpg`, `start-zapad.jpg`, `noc-start.jpg` | start |
| `pristani.jpg` | přistání se složenýma nohama |
| `studio-*.jpg`, `vykres.jpg`, `detail-*.jpg` | studiové záběry a detaily |
| `pruhledne-pozadi.png` | raketa s průhledným pozadím |

## Přegenerování

```bash
pip install bpy
cd CAD/rendery/skripty
python backgrounds.py bg
python build.py ../../Daidalos_V2 ../../Daidalos_V2/09_kridelka_a_aerokryt/rozpracovane/kridelko_v2_110mm_jen_tvar.stl rocket.blend
python render.py louka-dosed 3840 16 louka-dosed.png   # záběry jsou v shots.py
python glow.py louka-dosed.png louka-dosed.png         # jen záběry s plamenem
```

Louku staví `louka.py`, záběr s ní trvá na 4 jádrech asi 10 minut.
