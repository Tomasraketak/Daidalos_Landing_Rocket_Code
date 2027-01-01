# Rendery Daidalosu

![Dosednutí na louce](louka-dosed.jpg)

Rendery z platných dílů (`k_vyrobe`) z [`../Daidalos_V2`](../Daidalos_V2/README.md) k 1. 1. 2027, stejných jako v STEPu celé rakety z `tools/cad/sestava.py`. Při přistání jsou nohy vyklopené, klapky motoru otevřené a horní špička s dvířky a odjišťovací pákou odhozená. Blender Cycles, 3840 × 2160. Tráva, stromy, mraky i pozadí jsou procedurální, takže v nich nejsou cizí fotky ani modely.

| Soubor | Co na něm je |
|---|---|
| `louka-dosed.jpg` | dosednutí na posekané louce, les ve 160 m, kopečky |
| `louka-priblizeni.jpg` | asi 40 cm nad loukou, pohled od země |
| `louka-podvecer.jpg` | dosednutí při nízkém slunci |
| `nohy-*.jpg` | vyklopené nohy: obloha, západ slunce, noc, studio, detail |
| `start-obloha.jpg`, `start-zapad.jpg`, `noc-start.jpg` | start |
| `pristani.jpg` | přistání ještě se složenýma nohama |
| `studio-*.jpg`, `vykres.jpg`, `detail-*.jpg` | studiové záběry a detaily |
| `pruhledne-pozadi.png` | raketa s průhledným pozadím |

## Přegenerování

```bash
pip install bpy
cd CAD/rendery/skripty
python backgrounds.py bg
python ../../../tools/cad/sestava.py ../../Daidalos_V2 stl --stl      # díly a jejich polohy, potřebuje cadquery-ocp<8
python build.py stl rocket.blend
python render.py louka-dosed 3840 16 louka-dosed.png   # záběry jsou v shots.py
python glow.py louka-dosed.png louka-dosed.png         # jen záběry s plamenem
```

Louku staví `louka.py`, záběr s ní trvá na 4 jádrech asi 10 minut.
