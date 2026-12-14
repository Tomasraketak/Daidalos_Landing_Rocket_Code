# Daidalos — diagnostická konzole

Master MCU připojený USB kabelem → stav celé rakety: tři desky, verze firmwaru, chyby,
orientace (3-D model, terč náklonu), poloha vůči rampě, grafy, editor parametrů
(včetně časování událostí) a celá Actuator Console jako záložka (v TEST režimu).

```bat
python -m pip install -r requirements.txt
python daidalos_diag.py
python daidalos_diag.py --port COM5
python daidalos_diag.py --demo
```

![Diagnostická konzole](screenshot.png)

Podrobně: [`../../USER_MANUAL.md`](../../USER_MANUAL.md), kapitola 9.

Záložka **LandSim simulace** (`diag_landsim.py`) ovládá LandSim_Light (samostatný
repozitář, složka vedle tohoto) přes jeho `landsim_api.py`: kampaně, jeden let, ladění
zisků, 1-D okno, rozbor houpajícího se motoru. Potřebuje LandSim_Light s `landsim_api.py`
a jeho `requirements.txt` (numpy, matplotlib, numba) ve stejném Pythonu jako diagnostika.
`daidalos_widgets.py` (3-D raketa, terč náklonu, grafy, mapa rampy) používá i
`Ground_Visualizer/ground_visualizer.py`.

Záložka **Kinematika TVC** (`diag_actid.py`) spouští režim `ACTID` Masteru: identifikace
TVC X / TVC Y / klapky kamerou (terče + 100 fps, barva LED Masteru ukazuje, co se právě
děje) a ukládá řádky s časy do souboru `.actid` (výchozí `~/Daidalos_ACTID`). Popis:
`USER_MANUAL.md` kap. 18; zadání pro analyzátor videa: `docs/ACTID_ANALYZATOR_PROMPT.md`.
