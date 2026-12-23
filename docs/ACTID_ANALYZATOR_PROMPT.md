# Prompt: analyzátor videa ACTID (kinematika TVC a klapky)

Tento soubor je **zadání pro AI (Claude Code)**, které má napsat program, jenž z videa a
záznamu `.actid` vyhodnotí skutečné chování TVC a klapky rakety Daidalos. Zkopírujte celý
blok níže do nové session v tomto repozitáři (nebo ho tam odkažte). Popis režimu ACTID na
straně rakety: `USER_MANUAL.md` kap. 18.

---

```text
Jsi v repozitáři Daidalos_Landing_Rocket_Code (letový software rakety Daidalos, deska
Ariadna V2). Napiš program „actid_video“, který z videa natočeného kamerou při 100 fps a ze
záznamu .actid z diagnostické konzole zjistí, jak se SKUTEČNĚ pohybuje mechanismus TVC
(dvě osy kardanu trysky) a klapka tahu (clamp), a vydá parametry pro zpřesnění modelu
aktuátorů v simulacích (LandSim_Light, HIL) a ve firmwaru. Komunikuj se mnou česky,
kód a komentáře anglicky. Přečti si nejdřív CLAUDE.md, USER_MANUAL.md kap. 18,
Ariadna_V2/common/ariadna_actid.h, Ariadna_V2/Master_MCU/Master_MCU.ino sekci 3c a
Ariadna_V2/Diagnostics/diag_actid.py.

## Jak data vznikla (to už existuje, neměň to bez důvodu)

- Master MCU (RP2350, Pico 2 W) v režimu ACTID hýbe JEDNOU osou (TVC X, TVC Y nebo
  klapka) pevným programem z common/ariadna_actid.h. Příkaz u = -1..+1 je plný rozsah osy.
  TVC: úhel TRYSKY = u * phys_per_u stupňů (výchozí 5°; servo se točí víc,
  tvc_ratio v hlavičce: 1,86 osa X = motor, 1,72 osa Y = vnější rám). Klapka: k = 0.55 + 0.45 u (k = 0.10 zavřeno .. 1.00 otevřeno).
- Skupiny programu: 1 skoky (A = 0.05 0.1 0.2 0.4 0.6 0.8 1.0: +A, 0, -A, 0, každý
  hold_ms; pak přeběhy -A,+A,-A,0 pro A >= 0.2), 2 rampy (1 2 4 10 20 40 100 u/s,
  0 -> -1 -> +1 -> 0 se stáním 0.5 s), 3 sinus A = 0.2 a 4 sinus A = 0.8 při
  0.5 1 2 3 5 7 10 14 20 Hz (celé periody, >= 3 periody a >= 3 s, 0.7 s pauza),
  5 náhodný telegraf ±0.5 s výdržemi 20..320 ms (20 s). Začátek a konec: 1 s tma + 5
  bílých záblesků 100/100 ms. Před skupinou n: n purpurových záblesků 150/150 ms, pak
  0.7 s modrá.
- RGB LED Masteru (SK6812, plný jas) mění barvu VE STEJNÉM 5 ms taktu jako příkaz:
  off, white (synchronizace), blue (příkaz ve středu), green (strana +, kladná půlvlna
  sinu, PRBS +), red (strana -), yellow (rampa k +), cyan (rampa k -), magenta
  (hlavička skupiny). U sinu se barva mění přesně v průchodu příkazu nulou.
- Příkaz jde přes srv_limit() a PCA9685 s PWM 339 Hz (perioda 2.95 ms), tedy jako za
  letu. Nová hodnota se k servu dostane na začátku další periody PWM (0..2.95 ms, fáze
  neznámá) - to je součást měřeného mrtvého času a tak to má zůstat.
- Kamera: Sony a6300, 100 fps (XAVC S HD 100p; v režimu HFR může mít soubor jinou
  přehrávací frekvenci než snímací - skutečnou frekvenci a drift hodin kamery urči
  z LED, nevěř metadatům), závěrka typicky 1/1000 s, rolling shutter (CMOS se čte po
  řádcích; čas snímku závisí na řádku y). Na pohyblivých dílech jsou nalepené kruhové
  terče s černobílými kvadranty (střed je „X“ křížení hran), na pevném rámu aspoň jeden
  referenční terč. Kamera na stativu, osa objektivu přibližně kolmá na rovinu pohybu.

## Vstupní soubor .actid (text)

  # daidalos ACTID log 1
  # host_start <ISO čas>
  # gui_params {"srv.tvc_x_trim_us":..., "gim.servo_wn_rads":..., ...}
  <host_monotonic_s> <řádek Masteru>

Řádky Masteru (časy jsou micros() Masteru, uint32, přetékají po 71.6 min - rozbal je):
  KH {json}  jednou: axis X/Y/C, sv, ch, unit (deg_nozzle | k), phys0, phys_per_u,
             us0, us_per_u (pulz = us0 + u*us_per_u před mezemi), us_lo, us_hi,
             tvc_ratio, us_per_deg, pwm_hz, tick_us (5000), mask, hold_ms, nseg,
             total_ms, fw, t0_us
  KS seq t_nom_us t_us idx group type u0 u1 f_hz dur_ms
             začátek úseku; t_nom_us = nominální začátek (rozvrh se nikdy neposouvá),
             t_us = takt, ve kterém se poprvé použil. type: hold (skok na u1),
             ramp (u0 -> u1 lineárně za dur_ms), sine (u0 + u1*sin(2*pi*f*(t - t_nom)))
  KE seq t_led_us t_cmd_us led u us phys
             změna barvy LED: t_cmd_us po zápisu příkazu do PCA9685, t_led_us po
             rozsvícení LED (o ~0.1 ms později), u, skutečný pulz v µs (po mezích a
             kvantování), fyzikální hodnota (° trysky nebo k)
  KD seq t_us reason   konec (done, user, gui, rbf, state, mode, servocheck)
  OK ACTID ... / ERR ACTID ...
seq roste o 1 s každým K-řádkem; mezera = ztracený USB řádek. Plán se dá vždy znovu
postavit: Ariadna_V2/Diagnostics/diag_actid.py má build_plan(mask, hold_ms), seg_u(),
seg_led() a parse_k() (totožné s firmwarem, hlídá to `make -C test actid`) - importuj je,
neprogramuj plán znovu. Příkaz mezi takty je zero-order hold s periodou ~5 ms (takt
Masteru), u sinu vzorkovaný v časech taktů.

## Co má program dělat

1. Načtení: video (OpenCV nebo PyAV; přesná čísla snímků, PTS) + .actid. Rozbalení
   micros(), sestavení spojitého příkazu u(t) v čase Masteru (z KS/KE + build_plan), a
   seznamu hran LED (čas t_led_us, barva).
2. LED: uživatel jednou označí oblast LED (nebo ji najdi sám: bod, jehož barva se mění
   v rytmu 5 bílých záblesků). Každý snímek klasifikuj do 8 tříd (HSV odstín + jas +
   sytost, práh naučený z úseků, kde je barva podle logu jistá). Ukaž matici záměn.
3. Hodiny: najdi zarovnání posloupnosti barev z videa s posloupností z logu (dynamické
   programování / zarovnání sekvencí, odolné proti chybějícím krátkým stavům a
   chybným snímkům), pak odhadni t_master = a + b * t_video. Každá hrana říká jen „mezi
   snímkem k-1 a k“ (expozice 1/1000 s uprostřed snímkového intervalu), takže použij
   intervalový odhad (např. maximalizace počtu konzistentních hran / LP), ne jen nejmenší
   čtverce na středech. Cíl: zbytková chyba < 1 ms přes celý běh, b vyjde i skutečnou
   snímkovou frekvencí kamery. Zahrň korekci rolling shutteru: čas řádku
   y = t_snímku + (y/H) * t_readout; t_readout zadej (a6300 1080p100 přibližně jednotky
   ms - nech parametr) nebo ho odhadni z dat (porovnání LED a terčů v různých výškách).
   Vykresli rezidua hran.
4. Terče: uživatel v prvním snímku klikne na terče (pohyblivé a referenční); ulož do
   JSON, aby se to při dalším běhu nemuselo opakovat. Sleduj střed terče s přesností pod
   pixel (detektor sedlového bodu / X-křížení, cornerSubPix, nebo fit modelu kvadrantů)
   a jeho natočení (orientace hran kvadrantů, strukturní tenzor). Odečti pohyb
   referenčního terče (otřesy stativu). Úhel osy urči:
   a) z trajektorie středu terče: na velkých rampách fituj kružnici (nebo elipsu, když
      rovina pohybu není rovnoběžná s obrazem) -> střed otáčení a poloměr v px ->
      úhel = atan2, bez nutnosti znát měřítko; b) z natočení samotného terče;
   oba odhady porovnej a hlášku dej, když se liší. Umožni zadat, zda je terč na trysce
   (úhel trysky) nebo na páce serva (úhel serva = 2× trysky), a pro klapku její geometrii
   (úhel klapky; k jen přes statickou převodní křivku z měření).
   Snímky s rozmazáním / ztrátou terče označ a vynech, nic nevymýšlej.
5. Signály: úhel θ(t) v čase Masteru; rychlost a zrychlení z vyhlazeného signálu
   (Savitzky-Golay nebo vyhlazovací spline s udaným šumem), ale meze rychlosti a zrychlení
   určuj hlavně fitem modelu, ne z druhé derivace 100 Hz dat.
6. Vyhodnocení po skupinách:
   - skoky: mrtvý čas od t_cmd_us do prvního pohybu nad šumem, doba náběhu 10-90 %,
     max. rychlost, max. zrychlení a zpomalení, překmit, ustálení (2 % a 5 %), ustálená
     hodnota proti příkazu -> statické zesílení a ofset (=> opravené srv.tvc_us_per_deg a
     srv.tvc_*_trim_us, u klapky převodní křivka k -> úhel), vůle/hystereze (najetí na
     stejný cíl z + a z -), pásmo necitlivosti z nejmenších skoků, nesymetrie +/-.
     Vše jako funkce amplitudy (tabulka a graf).
   - rampy: zpoždění sledování při konstantní rychlosti, nejvyšší rychlost, kterou ještě
     sleduje, saturace rychlosti.
   - sinusy: zisk a fáze na každé frekvenci (nejmenší čtverce sinus+kosinus+ofset v čase
     Masteru, bez prvních přechodových period), Bodeho graf pro malou a velkou amplitudu
     (rozdíl = omezení rychlosti / describing function).
   - PRBS: identifikace v časové oblasti.
   - Společný model, fitovaný simulací přes VŠECHNY úseky najednou (a validovaný na
     úsecích, které se do fitu nebraly): čisté zpoždění tau + druhý řád (wn, zeta) +
     omezení rychlosti Vmax + omezení zrychlení Amax + vůle b + pásmo necitlivosti;
     porovnej i jednodušší modely (1. řád + zpoždění; 2. řád + zpoždění bez limitů) a
     vyber podle chyby a počtu parametrů. Nejistoty parametrů (bootstrap přes úseky).
   - klapka stejně, v jednotkách k i úhlu; porovnej rychlost s DG_CLAMP_RATE = 12.84 k/s
     (common/guidance.h).
7. Výstupy (do složky vedle videa):
   - actid_<osa>_result.json: všechny parametry s nejistotami a jednotkami (° trysky,
     ° serva, k), metadata (video, .actid, fps kamery, chyba hodin, verze programu);
   - doporučené hodnoty pro Ariadnu: gim.servo_wn_rads, gim.lag_s (Navigation MCU,
     common/ariadna_params.h), opravy srv.tvc_us_per_deg / srv.tvc_*_trim_us /
     srv.clamp_*_us, DG_CLAMP_RATE; a blok pro model aktuátoru v LandSim_Light (zjisti
     si v jeho repozitáři Tomasraketak/LandSim_Light, jaké pole model serva má; když to
     nejde, vydej obecný JSON a mapování nech jako šablonu);
   - CSV časové řady: t_master_s, snímek, příkaz u / fyz. / µs, barva LED (log i video),
     změřený úhel, rychlost, zrychlení, výstup modelu;
   - HTML zpráva s grafy: příkaz vs. skutečnost po úsecích, rezidua hodin, metriky skoků
     vs. amplituda, Bode, rampy, fit modelu a rezidua, souhrnná tabulka. Česky.
8. Ovládání: příkazová řádka
     python tools/actid_video/actid_video.py VIDEO.MP4 RUN.actid [--setup] [--out DIR]
   a volitelně jednoduché okno (PyQt6 jako diagnostika) pro označení LED a terčů a
   prohlížení výsledku. Musí běžet na Windows (vlastník pracuje na Windows) i Linuxu,
   Python 3.10+, numpy, scipy, opencv-python, matplotlib (nebo plotly do HTML); přidej
   requirements.txt. 3 minuty 1080p100 (18 000 snímků) mají být hotové v řádu minut.

## Ověření (povinné)

- Generátor syntetického videa: z .actid (nebo z build_plan) nasimuluj mechanismus se
  ZNÁMÝMI parametry (tau, wn, zeta, Vmax, Amax, vůle), vykresli terče a LED při 100 fps
  s rozmazáním, šumem, rolling shutterem, posunutými a ujíždějícími hodinami kamery
  (offset + 0.1 % drift) a se ztracenými K-řádky; program musí parametry najít v
  toleranci (tau ±1 ms, Vmax ±5 %, wn ±10 %, statické zesílení ±1 %). Z toho udělej
  automatický test (cíl `make -C test actidvideo` nebo pytest), který se v CI spustí
  bez skutečného videa.
- Testy parseru .actid (přetečení micros(), chybějící řádky, ERR ACTID, přerušený běh
  s KD user/gui).
- Na skutečném videu: ukaž mi rezidua hodin a matici záměn barev, než budeš věřit
  výsledkům.

Firmware ani formát .actid neměň; kdybys něco potřeboval (např. jiný program pohybů),
navrhni to a zeptej se. Po dokončení: krátký návod v češtině do USER_MANUAL.md kap. 18
(„Vyhodnocení videa“) a commit na pracovní větev.
```
