# Kinematika serv: servo → křidélko, servo → tryska

Rozměry z CADu, potvrzené v prosinci 2026. V kódu jsou na jediném místě:
[`Ariadna_V2/common/ariadna_linkage.h`](../Ariadna_V2/common/ariadna_linkage.h) (fw 3.41).
LandSim_Light má jen poměry (`TVC_LINK`, `FIN_TRAVEL_TIME` v `tvc_sim.py`).

![Mechanismy a převodní křivky](img/kinematika_serv.png)

## Rozměry

| mechanismus | páka serva h | táhlo L | páka výstupu a | servo : výstup (a/h) |
|---|---|---|---|---|
| **křidélko** (všechna čtyři) | 12,1 mm | 31,8 mm | 23,0 mm | **1,90 : 1** |
| **TVC Y, vnější rám** (servo na trupu) | 15,1 mm | 34,85 mm | 26,0 mm | **1,72 : 1** |
| **TVC X, motor v rámu** (servo na vnějším rámu) | 51 mm | 14 mm | 95 mm | **1,86 : 1** |

* V neutrálu jsou obě páky **kolmé na táhlo** a míří od něj na opačné strany. Výstup se proto točí
  **opačně než servo**; směr řeší `srv.*_sign`.
* Servo motoru se kývá s vnějším rámem, takže se osy TVC navzájem neovlivňují.
* Rozměry motoru v rámu a křidélka jsou odečtené z obrázku na ~0,2 mm (poměr na 1–2 %).

## Rovnice

`s` = úhel serva, `q` = úhel výstupu, oba od neutrálu, kladné ve směru, kdy páka serva tlačí táhlo
k výstupu. Táhlo nemění délku:

```
(L + a·sin q − h·sin s)² + (h·(1 − cos s) + a·(1 − cos q))² = L²
```

Úhel serva pro žádanou výchylku (tohle počítá Master 200× za sekundu):

```
X = L + a·sin q      Y = h + a·(1 − cos q)      R² = X² + Y²
s = atan2(X, Y) − arccos( (R² + h² − L²) / (2·h·R) )
```

Přibližně `sin q ≈ (h/a)·sin s`: páky kolmé k táhlu se skoro nezkreslují, takže je převod v používaném
rozsahu téměř přímka. Podstatný je **poměr**, ne zakřivení.

| křidélko | 2° | 5° | 7° | 10° | 12° | 15° |
|---|---|---|---|---|---|---|
| servo | 3,8° | 9,5° | 13,4° | 19,3° | 23,3° | **29,5°** |

| tryska | 1° | 2° | 3° | 4° | 5° |
|---|---|---|---|---|---|
| servo, vnější rám | 1,72° | 3,45° | 5,17° | 6,90° | **8,63°** |
| servo, motor | 1,86° | 3,73° | 5,59° | 7,47° | **9,34°** |

Tlak a tah táhla se u křidélka při 15° liší (servo 30,0° a 29,0°). Který směr je prodloužení pulzu,
závisí na montáži serva a firmware to neví, proto bere průměr. Chyba je nejvýš 0,25° křidélka na
dorazu a 0,02° trysky.

## Meze náklonu trysky

Podle kolizní mapy z CADu (obě osy, klapka 0° i 44°, upravená páka serva X). Kde je volná dráha přes 5°,
je ponechaná rezerva 0,5°. V kódu `dg_tvc_limit()` v `common/guidance.h`; uplatňuje ji navedení i Master.
`+` je směr kladného povelu: X ke CAD +X, Y od serva Y (platí se správně nastaveným `srv.tvc_*_sign`).

**Y:** −5,25° až +4,75°. **X** podle Y:

| Y trysky | X od | X do |
|---|---|---|
| do −0,25° | −8,25° | +7,75° |
| do +0,25° | −7,75° | +7,75° |
| do +0,75° | −7,25° | +7,75° |
| do +3,25° | −6,75° | +7,75° |
| do +3,75° | −5,75° | +7,75° |
| do +4,25° | −4,75° | +7,75° |
| do +4,75° | −4,75° | +7,25° |

Ruční `SET` v TEST režimu tyto meze nehlídá (jen `srv.tvc_*_min_us` / `_max_us`).

## Co se změnilo ve fw 3.41

Do 3.40 se počítalo se servem 1 : 1 u křidélek a 2 : 1 u obou os TVC:

* s výchozími 10 µs/° se křidélko při povelu 15° vychýlilo jen o **7,8°**,
* tryska se při povelu 5° vychýlila o 5,8° (vnější rám) a 5,3° (motor).

`srv.fin_us_per_deg` a `srv.tvc_us_per_deg` teď znamenají **µs na stupeň serva** (typicky 10), ne na
stupeň křidélka či trysky. Uloženou kalibraci Master při prvním startu přepočítá sám a napíše to na USB;
hodnotu 10,0 bere jako nekalibrovanou a nechá ji.

**Servo Y hýbe vnějším rámem, servo X vnitřní trubkou s motorem** (`srv.tvc_outer = 1`, výchozí). Kdyby se
serva prohodila, nastavte 0; jinak je zesílení os o 8 % vedle.

Simulace celého letu (`test/flight_sim.cpp`, 400 letů, vítr do 2 m/s, apogeum 150 m):

| | měkká přistání |
|---|---|
| převod 1 : 1 místo skutečného (nekalibrovaný fw 3.40) | 74,5 % |
| **převod podle pák, skutečná rychlost křidélek (fw 3.41)** | **97,5 %** |

## Rychlost

Servo křidélka (BMS-117WV+, 0,06 s/60°) musí z dorazu na doraz urazit 59°, tedy ~0,06 s naprázdno.
Simulace počítají s **0,10 s** (dřív 0,05 s, bez pák). Na přistání to vliv nemá. Tryska je proti dřívějšímu
modelu o 16 % (vnější rám) a 7 % (motor) rychlejší.

## Kalibrace

Měří se výchylka křidélka nebo trysky a přepočte se na servo – postup v
[`CALIBRATION_MANUAL.md`](../CALIBRATION_MANUAL.md) 6.3 a 6.6.
