# Desky plošných spojů

Výrobní podklady, 3D modely a rendery desek Daidalos, stav **2026-12-24**.
Zapojení pin po pinu je v [`Ariadna_V2/PINOUT.md`](../Ariadna_V2/PINOUT.md).

![Ariadna V2, UWB Anchor a GPS extender](renders/desky.jpg)

| deska | rozměr | vrstvy | maska / potisk / povrch | název v EasyEDA | verze na potisku |
|---|---|---|---|---|---|
| [Ariadna V2](Ariadna_V2) – letový počítač | 65 × 120 mm, rohy R7 | 6 | zelená / bílý / **ENIG** | `Ariadna V2` | V3 |
| [UWB Anchor](UWB_Anchor) – kotva i tag | 37 × 50 mm, rohy R4 | 2 | černá / bílý / **HASL** | `Anchor-PCB` | V1 |
| [GPS Extender](GPS_Extender) – LK76 na kabelu | 25 × 31 mm, rohy R2,54 | 2 | černá / bílý / **HASL** | `PCB6_1` | V2 |
| [Rampa NADIR](Rampa_NADIR) – odpalovací rampa | 100 × 100 mm | 4 | zelená / bílý / **HASL** | `PCB1` | NADIR |

Podklady rampy jsou převzaté z repozitáře [RampaCode](https://github.com/Tomasraketak/RampaCode/tree/main/hardware/production),
kde je i její firmware. Navíc obsahují BOM a osazovací data; STEP je v zipu (rozbalený 47 MB, s licencí modelu Pico 2).

V každé složce je Gerber (`.zip`, přímo pro výrobce), netlist (`.enet`), 3D model (`.step`) a `renders/`.
Projekt pro EasyEDA Pro je jeden pro všechny desky: [`EasyEDA/`](EasyEDA); rampa má navíc vlastní soubor ve své složce. Barvu masky a povrch Gerber
neobsahuje, zadávají se při objednávce podle tabulky.

## ⚠ Před osazením a zapojením

Kontrola z 2026-12-24 porovnala netlist, Gerber, projekt EasyEDA a firmware.

1. **GPS Extender: popisky `GND` a `3V3` u pinové lišty jsou prohozené.** U čtvercové plošky je napsáno
   `3V3`, ale je to **GND**; na opačném konci je napsáno `GND`, ale je to **3V3**. Řiďte se čtvercovou
   ploškou a před připojením GPS přeměřte.
2. **Ariadna: diodu `D6` neosazovat** (na současné desce není). Jakmile Master zapne serva (GP6 = LOW), drží `D6` Position MCU v resetu.
3. **Ariadna: breakwire (`TRH1`/`TRH2`) jen s firmwarem Masteru novějším než 2026-12-24.** Starší ho čte obráceně:
   s drátem nepřejde do ARMED a zapojení drátu v ARMED bere jako start. Drát je nepovinný, zapojuje se před vytažením RBF.
   V další verzi desky dát `R26` 4,7 kΩ místo 10 kΩ (chyba E9 čipu RP2350).
4. **Ariadna: z propojek `J2S` / `J5V` spojit právě jednu.** Obě najednou zkratují 2S na 5 V.
5. **Ariadna: modul `UWB` (DWM1000) neosazovat.** V BOM je, ale firmware používá samostatný tag a sběrnice
   SPI patří jen TriSense.
6. **Ariadna: čísla konektorů S9–S15 nejsou čísla kanálů**, pořadí je obrácené (S9 = kanál 15 … S15 = kanál 9).
   Tabulka je v [PINOUT.md](../Ariadna_V2/PINOUT.md).
7. **Anchor: propojky `R` a `X` jsou z výroby rozpojené.** Na kotvě spájet obě. V režimu tag napájeném
   kabelem nechat `R` rozpojenou.
8. **Ariadna: RBF nemusí pyro větev úplně odpojit.** Se zasunutým RBF je na `Q4` jen Vgs ≈ −2,8 V
   (při 8,4 V), zatímco práh IRF9540N je −2 až −4 V. Změřit `ARM+` pod zátěží bez zapalovačů.

9. **Rampa: `J11` je na spodní straně chybně popsaný `PYRO 1`.** Je to vstup termistoru s trvalými 5 V přes 10 kΩ,
   zapalovač tam nepatří. Pyro 1–3 jsou jen svorky `J5`–`J7`. Nápis přelepte.

Netlist a Gerber souhlasí na všech zapojených pinech všech čtyř desek.

## Letová konfigurace Daidalosu

Modul `UWB` se na Ariadnu **neosazuje**: je na stejné sběrnici SPI jako TriSense Pro, který při CS = HIGH budí SCK i MOSI.
UWB místo toho zajišťuje samostatná deska UWB Anchor v režimu tag, připojená kabelem z `I2CP` do `I2CP` na Ariadně
(I²C adresa `0x2A`, napájení po kabelu, na tagu propojka `X` spojená a `R` rozpojená).

Pro zástavbu do rakety použijte `Ariadna_V2_3D_letova_2026-12-24.step`; od `Ariadna_V2_3D_2026-12-24.step` se liší
jen chybějícím modulem `UWB`, který přesahoval přes okraj desky o necelých 10 mm, a chybějící diodou `D6`.

## Rendery

| | shora | zdola |
|---|---|---|
| **Ariadna V2 – letová, bez `UWB` a `D6`** | ![](Ariadna_V2/renders/Ariadna_V2_letova_hero.jpg) | ![](Ariadna_V2/renders/Ariadna_V2_letova_hero_bottom.jpg) |
| **Ariadna V2 – plné osazení podle návrhu** | ![](Ariadna_V2/renders/Ariadna_V2_hero.jpg) | ![](Ariadna_V2/renders/Ariadna_V2_hero_bottom.jpg) |
| **UWB Anchor** | ![](UWB_Anchor/renders/UWB_Anchor_hero.jpg) | ![](UWB_Anchor/renders/UWB_Anchor_hero_bottom.jpg) |
| **GPS Extender** | ![](GPS_Extender/renders/GPS_Extender_hero.jpg) | ![](GPS_Extender/renders/GPS_Extender_hero_bottom.jpg) |
| **Rampa NADIR** | ![](Rampa_NADIR/renders/Nadir_hero.jpg) | ![](Rampa_NADIR/renders/Nadir_bottom.jpg) |

Kolmé pohledy jsou ve stejných složkách jako `*_top.jpg` a `*_bottom.jpg`. Potisk, maska, měď, vrtání a obrys
jsou z Gerberů, součástky z modelu STEP. V renderu je vidět i to, co se osazovat nemá (v plném osazení Ariadny `UWB` a `D6`,
na GPS extenderu `U2`, když jde kabel do Ariadny). Rendery rampy jsou z RampaCode.

## Doplněné 3D modely

Export z EasyEDA neměl model pro část součástek. Do souborů STEP jsou doplněné ručně, pod svým označením z netlistu:

| součástka | deska | podle čeho je model |
|---|---|---|
| `POS`, `NAV` – XIAO RP2350 | Ariadna, Anchor | obrys, plošky a otvory z KiCad desky v1.0 od Seeed; USB-C konektor z modelu XIAO v exportu GPS extenderu; výšky stínění a tlačítek odhadnuté z fotky |
| `U28` – Voltino TriSense Pro | Ariadna | obrys, piny a rozmístění součástek z footprintu v EasyEDA; výšky součástek, barva desky, potisk a lišta 2,54 mm odhadnuté |
| `D3`–`D7` – SDM2U30CSP-7B | Ariadna | půdorys z footprintu, výška odhadnutá |
| `U2` – XIAO | GPS Extender | model z EasyEDA (je to ESP32-C3, v netlistu je ESP32-C6), který stál na hraně; položený na plošky lícem dolů a doplněný o lišty |

Plošky doplněných modelů sedí s deskou (kontrolováno proti souboru pro flying probe). Pro přesné zástavbové výšky
doplněné moduly přeměřte. Pájecí propojky (`J2S`, `J5V`, `R`, `X`) tělo nemají.
