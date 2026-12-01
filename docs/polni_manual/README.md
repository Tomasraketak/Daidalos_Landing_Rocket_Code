# Polní manuál Daidalos (Ariadna · pozemní stanice · NADIR)

**[Daidalos_polni_manual.pdf](Daidalos_polni_manual.pdf)** – manuál pro přípravu ke startu a provoz v poli:
architektura, časová osa letu, bezpečnost, zaškrtávací postupy (vybavení, UWB kotvy, rampa NADIR,
raketa, pozemní stanice, odpočet, po startu), signalizace LED/bzučák/OLED, jak fungují subsystémy,
hledání závad podle příznaku, dekódování kódů, parametry a zapojení.

Zdroj je HTML v `parts/` (jedna kapitola = jeden soubor, grafika jako vložené SVG). Přestavba PDF
(Chromium přes Playwright, fonty Inter a JetBrains Mono, `pdftotext` pro čísla stran v obsahu):

```bash
python3 docs/polni_manual/make_figs.py   # diagramy a obálka -> figs/*.svg
node docs/polni_manual/build.mjs         # PDF (obrázky vloží místo <!--FIG:název-->)
```

Všechny diagramy kreslí jeden skript `make_figs.py` se společnými pravidly (1 jednotka = 1 mm na šířce
textu, písmo min. 3 jednotky ≈ 8,5 pt, popisky na bílých „pilulkách“, barvy podle částí systému), takže
se při úpravě nerozjedou.

Po změně firmwaru, která mění chování popsané v manuálu (stavy, LED, parametry, časování), uprav
příslušný soubor v `parts/` a PDF přestav.
