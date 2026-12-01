# Polní manuál Daidalos (Ariadna · pozemní stanice · NADIR)

**[Daidalos_polni_manual.pdf](Daidalos_polni_manual.pdf)** – manuál pro přípravu ke startu a provoz v poli:
architektura, časová osa letu, bezpečnost, zaškrtávací postupy (vybavení, UWB kotvy, rampa NADIR,
raketa, pozemní stanice, odpočet, po startu), signalizace LED/bzučák/OLED, jak fungují subsystémy,
hledání závad podle příznaku, dekódování kódů, parametry a zapojení.

Zdroj je HTML v `parts/` (jedna kapitola = jeden soubor, grafika jako vložené SVG). Přestavba PDF
(Chromium přes Playwright, fonty Inter a JetBrains Mono, `pdftotext` pro čísla stran v obsahu):

```bash
node docs/polni_manual/build.mjs
```

Po změně firmwaru, která mění chování popsané v manuálu (stavy, LED, parametry, časování), uprav
příslušný soubor v `parts/` a PDF přestav.
