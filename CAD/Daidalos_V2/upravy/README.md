# Upravené díly

Díly změněné mimo Fusion. Ve zdrojovém STEPu sestavy ještě nejsou, proto leží zvlášť a nový export je nepřepíše.

| Soubor | Nahrazuje | Změna |
|---|---|---|
| `servo_paka_X_upravena` (`.step`, `.stl`) | `servo_paka_X` | Sražená vnější hrana u serva, na kraji z 5 mm na asi 2,5 mm. Délka i čep beze změny. |

**servo_paka_X_upravena** (23. 12. 2026)

- Zvětší rozsah TVC Y v plusu z 3,8° na 4,6°, ale jen když z páky nevyčnívá hlava šroubu. S hlavou zůstává 3,8°.
- Zkušební kus: nad drážkováním serva zbývá v nejtenčím místě asi 0,1 mm a pevnost není spočítaná.
- Poloha odpovídá sestavě ve STEPu, kde jsou servo X i páka omylem nakloněné o 5°. Sedí tedy na místo původní páky.
