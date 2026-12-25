# Křidélko v2 (rozpětí 110 mm): tisk a montáž

Soubory jsou v `k_vyrobe/`. [Zpět na díly](README.md)

![Montáž](kridelko_v2_montaz.png)

## Co vytisknout
| soubor | kusů | poznámka |
|---|---|---|
| `kridelko_v2_podlozka.3mf` | 4× celá podložka | půlka A + půlka B + rozpěrka = jedno křidélko |
| `trup_kridelek_v3.stl` | 1× | trup s upraveným uložením ložisek |

Kdo nechce 3MF: `kridelko_v2_pulka_A.stl`, `kridelko_v2_pulka_B.stl`, `kridelko_v2_rozperka_loziska.stl`. Celek pro Fusion je `dalsi_kusy/kridelko_v2_cele.step`.

## Nastavení (PETG, MK4, tryska 0,6)
- Půlky rovnou lepicí plochou na podložku, bez podpor. Vrstva 0,15 mm, 3 perimetry, výplň 15 % gyroid, 5 vrstev nahoře, 4 dole.
- U čepu a tyče plná výplň (v 3MF je na to hotový modifikátor 54 × 28 mm).
- Rozpěrka 5 perimetrů. Podle sliceru 44 g a 3 h 48 min na jedno křidélko (obecný profil, ne přímo MK4).
- 3MF má jen perimetry a výplně. Tiskárnu, filament a výšku vrstvy vyber v PrusaSliceru.

## Na jedno křidélko
Závitová tyč M4 pevnosti 8.8 (nebo nerez A2-70) délky 56 mm, matice M4, velká podložka M4 (vnější Ø12), ložisko 10×22×6, tři kousky filamentu 1,75 po 3,5 mm, epoxid.

## Montáž
1. Zkus nasucho: půlky k sobě, tyč do drážky, čep do ložiska. Když jde ztuha, přebruš čep.
2. Lepicí plochy zdrsni a odmasti. Filament do děr, epoxid na celou plochu a do drážky, tyč nech vyčnívat 6,4 mm z konce čepu. Sevři a nech vytvrdit.
3. Ložisko zatlač zevnitř trupu až ke stěně a vnější kroužek pojisti kapkou lepidla.
4. Křidélko zasuň zvenku. Zevnitř nasaď rozpěrku, páku křidélka, podložku a matici. Matici dotáhni jen lehce a zajisti lepidlem na závity; to nesmí na plast.

## Když už je trup vytištěný
Díru ve stěně zvětši z 10 na 13,2 mm. Lůžko ložiska má Ø23,5 mm a ložisko 22 mm, takže ho vystřeď a zalij epoxidem.

## Co je spočítané
- Vnější tvar listu je shodný s modelem pro CFD (průnik objemů bez rozdílu).
- ±19° bez kolize s trupem, aerokrytem, hlavami šroubů, servem i sousedním křidélkem. Páka serva jde 0,17 mm od trupu, stejně těsně jako v původním CADu: zkontroluj, že nedře.
- Zatížení 35 N (odhad pro 80 m/s), u ložiska 1,6 N·m. PETG místně 27–39 MPa podle rozložení tlaku (pevnost asi 45–50 MPa), jinak do 15 MPa. Tyč asi 300 MPa z 640 MPa meze kluzu pro 8.8. Špička se prohne 2,5–3 mm.
- Bez tyče by PETG u ložiska měl místně 54 MPa, tedy na hranici pevnosti.
- Výpočet bere list jako plný a lepený spoj jako dokonalý, dynamické rázy a dopad na zem v něm nejsou.
