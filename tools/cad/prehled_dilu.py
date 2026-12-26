#!/usr/bin/env python3
"""Zkontroluje složky s díly a napíše jejich přehled (README.md) podle nazvy_dilu.csv.

    pip install numpy
    python3 tools/cad/prehled_dilu.py CAD/Daidalos_V2

nazvy_dilu.csv říká, kam který díl patří: puvodni_nazev (jméno z exportu CADu nebo stará
cesta, u nového dílu prázdné), nova_cesta (sekce/stav/nazev bez přípony), kusu, popis.
Po přidání nebo přejmenování dílu uprav CSV a spusť tenhle skript. Používá ho i step_parts.py.
"""
import collections, csv, os, sys
import numpy as np

INDEX = "nazvy_dilu.csv"
SECTIONS = {
    "01_spicka": ("Špička", "horní a dolní špička, její odjištění"),
    "02_klapky": ("Klapky", "klapky na ubírání tahu, jejich servo a připojení k motoru"),
    "03_tvc_a_motor_pristani": ("TVC a přistávací motor", "kardan, serva X a Y, motor pro přistání"),
    "04_trup_P1": ("Trup P1", "horní trup s uchy na nohy"),
    "05_nohy": ("Nohy", "nohy, pružiny a jejich odjištění"),
    "06_trup_P2_ariadna": ("Trup P2 s Ariadnou", "trup s elektronikou, dvířka, RBF, baterka"),
    "07_trup_P3_uwb": ("Trup P3 s UWB", "trup s deskou UWB"),
    "08_trup_P4_a_motor_start": ("Trup P4 a startovací motor", "trup s upevněním motoru, motor pro start"),
    "09_kridelka_a_aerokryt": ("Křidélka a aerokryt", "trup křidélek, křidélka, páky, zadní aerokryt"),
    "00_nezarazene": ("Nezařazené", "nové díly z exportu, které ještě nejsou v `nazvy_dilu.csv`"),
}
STATES = {
    "k_vyrobe": ("K výrobě", "platná verze: vytisknout, objednat nebo vyrobit"),
    "rozpracovane": ("Rozpracované", "zatím nevyrábět"),
    "nakoupene": ("Nakoupené", "kupuje se, model je jen pro sestavu"),
    "nepouzivat": ("Nepoužívat", "stará verze nebo díl, který v raketě nebude"),
    "dalsi_kusy": ("Další kusy", "modely jen pro sestavu, znovu je netiskni"),
}
UNSORTED = "00_nezarazene/rozpracovane"
STL = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


def check_stl(path):
    """-> (triangles, open edges, volume mm3, corner array)"""
    if os.path.getsize(path) != 84 + 50 * int(np.fromfile(path, "<u4", 1, offset=80)[0]):
        raise ValueError(f"{path} není binární STL")
    v = np.fromfile(path, STL, offset=84)["v"]
    _, idx = np.unique(v.reshape(-1, 3) + 0.0, axis=0, return_inverse=True)
    t = idx.reshape(-1, 3)
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 2] != t[:, 0])]
    e = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1).astype(np.int64)
    _, n = np.unique(e[:, 0] * (len(v) * 3 + 1) + e[:, 1], return_counts=True)
    d = v.astype(np.float64)
    d0 = d - d.reshape(-1, 3).mean(0)
    vol = np.einsum("ij,ij->", d0[:, 0], np.cross(d0[:, 1], d0[:, 2])) / 6
    # an edge shared by 4 faces is a body touching itself: closed, fine for a slicer
    return len(v), int((n % 2).sum()), float(vol), d


def load(root):
    """-> rows of nazvy_dilu.csv, [] when the folder has none"""
    path = os.path.join(root, INDEX)
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def cad_paths(root):
    """CAD export name -> path without extension, for step_parts.py"""
    return {r["puvodni_nazev"]: r["nova_cesta"] for r in load(root)
            if r["puvodni_nazev"] and "/" not in r["puvodni_nazev"]}


def write(path, lines):
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


def table(rows, state):
    first = state in ("k_vyrobe", "rozpracovane", "nakoupene")
    L = ["| Díl | Soubory |" + (" Kusů |" if first else "") + " Rozměry X×Y×Z [mm] | Popis | Dřív |",
         "|---|---|" + ("---:|" if first else "") + "---|---|---|"]
    for r in rows:
        rel = f"{state}/{r['name']}"
        files = " · ".join(f"[{e.upper()}]({rel}.{e})" for e in ("stl", "step", "3mf") if e in r["ext"])
        old = f"`{os.path.basename(r['puvodni_nazev'])}`" if r["puvodni_nazev"] else "nový díl"
        L.append(f"| **{r['name']}** | {files} |" + (f" {r['kusu'] or '?'} |" if first else "")
                 + f" {r['size']} | {r['popis'] or ''} | {old} |")
    return L


def build(root):
    """Checks files against the CSV and writes all README.md; -> list of problems"""
    rows, problems = load(root), []
    have = collections.defaultdict(set)
    for d, _, names in os.walk(root):
        for n in names:
            base, ext = os.path.splitext(n)
            if ext.lower() in (".stl", ".step", ".3mf"):
                have[os.path.relpath(os.path.join(d, base), root).replace(os.sep, "/")].add(ext[1:].lower())
    listed = collections.Counter(r["nova_cesta"].lower() for r in rows)     # Windows ignores case
    problems += [f"dvakrát v {INDEX}: {p}" for p, n in listed.items() if n > 1]
    known = {r["nova_cesta"] for r in rows}
    for p in sorted(set(have) - known):
        problems.append(f"není v {INDEX}: {p}")
        rows.append(dict(puvodni_nazev="", nova_cesta=p, kusu="", popis=f"**Chybí v `{INDEX}`.**"))
    ok = []
    for r in rows:
        parts = r["nova_cesta"].split("/")
        if len(parts) != 3 or parts[0] not in SECTIONS or parts[1] not in STATES:
            problems.append(f"neznámá složka: {r['nova_cesta']}"); continue
        r["sec"], r["state"], r["name"] = parts
        r["ext"] = have.get(r["nova_cesta"], set())
        r["size"] = "?"
        r["link"] = f"{r['nova_cesta']}.{'3mf' if r['ext'] == {'3mf'} else 'stl'}"
        if r["ext"] == {"3mf"}:             # hotová podložka pro slicer, síť se nekontroluje
            r["size"] = "podložka"
        elif "stl" not in r["ext"]:
            problems.append(f"chybí STL: {r['nova_cesta']}")
        else:
            try:
                _, holes, _, v = check_stl(os.path.join(root, r["nova_cesta"] + ".stl"))
                r["size"] = " × ".join(f"{x:.1f}" for x in np.ptp(v.reshape(-1, 3), axis=0))
                if holes:
                    problems.append(f"STL má {holes} otevřených hran: {r['nova_cesta']}")
            except ValueError as e:
                problems.append(str(e))
        ok.append(r)

    by = collections.defaultdict(list)
    for r in ok:
        by[r["sec"], r["state"]].append(r)
    used = [s for s in SECTIONS if any(k[0] == s for k in by)]
    for s in used:
        L = [f"# {SECTIONS[s][0]}", "", f"{SECTIONS[s][1][:1].upper() + SECTIONS[s][1][1:]}. [Zpět na přehled dílů](../README.md)"]
        for st, (title, note) in STATES.items():
            if not by[s, st]:
                continue
            t = table(by[s, st], st)
            L += ["", f"## {title}", "", f"Složka `{st}/`: {note}.", ""]
            L += ["<details><summary>Ukázat</summary>", "", *t, "", "</details>"] if st == "dalsi_kusy" else t
        write(os.path.join(root, s, "README.md"), L)

    L = ["# Daidalos V2: 3D díly", "",
         "Díly jsou seřazené **od špičky dolů**, každá část rakety má svou složku. U každého dílu leží `.stl` pro slicer a `.step` pro CAD.", "",
         "**Chceš tisknout nebo objednávat? Ber jen ze složek `k_vyrobe`.** Nic z verzí v2 a vyšších zatím není vyzkoušené, výpočty jsou ve [výsledcích](../../docs/VYSLEDKY_2026-12.md).", "",
         "| Složka | Co v ní je |", "|---|---|"]
    L += [f"| **[{s}]({s}/README.md)** | {SECTIONS[s][1]} |" for s in used]
    L += ["", "## Podsložky", "", "| Podsložka | Význam |", "|---|---|"]
    L += [f"| `{k}/` | {note} |" for k, (_, note) in STATES.items()]
    warn = [(r, r["popis"].split("Pozor: ", 1)[1]) for r in ok if "Pozor: " in r["popis"]]
    if warn:
        L += ["", "## Na co si dát pozor", ""]
        L += [f"- [`{r['name']}`]({r['link']}): {t}" for r, t in warn]
    L += ["", "## Všechno k výrobě", "", "| Část rakety | Díl | Kusů |", "|---|---|---:|"]
    for s in used:
        for i, r in enumerate(by[s, "k_vyrobe"]):
            L.append(f"| {'' if i else f'**{SECTIONS[s][0]}**'} | [{r['name']}]({r['link']}) | {r['kusu'] or '?'} |")
    L += ["", "## Jak číst názvy", "",
          "- `_v1`, `_v2`, `_v3` je verze dílu. Díl bez čísla má jen jednu.",
          "- `_A` a `_B` jsou dva různé díly k sobě, `_1` a `_2` dva kusy jedné skupiny.",
          "- `_kus2` až `_kus4` jsou stejné díly na jiném místě sestavy.",
          "- `X` a `Y` jsou osy naklápění motoru.",
          "- Názvy jsou bez diakritiky a mezer.",
          "", "Díly jsou v souřadnicích sestavy (mm), otevřené najednou se složí zpátky. Mimo ně leží jen křidélko v2 s rozpěrkami, klapky `_poloha_tisku` a `_zkouska_z_plastu`, táhla a spojené klapky.",
          "", "## Nová verze dílu", "",
          "1. Soubory dej do `k_vyrobe` s vyšším číslem verze a starou verzi přesuň do `nepouzivat`.",
          f"2. Uprav cesty v [`{INDEX}`]({INDEX}). Je v něm i **starý název každého dílu**.",
          "3. Spusť `python3 tools/cad/prehled_dilu.py CAD/Daidalos_V2`, zkontroluje soubory a přepíše tyhle přehledy.",
          "", "Nový export celé sestavy (`tools/cad/step_parts.py`) dá díly podle CSV na stejná místa. "
          "Díl, který v CSV není, uloží do `00_nezarazene`. Když novou verzi překreslíš i do Fusion, přepiš v CSV cestu u jejího názvu z CADu, "
          "jinak by ji export uložil na místo staré verze. Údaje o objemu a kontrole jsou v [`parts.json`](parts.json)."]
    write(os.path.join(root, "README.md"), L)
    return problems


if __name__ == "__main__":
    if len(sys.argv) != 2 or not load(sys.argv[1]):
        sys.exit(__doc__)
    bad = build(sys.argv[1])
    print("\n".join(bad) or "V pořádku: každý díl je v CSV i na disku a STL nemají díry.")
    sys.exit(bool(bad))
