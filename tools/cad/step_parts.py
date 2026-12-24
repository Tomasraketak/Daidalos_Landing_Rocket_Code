#!/usr/bin/env python3
"""Split an assembly STEP into one STEP + one checked STL per part.

    pip install cadquery-ocp gmsh numpy        # gmsh also needs: apt install libglu1-mesa libxft2 libxinerama1 libxcursor1
    python3 tools/cad/step_parts.py rocket.step CAD/Daidalos_V2

Writes step/, stl/, parts.json and README.md; prints only a short summary (details
are in parts.json). Parts keep their assembly coordinates.

The STEP is read once, then parts are handled in parallel, biggest first. Each STL is
meshed by OpenCascade and checked (no open edges, volume matches the CAD). Where that
fails the settings are varied, and as a last resort the part is meshed by gmsh with a
size derived from local curvature, so the chord error stays near --tol.
"""
import argparse, collections, contextlib, json, math, multiprocessing as mp, os, re, sys, time, unicodedata
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

PARTS, OPT = [], None          # inherited by the forked workers


@contextlib.contextmanager
def quiet():
    """OpenCascade prints from C++, so silence the file descriptor itself."""
    sys.stdout.flush()
    keep, null = os.dup(1), os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    try:
        yield
    finally:
        os.dup2(keep, 1); os.close(keep); os.close(null)


def explore(shape, kind):
    ex = TopExp_Explorer(shape, kind)
    while ex.More():
        yield ex.Current()
        ex.Next()


def volume(shape):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, g)
    return g.Mass()


def area(shape):
    g = GProp_GProps(); BRepGProp.SurfaceProperties_s(shape, g)
    return g.Mass()


def slug(name):
    s = unicodedata.normalize("NFKD", name).encode("ascii", "ignore").decode()
    return re.sub(r"[^A-Za-z0-9]+", "_", re.sub(r"[()]", "", s)).strip("_") or "dil"


# ---------------------------------------------------------------- reading
def read_parts(path, merge, min_volume):
    """-> [(name, shape, group)], [names of skipped slivers]"""
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader(); rd.SetNameMode(True)
    if rd.ReadFile(path) != IFSelect_RetDone or not rd.Transfer(doc):
        sys.exit(f"cannot read {path}")
    transfer = rd.Reader().WS().TransferReader()
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    parts, skipped = [], []

    def label_name(l):
        a = TDataStd_Name()
        n = a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else ""
        return "" if n in ("COMPOUND", "SOLID") or n.startswith("=>") else n.strip()

    def body_name(solid):           # Fusion body names live only on the BREP entity
        e = transfer.EntityFromShapeResult(solid.Located(TopLoc_Location()), 1) \
            or transfer.EntityFromShapeResult(solid, 1)
        try:
            return e.Name().ToCString().strip()
        except AttributeError:
            return ""

    def walk(label, loc):
        target = label
        if st.IsReference_s(label):
            target = TDF_Label(); st.GetReferredShape_s(label, target)
            loc = loc.Multiplied(st.GetLocation_s(label))
        name = label_name(target)
        whole = bool(name and merge.search(name))
        if st.IsAssembly_s(target) and not whole:
            seq = TDF_LabelSequence(); st.GetComponents_s(target, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc)
            return
        shape = st.GetShape_s(target).Moved(loc)
        solids = list(explore(shape, TopAbs_SOLID))
        if whole or (name and len(solids) == 1):
            parts.append((name, shape, "Samostatné komponenty"))
            return
        unnamed = collections.OrderedDict()   # equal bodies share a letter
        for s in solids:
            v, n = volume(s), body_name(s)
            if v < min_volume:
                skipped.append(n or name or "?")
            elif n:
                parts.append((n, s, name or "Hlavní sestava"))
            else:
                unnamed.setdefault(round(v), []).append(s)
        for i, same in enumerate(unnamed.values()):
            letter = chr(65 + i) if i < 26 else f"Z{i - 25}"
            for k, s in enumerate(same, 1):
                parts.append((f"{name or 'Bez názvu'} - dil {letter} ({k})", s, name or "Hlavní sestava"))

    seq = TDF_LabelSequence(); st.GetFreeShapes(seq)
    for i in range(1, seq.Length() + 1):
        walk(seq.Value(i), TopLoc_Location())
    return parts, skipped


# ---------------------------------------------------------------- STL
STL = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


def check_stl(path):
    """-> (triangles, open edges, volume mm3, corner array)"""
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


def occ_mesh(shape, path, tol, ang):
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, tol, False, ang, False)
    w = StlAPI_Writer(); w.ASCIIMode = False
    w.Write(shape, path)


def sliver_patches(pts, t, max_area=0.01):
    """Triangles closing holes of practically no area (mm2); real holes stay open."""
    e = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]])
    have = collections.Counter(map(tuple, e.tolist()))
    nxt = {b: a for (a, b), n in have.items() if n > have.get((b, a), 0)}   # hole runs backwards
    new = []
    while nxt:
        start, b = nxt.popitem(); loop = [start]
        while b != start and b in nxt:
            loop.append(b); b = nxt.pop(b)
        if b != start or len(loop) < 3:
            continue
        fan = np.array([[loop[0], loop[i], loop[i + 1]] for i in range(1, len(loop) - 1)])
        p = pts[fan].astype(np.float64)
        if np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1).sum() / 2 < max_area:
            new.append(fan)
    return np.concatenate(new) if new else np.zeros((0, 3), t.dtype)


def weld_mesh(shape, path, tol, ang, eps=0.002):
    """Close hairline gaps left by degenerate faces: snap corners closer than eps together."""
    occ_mesh(shape, path, tol, ang)
    v = np.fromfile(path, STL, offset=84)["v"]
    pts, idx = np.unique(v.reshape(-1, 3), axis=0, return_inverse=True)
    root = np.arange(len(pts))
    order = np.argsort(pts[:, 0], kind="stable"); x = pts[order, 0]
    for step in range(1, len(pts)):
        near = np.flatnonzero(x[step:] - x[:-step] < eps)
        if not len(near):
            break
        a, b = order[near], order[near + step]
        hit = np.linalg.norm(pts[a] - pts[b], axis=1) < eps
        for i, j in zip(a[hit], b[hit]):
            while root[i] != i: i = root[i]
            while root[j] != j: j = root[j]
            root[max(i, j)] = min(i, j)
    while (root != root[root]).any():
        root = root[root]
    t = root[idx.reshape(-1, 3)]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 2] != t[:, 0])]
    t = np.concatenate([t, sliver_patches(pts, t)])
    out = np.zeros(len(t), STL); out["v"] = pts[t]
    n = np.cross(out["v"][:, 1] - out["v"][:, 0], out["v"][:, 2] - out["v"][:, 0])
    out["n"] = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
    with open(path, "wb") as f:
        f.write(b"welded".ljust(80)); f.write(np.uint32(len(t)).tobytes()); f.write(out.tobytes())


def gmsh_mesh(step, path, tol):
    import gmsh
    n = 24
    gmsh.initialize(interruptible=False)
    try:
        for k, v in {"General.Terminal": 0, "General.NumThreads": 1, "Mesh.Binary": 1,
                     "Mesh.MeshSizeFromCurvature": n, "Mesh.MeshSizeMax": 1e6}.items():
            gmsh.option.setNumber(k, v)
        gmsh.model.occ.importShapes(step); gmsh.model.occ.synchronize()
        # gmsh proposes lc = 2*pi*r/n; turn it into the edge whose sagitta is tol
        gmsh.model.mesh.setSizeCallback(
            lambda dim, tag, x, y, z, lc: min(12.0, max(0.1, math.sqrt(6 * tol * lc * n / (2 * math.pi)))))
        gmsh.model.mesh.generate(2)
        gmsh.write(path)
    finally:
        gmsh.finalize()


def deviation(shape, tri, samples=60):
    """Largest distance from the middles of the biggest triangles to the CAD surface."""
    big = np.argsort(-np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1))
    pick = np.concatenate([big[:samples // 2], big[::max(1, len(big) // (samples // 2))]])
    shells = list(explore(shape, TopAbs_SHELL))
    worst = 0.0
    for p in tri[pick].mean(1):
        vx = BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, p))).Vertex()
        worst = max(worst, min(BRepExtrema_DistShapeShape(vx, s).Value() for s in shells))
    return worst


def make_stl(shape, step, path, vol, tol, ang):
    limit = area(shape) * tol + 0.5          # most volume a tol-thick skin can hold
    best = None

    def attempt(how, build):
        nonlocal best
        tmp = path + ".tmp.stl"
        try:
            build(tmp); n, holes, v, tri = check_stl(tmp)
        except Exception as e:
            return False if best else bool(print(f"{path}: {how}: {e}", file=sys.stderr))
        score = (holes > 0 or abs(v - vol) > limit, holes, abs(v - vol))
        if best is None or score < best[0]:
            os.replace(tmp, path)
            best = (score, dict(mesh=how, triangles=n, open_edges=holes, stl_cm3=round(v / 1000, 3)), tri)
        else:
            os.remove(tmp)
        return not best[0][0]

    for t, a in ((1, 1), (.8, .85), (.6, 1), (1, 1.45)):
        if attempt("occ" if (t, a) == (1, 1) else f"occ x{t}/{a}",
                   lambda p: occ_mesh(shape, p, tol * t, ang * a)):
            break
    else:
        attempt("occ+weld", lambda p: weld_mesh(shape, p, tol, ang)) or \
            attempt("gmsh", lambda p: gmsh_mesh(step, p, tol))
    if best is None:
        return dict(mesh="failed", ok=False)
    if best[1]["mesh"] == "gmsh":
        best[1]["deviation_mm"] = round(deviation(shape, best[2]), 3)
    return dict(best[1], ok=not best[0][0] and best[1].get("deviation_mm", 0) <= 2 * tol)


def freeze_header(path, name):
    """Fixed timestamp and no per-process counter in the product name, so an unchanged
    part gives an identical file in git."""
    with open(path, "rb") as f:
        data = f.read()
    head, rest = data[:4000], data[4000:]
    n = name.encode()
    head = re.sub(rb"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'", b"'2000-01-01T00:00:00'", head, count=1)
    quoted = rb"'" + re.escape(n) + rb"(?: \d+)?'\s*"
    head = re.sub(rb"PRODUCT\(\s*" + quoted + rb",\s*" + quoted + rb",\s*'',\s*",
                  b"PRODUCT('" + n + b"',\n  '" + n + b"','',", head, count=1)
    with open(path, "wb") as f:
        f.write(head + rest)


def export(i):
    t = time.time()
    file, name, shape, group = PARTS[i]
    step, stl = (f"{OPT.out}/{k}/{file}.{k}" for k in ("step", "stl"))
    with quiet():
        w = STEPControl_Writer()
        Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
        Interface_Static.SetCVal_s("write.step.product.name", file)
        w.Transfer(shape, STEPControl_AsIs)
        wrote = w.Write(step) == IFSelect_RetDone
        if wrote:
            freeze_header(step, file)
        vol = volume(shape)
        b = Bnd_Box(); BRepBndLib.AddOptimal_s(shape, b, False, False)
        x0, y0, z0, x1, y1, z1 = b.Get()
        row = dict(file=file, name=name, group=group, vol_cm3=round(vol / 1000, 3),
                   size_mm=[round(x1 - x0, 1), round(y1 - y0, 1), round(z1 - z0, 1)])
        row.update(make_stl(shape, step, stl, vol, OPT.tol, OPT.angle))
    row["ok"] = row["ok"] and wrote
    row["seconds"] = round(time.time() - t, 1)
    return i, row


# ---------------------------------------------------------------- output
def write_readme(rows, skipped):
    bad = [r for r in rows if not r["ok"]]
    L = [f"# {os.path.basename(os.path.normpath(OPT.out))} – jednotlivé díly (STEP + STL)", "",
         f"{len(rows)} dílů z `{os.path.basename(OPT.step)}`, vytvořil `tools/cad/step_parts.py`.", "",
         f"- `step/` – přesná geometrie pro CAD, `stl/` – síť pro slicer (cílová odchylka {OPT.tol} mm).",
         "- Díly jsou v souřadnicích sestavy (mm): otevřené najednou se složí zpátky, ve sliceru je polož na podložku.",
         "- Názvy jsou z CADu bez diakritiky. Nepojmenovaná tělesa mají písmeno podle tvaru, stejné kusy stejné písmeno.",
         "- `parts.json` – objem, rozměry a výsledek kontroly každého STL."]
    if skipped:
        L.append(f"- Vynechaná tělesa s téměř nulovým objemem: {', '.join(skipped)}.")
    L.append("- Kontrola STL (bez děr, objem sedí s CADem): " + ("všechny v pořádku." if not bad else
             "neprošly " + ", ".join(f"`{r['file']}`" for r in bad) + "; ostatní v pořádku."))
    if os.path.exists(f"{OPT.out}/upravy/README.md"):
        L.append("- **Upravené díly**, které v CADu sestavy ještě nejsou, jsou v [`upravy/`](upravy/README.md).")
    for g in dict.fromkeys(r["group"] for r in rows):
        L += ["", f"## {g}", "", "| Soubor | Název v CADu | Objem [cm³] | Rozměry X×Y×Z [mm] |", "|---|---|---:|---|"]
        L += [f"| `{r['file']}` | {r['name'].replace('|', '/')} | {r['vol_cm3']:.2f} | "
              + " × ".join(f"{s:.1f}" for s in r["size_mm"]) + " |" for r in rows if r["group"] == g]
    with open(f"{OPT.out}/README.md", "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


def main():
    global OPT
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step"); ap.add_argument("out")
    ap.add_argument("--tol", type=float, default=0.05, help="STL chord error, mm")
    ap.add_argument("--angle", type=float, default=0.35, help="STL angular step, rad")
    ap.add_argument("--merge", default="PCB|Gear", help="components exported as one file (regex)")
    ap.add_argument("--only", help="export just the parts whose file name matches (regex)")
    ap.add_argument("--min-volume", type=float, default=1.0, help="skip slivers below this, mm3")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    OPT = ap.parse_args()
    t0 = time.time()
    with quiet():
        parts, skipped = read_parts(OPT.step, re.compile(OPT.merge, re.I), OPT.min_volume)
    used = set()
    for name, shape, group in parts:
        base = f = slug(name); k = 1
        while f.lower() in used:            # Windows file names ignore case
            k += 1; f = f"{base}_{k}"
        used.add(f.lower()); PARTS.append((f, name, shape, group))
    if OPT.only:
        PARTS[:] = [p for p in PARTS if re.search(OPT.only, p[0], re.I)]
    if not PARTS:
        sys.exit("no parts")
    t1 = time.time()
    for k in ("step", "stl"):
        os.makedirs(f"{OPT.out}/{k}", exist_ok=True)
    order = sorted(range(len(PARTS)), key=lambda i: -sum(1 for _ in explore(PARTS[i][2], TopAbs_FACE)))
    with mp.get_context("fork").Pool(OPT.jobs) as pool:
        rows = [r for _, r in sorted(pool.imap_unordered(export, order, chunksize=1))]
    if not OPT.only:                        # a partial run must not replace the full list
        index = f"{OPT.out}/parts.json"
        if os.path.exists(index):           # drop only files an earlier run listed
            with open(index, encoding="utf-8") as f:
                for old in {r["file"] for r in json.load(f)} - {r["file"] for r in rows}:
                    for k in ("step", "stl"):
                        with contextlib.suppress(FileNotFoundError):
                            os.remove(f"{OPT.out}/{k}/{old}.{k}")
        with open(index, "w", encoding="utf-8") as f:
            json.dump([{k: v for k, v in r.items() if k != "seconds"} for r in rows], f, ensure_ascii=False, indent=1)
        write_readme(rows, skipped)
    sizes = {k: [os.path.getsize(f"{OPT.out}/{k}/{r['file']}.{k}") for r in rows
                 if os.path.exists(f"{OPT.out}/{k}/{r['file']}.{k}")] for k in ("step", "stl")}
    bad = [r for r in rows if not r["ok"]]
    print(f"{len(rows)} parts in {time.time() - t0:.0f} s (read {t1 - t0:.0f} s); "
          + ", ".join(f"{k} {sum(s) / 1e6:.0f} MB (max {max(s, default=0) / 1e6:.0f})" for k, s in sizes.items()))
    print("skipped slivers:", ", ".join(skipped) or "none")
    print("meshed another way:", ", ".join(f"{r['file']} [{r['mesh']}]" for r in rows if r["mesh"] != "occ") or "none")
    print("slowest:", ", ".join(f"{r['file']} {r['seconds']} s" for r in sorted(rows, key=lambda r: -r["seconds"])[:4]))
    for r in bad:
        print("CHECK FAILED", {k: r.get(k) for k in ("file", "mesh", "open_edges", "vol_cm3", "stl_cm3", "deviation_mm")})
    if max(sizes["step"] + sizes["stl"], default=0) > 95e6:
        print("WARNING: a file is near GitHub's 100 MB limit")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
