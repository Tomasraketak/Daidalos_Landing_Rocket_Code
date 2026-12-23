import sys, os, re, json, unicodedata, collections
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy

src, out = sys.argv[1], sys.argv[2]
os.makedirs(out+"/step", exist_ok=True); os.makedirs(out+"/stl", exist_ok=True)
doc=TDocStd_Document(TCollection_ExtendedString("doc"))
r=STEPCAFControl_Reader(); r.SetNameMode(True)
r.ReadFile(src); r.Transfer(doc)
tr=r.Reader().WS().TransferReader()
st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def lname(l):
    a=TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else ""
def solids(sh):
    ex=TopExp_Explorer(sh,TopAbs_SOLID); res=[]
    while ex.More(): res.append(TopoDS.Solid_s(ex.Current())); ex.Next()
    return res
def entname(s):
    e=tr.EntityFromShapeResult(s.Located(TopLoc_Location()),1)
    if e is None: e=tr.EntityFromShapeResult(s,1)
    try: return e.Name().ToCString().strip()
    except Exception: return ""
def vol(sh):
    g=GProp_GProps(); BRepGProp.VolumeProperties_s(sh,g); return g.Mass()

parts=[]  # (name, shape, group)
def comp(shs):
    c=TopoDS_Compound(); b=BRep_Builder(); b.MakeCompound(c)
    for s in shs: b.Add(c,s)
    return c
def walk(l, loc):
    ref=TDF_Label(); tgt=l
    if st.IsReference_s(l):
        st.GetReferredShape_s(l,ref); tgt=ref
        loc=loc.Multiplied(st.GetLocation_s(l))
    nm=lname(tgt)
    if st.IsAssembly_s(tgt):
        if nm.startswith("3D_Anchor-PCB"):
            parts.append((nm, st.GetShape_s(tgt).Moved(loc), "elektronika")); return
        cs=TDF_LabelSequence(); st.GetComponents_s(tgt,cs)
        for i in range(1,cs.Length()+1): walk(cs.Value(i),loc)
        return
    sh=st.GetShape_s(tgt).Moved(loc)
    sl=solids(sh)
    if nm in ("Spur Gear 12 teeth","T25 Horn"):
        parts.append((nm, sh, "nakupovane/standardni")); return
    if nm.startswith("Landing legs"):
        # group identical bodies by volume
        groups=collections.OrderedDict()
        for s in sl:
            v=round(vol(s)); groups.setdefault(v,[]).append(s)
        for gi,(v,ss) in enumerate(groups.items(),1):
            for k,s in enumerate(ss,1):
                parts.append((f"Landing legs v25 - dil {chr(64+gi)} ({k})", s, "nohy"))
        return
    for i,s in enumerate(sl):
        n=entname(s) or f"{nm} body{i}"
        if vol(s)<1.0 and n=="Ariadna Dveře": continue  # degenerate sliver
        parts.append((n, s, "trup a mechanika"))
fs=TDF_LabelSequence(); st.GetFreeShapes(fs)
for i in range(1,fs.Length()+1):
    l=fs.Value(i)
    cs=TDF_LabelSequence(); st.GetComponents_s(l,cs)
    for j in range(1,cs.Length()+1): walk(cs.Value(j),TopLoc_Location())

def slug(n):
    n=unicodedata.normalize("NFKD",n).encode("ascii","ignore").decode()
    n=re.sub(r"[()]","",n); n=re.sub(r"[^A-Za-z0-9]+","_",n).strip("_")
    return n
used=collections.Counter(); rows=[]
Interface_Static.SetCVal_s("write.step.schema","AP214")
for name,sh,grp in parts:
    s=slug(name); used[s]+=1
    if used[s]>1: s=f"{s}_{used[s]}"
    w=STEPControl_Writer()
    Interface_Static.SetCVal_s("write.step.product.name",name)
    w.Transfer(sh,STEPControl_AsIs); w.Write(f"{out}/step/{s}.step")
    m=BRepBuilderAPI_Copy(sh).Shape()
    BRepMesh_IncrementalMesh(m,0.05,False,0.35,True)
    sw=StlAPI_Writer(); sw.ASCIIMode=False; sw.Write(m,f"{out}/stl/{s}.stl")
    b=Bnd_Box(); BRepBndLib.Add_s(sh,b); x0,y0,z0,x1,y1,z1=b.Get()
    rows.append(dict(file=s,name=name,group=grp,vol_cm3=round(vol(sh)/1000,2),size_mm=[round(x1-x0,1),round(y1-y0,1),round(z1-z0,1)]))
    print(s,flush=True)
json.dump(rows,open(out+"/parts.json","w"),ensure_ascii=False,indent=1)
print(len(rows))
