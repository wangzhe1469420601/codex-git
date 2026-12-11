"""STEP assembly utilities; no hardware I/O."""
from pathlib import Path
import json
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

SOURCE=Path('D:/codex/机械臂/官方CAD/微雪-RoArm-M2-Gripper-A-2026-12-11')
ROOT=Path(__file__).resolve().parent
WORK=ROOT/'work'
WORK.mkdir(exist_ok=True)
FILES={'arm':next(SOURCE.rglob('*TYPE-1*WRIST.step')),
       'original':next(SOURCE.rglob('*TYPE-0*Gripper.step')),
       'gripper':next(SOURCE.rglob('Gripper-A_*.step'))}

def name(label):
    attr=TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(),attr) else ''

def vec(p):return [p.X(),p.Y(),p.Z()]

def bounds(shape):
    box=Bnd_Box();BRepBndLib.AddOptimal_s(shape,box,False,False)
    return list(box.Get())

def volume(shape):
    props=GProp_GProps();BRepGProp.VolumeProperties_s(shape,props)
    return props.Mass()

def read_assembly(path):
    reader=STEPCAFControl_Reader();reader.SetNameMode(True);reader.SetColorMode(True)
    if int(reader.ReadFile(str(path)))!=1:raise ValueError('STEP read failed')
    doc=TDocStd_Document(TCollection_ExtendedString('assembly'))
    if not reader.Transfer(doc):raise ValueError('STEP transfer failed')
    tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=TDF_LabelSequence();tool.GetFreeShapes(roots)
    items=[]
    def visit(label,location,path):
        referred=TDF_Label()
        if tool.GetReferredShape_s(label,referred):
            location=location.Multiplied(tool.GetLocation_s(label));label=referred
        label_name=name(label);path=path+[label_name]
        children=TDF_LabelSequence()
        if tool.GetComponents_s(label,children,False):
            for i in range(1,children.Length()+1):visit(children.Value(i),location,path)
        else:
            shape=tool.GetShape_s(label).Moved(location)
            items.append({'name':label_name,'path':path,'shape':shape,'bounds':bounds(shape),'volume':volume(shape)})
    for i in range(1,roots.Length()+1):visit(roots.Value(i),TopLoc_Location(),[])
    return doc,tool,items

def export_inventory():
    for key in ('arm','gripper'):
        doc,tool,items=read_assembly(FILES[key])
        rows=[dict(index=i,**{k:v for k,v in item.items() if k!='shape'}) for i,item in enumerate(items)]
        (WORK/(key+'-inventory.json')).write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf8')
        for row in rows:
            if len(row['path'])<3 or any(x in row['name'] for x in ('Theta','金属舵盘','夹头底座')):
                print(json.dumps(dict(model=key,**row),ensure_ascii=True),flush=True)

if __name__=='__main__':export_inventory()
