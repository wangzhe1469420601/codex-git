"""Extract mating cylinders in located official assembly geometry."""
import json
from cad_common import read_assembly,FILES,WORK,vec
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder,GeomAbs_Plane
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS

def cylinders(shape):
    result=[];explorer=TopExp_Explorer(shape,TopAbs_FACE)
    while explorer.More():
        face=TopoDS.Face_s(explorer.Current());surface=BRepAdaptor_Surface(face)
        if surface.GetType()==GeomAbs_Cylinder:
            c=surface.Cylinder()
            if 1.4<=c.Radius()<=10:
                row={'radius':round(c.Radius(),5),'origin':[round(v,5) for v in vec(c.Location())],
                     'axis':[round(v,5) for v in vec(c.Axis().Direction())]}
                if row not in result:result.append(row)
        explorer.Next()
    return result

if __name__=='__main__':
    output={}
    for key in ('arm','gripper'):
        doc,tool,items=read_assembly(FILES[key]);selected=[]
        for i,item in enumerate(items):
            wanted=(key=='gripper' and 'Theta' in item['name']) or (key=='arm' and i in (4,5,562,563))
            if wanted:
                row={'index':i,'name':item['name'],'bounds':item['bounds'],'cylinders':cylinders(item['shape'])}
                selected.append(row);print(json.dumps(dict(model=key,**row),ensure_ascii=True),flush=True)
        output[key]=selected
    (WORK/'interfaces.json').write_text(json.dumps(output,ensure_ascii=False,indent=2),encoding='utf8')
