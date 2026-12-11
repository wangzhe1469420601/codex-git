"""Trace and minimally heal any invalid supplier solids before assembly export."""
import json
from cad_common import *
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.ShapeFix import ShapeFix_Shape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS

if __name__=='__main__':
    report=[]
    for key in ('gripper',):
        _,_,items=read_assembly(FILES[key])
        for i,item in enumerate(items):
            if BRepCheck_Analyzer(item['shape']).IsValid():continue
            fixer=ShapeFix_Shape(item['shape']);fixer.SetPrecision(1e-6);fixer.SetMaxTolerance(.001)
            fixer.Perform();shape=fixer.Shape()
            row={'source':key,'index':i,'name':item['name'],'original_valid':False,
                 'fixed_valid':BRepCheck_Analyzer(shape).IsValid(),'volume_before':volume(item['shape']),
                 'volume_after':volume(shape),'bounds_before':bounds(item['shape']),'bounds_after':bounds(shape)}
            report.append(row);print(json.dumps(row,ensure_ascii=True),flush=True)
    (ROOT/'supplier-shape-check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
