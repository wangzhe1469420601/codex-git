"""Build a nominal hole-aligned Gripper-A retrofit from supplier STEP solids."""
import json,math,hashlib
from pathlib import Path
from cad_common import *
from inspect_interface import cylinders
from OCP.gp import gp_Trsf,gp_Ax1,gp_Pnt,gp_Dir,gp_Vec
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.Quantity import Quantity_Color,Quantity_TOC_RGB
from OCP.XCAFDoc import XCAFDoc_ColorGen
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace
from OCP.gp import gp_Ax2
from OCP.ShapeFix import ShapeFix_Shape

DELIVERY=ROOT/'delivery';DELIVERY.mkdir(exist_ok=True)

def compound(shapes):
    c=TopoDS_Compound();builder=BRep_Builder();builder.MakeCompound(c)
    for shape in shapes:builder.Add(c,shape)
    return c

def transform(shape,t):return BRepBuilderAPI_Transform(shape,t,True).Shape()

def overlaps(a,b):return all(a[i]<b[i+3]-1e-6 and b[i]<a[i+3]-1e-6 for i in range(3))

def visible_screw_heads(centre,outer_y,direction=1):
    """Four head envelopes per side; no unmeasured shank/thread length."""
    heads=[]
    for dx,dz in ((7,0),(0,7),(-7,0),(0,-7)):
        x,z=centre[0]+dx,centre[2]+dz
        body=BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,outer_y,z),gp_Dir(0,direction,0)),2.75,3.1).Shape()
        polygon=BRepBuilderAPI_MakePolygon()
        for i in range(6):
            angle=math.tau*i/6
            polygon.Add(gp_Pnt(x+1.5*math.cos(angle),outer_y+direction*1.5,z+1.5*math.sin(angle)))
        polygon.Close()
        socket=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon.Wire()).Face(),gp_Vec(0,direction*1.7,0)).Shape()
        heads.append(BRepAlgoAPI_Cut(body,socket).Shape())
    return compound(heads)

def save_step(parts,path):
    doc=TDocStd_Document(TCollection_ExtendedString('assembly'))
    st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());ct=XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    root=st.NewShape();TDataStd_Name.Set_s(root,TCollection_ExtendedString('RoArm-M2-S with Gripper-A - nominal retrofit'))
    for title,shape,color in parts:
        definition=st.AddShape(shape,False)
        TDataStd_Name.Set_s(definition,TCollection_ExtendedString(title))
        ct.SetColor(definition,Quantity_Color(*color,Quantity_TOC_RGB),XCAFDoc_ColorGen)
        instance=st.AddComponent(root,definition,TopLoc_Location())
        TDataStd_Name.Set_s(instance,TCollection_ExtendedString(title))
    st.UpdateAssemblies()
    writer=STEPCAFControl_Writer();writer.SetNameMode(True);writer.SetColorMode(True)
    assert writer.Transfer(doc,STEPControl_AsIs)
    assert int(writer.Write(str(path)))==1

def save_stl(shape,name):
    BRepMesh_IncrementalMesh(shape,.3,False,.35,True).Perform()
    w=StlAPI_Writer();w.ASCIIMode=False
    assert w.Write(shape,str(WORK/(name+'.stl')))

def main():
    _,_,arm=read_assembly(FILES['arm']);_,_,grip=read_assembly(FILES['gripper'])
    repairs=[];supplier_warnings=[]
    for item in grip:
        if BRepCheck_Analyzer(item['shape']).IsValid():continue
        before_bounds=bounds(item['shape']);before_volume=volume(item['shape'])
        fixer=ShapeFix_Shape(item['shape']);fixer.SetPrecision(1e-6);fixer.SetMaxTolerance(.001);fixer.Perform()
        fixed=fixer.Shape()
        if not BRepCheck_Analyzer(fixed).IsValid():
            supplier_warnings.append({'name':item['name'],'status':'preserved_supplier_topology_warning',
                'reason':'BRepCheck_SubshapeNotInShape on servo housing; original surfaces and dimensions retained',
                'automatic_shape_fix_succeeded':False})
            continue
        assert max(abs(a-b) for a,b in zip(before_bounds,bounds(fixed)))<.001
        repairs.append({'name':item['name'],'before_volume_mm3':before_volume,'after_volume_mm3':volume(fixed),
                        'bounds_change_max_mm':max(abs(a-b) for a,b in zip(before_bounds,bounds(fixed))),
                        'method':'OpenCascade ShapeFix_Shape, precision 1e-6, max tolerance .001 mm'})
        item['shape']=fixed
    bracket=next(item for item in grip if 'Theta' in item['name'])
    gc=[c for c in cylinders(bracket['shape']) if abs(c['radius']-5.4)<1e-5 and abs(c['axis'][0])>.99]
    assert len(gc)==2
    active_ear=max(gc,key=lambda c:c['origin'][0]);passive_ear=min(gc,key=lambda c:c['origin'][0])
    driven=arm[562];passive=arm[563]
    assert '驱动' in driven['name'] and '从动' in passive['name']
    centre=[(driven['bounds'][0]+driven['bounds'][3])/2,
            (driven['bounds'][1]+passive['bounds'][4])/2,
            (driven['bounds'][2]+driven['bounds'][5])/2]
    # Rotate +source Y forward to +arm X, source X to -arm Y.
    t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(),gp_Dir(0,0,1)),-math.pi/2)
    shift=[centre[0]-active_ear['origin'][1],driven['bounds'][1]+active_ear['origin'][0],centre[2]-active_ear['origin'][2]]
    t.SetTranslationPart(gp_Vec(*shift))
    mapped=[dict(item,shape=transform(item['shape'],t)) for item in grip]
    for item in mapped:item['bounds']=bounds(item['shape'])
    # Old fork's four peripheral screw holes are clocked 45 degrees relative to
    # the Gripper-A ear pattern. Rotate the retained output horns, not the body.
    clock=gp_Trsf();clock.SetRotation(gp_Ax1(gp_Pnt(*centre),gp_Dir(0,1,0)),math.pi/4)
    horns=[transform(driven['shape'],clock),transform(passive['shape'],clock)]
    # Remove old output fork and its eight peripheral M3 screws. Retain central
    # output-shaft screw and all fixed housing/support parts. Ear screws use
    # cosmetic heads, not an invented validated shank/thread length.
    removed={4,625,626,628,629,630,631,632,633}
    assert '活动侧' in arm[4]['name']
    assert all('M3x4' in arm[i]['name'] for i in removed if i!=4)
    retained=[item for i,item in enumerate(arm) if i not in removed and i not in (562,563)]
    arm_shape=compound([item['shape'] for item in retained])
    horn_shape=compound(horns);grip_shape=compound([item['shape'] for item in mapped])
    near=[item for item in retained if item['bounds'][3]>210 and item['bounds'][5]>260]
    near_shape=compound([item['shape'] for item in near])
    parts=[('01_Retained_arm_with_base',arm_shape,(.25,.31,.38)),
           ('02_Retained_wrist_output_horns_clocked_45deg',horn_shape,(.93,.65,.22)),
           ('03_Gripper-A_original_67_solid_instances',grip_shape,(.05,.50,.67))]
    print('Checking new-tool contact against retained wrist...',flush=True)
    hits=[];tested=0
    for gi,g in enumerate(mapped):
        for ai,a in enumerate(near+[
                dict(name='clocked_drive_horn',shape=horns[0],bounds=bounds(horns[0])),
                dict(name='clocked_passive_horn',shape=horns[1],bounds=bounds(horns[1]))]):
            if not overlaps(g['bounds'],a['bounds']):continue
            tested+=1
            common=BRepAlgoAPI_Common(g['shape'],a['shape']);common.Build()
            if not common.IsDone():raise ValueError('Boolean intersection failed')
            v=abs(volume(common.Shape()))
            if v>1e-3:hits.append({'gripper_index':gi,'gripper':g['name'],'arm':a['name'],'volume_mm3':v})
    print(json.dumps({'tested_pairs':tested,'intersections':hits},ensure_ascii=True),flush=True)
    assert not hits,'New tool has solid interference with retained wrist'
    horn_checks=[]
    for idx,(original,rotated) in enumerate(zip((driven,passive),horns)):
        for item in near:
            if not overlaps(bounds(rotated),item['bounds']):continue
            before=BRepAlgoAPI_Common(original['shape'],item['shape']);before.Build()
            after=BRepAlgoAPI_Common(rotated,item['shape']);after.Build()
            assert before.IsDone() and after.IsDone()
            a,b=abs(volume(before.Shape())),abs(volume(after.Shape()))
            horn_checks.append({'horn':idx,'part':item['name'],'source_overlap_mm3':a,'new_overlap_mm3':b})
            assert b-a<.01,'Horn clocking introduced an interference'
    # Compare the old fork screw pattern after clocking with the new ear holes.
    fork_holes=[c for c in cylinders(arm[4]['shape']) if c['radius']==1.6 and abs(c['axis'][1])>.99
                and abs(c['origin'][0]-centre[0])<8 and abs(c['origin'][2]-centre[2])<8]
    new_holes=[c for c in cylinders(mapped[grip.index(bracket)]['shape'])
               if c['radius']==1.6 and abs(c['axis'][1])>.99]
    residuals=[]
    for hole in fork_holes:
        point=gp_Pnt(*hole['origin']);point.Transform(clock)
        residuals.append(min(math.hypot(point.X()-c['origin'][0],point.Z()-c['origin'][2]) for c in new_holes))
    assert len(residuals)==8 and max(residuals)<.001
    outer=compound([part[1] for part in parts])
    actual_bracket=mapped[grip.index(bracket)]['shape']
    nominal_passive_inner=-passive_ear['origin'][0]+shift[1]
    gap=nominal_passive_inner-passive['bounds'][4]
    fasteners=compound([visible_screw_heads(centre,nominal_passive_inner+1.5,1),
                        visible_screw_heads(centre,driven['bounds'][1]-1.5,-1)])
    parts.append(('04_User_confirmed_8_screw_heads_only_no_thread_length',fasteners,(.15,.17,.19)))
    report={'date':'2026-12-11','units':'mm','configuration':'wrist conversion + independent Gripper-A',
            'pose':'nominal CAD mounting pose, not measured HOME',
            'source_sha256':{k:hashlib.sha256(p.read_bytes()).hexdigest() for k,p in FILES.items()},
            'rotation_source_to_arm_deg':[0,0,-90],'translation_source_to_arm_mm':shift,
            'wrist_axis_point_source_cad_mm':centre,'wrist_axis_direction':[0,1,0],
            'output_horn_clocking_deg':45,'active_side_inner_face_contact':True,
            'nominal_passive_side_gap_mm':gap,'gap_is_not_a_prescribed_spacer':True,
            'ear_plate_thickness_mm':1.5,'ear_inner_spacing_mm':active_ear['origin'][0]-passive_ear['origin'][0],
            'ear_small_hole_diameter_mm':3.2,'ear_centre_hole_diameter_mm':10.8,
            'bolt_circle_diameter_mm':14.,'adjacent_hole_pitch_mm':math.sqrt(98),
            'removed_source_instances':[{'index':i,'name':arm[i]['name']} for i in sorted(removed)],
            'retained_arm_instance_count':len(retained)+2,'gripper_instance_count':len(mapped),
            'new_interface_screws_modeled':False,'interface_peripheral_screw_positions':8,
            'static_intersection_pairs_tested':tested,'static_intersections':hits,
            'rotated_horn_checks':horn_checks,'peripheral_hole_axis_residual_mm':residuals,
            'photo_evidence':'Photo shows one side with four peripheral heads; user explicitly confirms the opposite side is identical',
            'screw_heads_modeled':8,'screw_shanks_and_threads_modeled':False,'supplier_topology_repairs':repairs,
            'supplier_topology_warnings':supplier_warnings,
            'assembly_bounds_source_cad_mm':bounds(outer),'gripper_bounds_source_cad_mm':bounds(grip_shape),
            'physical_installation_angle_verified':False,'physical_home_verified':False,
            'dynamic_clearance_checked':False,'hardware_access':False}
    for name,shape in [('arm',arm_shape),('horns',horn_shape),('gripper',grip_shape),
                       ('wrist',near_shape),('bracket',actual_bracket),('removed_fork',arm[4]['shape']),('fasteners',fasteners)]:
        save_stl(shape,name)
    save_step(parts,DELIVERY/'RoArm-M2-S_Gripper-A_带基座总装.step')
    save_step([('Retained_wrist',near_shape,(.25,.31,.38)),*parts[1:]],DELIVERY/'RoArm-M2-S_Gripper-A_末端连接详图.step')
    (ROOT/'assembly-verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print(json.dumps(report,ensure_ascii=True),flush=True)

if __name__=='__main__':main()
