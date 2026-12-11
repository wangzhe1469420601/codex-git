"""Offscreen VTK drawings from the actual exported CAD triangulation."""
import json
from pathlib import Path
import vtk
from cad_common import ROOT,WORK

OUT=ROOT/'delivery';OUT.mkdir(exist_ok=True)
COLORS={'arm':(.26,.32,.39),'wrist':(.26,.32,.39),'horns':(.95,.62,.17),
        'gripper':(.04,.49,.64),'bracket':(.04,.49,.64),'removed_fork':(.75,.29,.25),'fasteners':(.15,.17,.19)}

def actor(name,offset=(0,0,0)):
    reader=vtk.vtkSTLReader();reader.SetFileName(str(WORK/(name+'.stl')));reader.Update()
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(reader.GetOutputPort())
    item=vtk.vtkActor();item.SetMapper(mapper);item.SetPosition(*offset)
    prop=item.GetProperty();prop.SetColor(*COLORS[name]);prop.SetAmbient(.35);prop.SetDiffuse(.65)
    prop.SetSpecular(.18);prop.SetSpecularPower(28)
    return item

def render(name,objects,direction,up=(0,0,1),size=(1600,1200),points=None):
    ren=vtk.vtkRenderer();ren.SetBackground(1,1,1)
    for key,offset in objects:ren.AddActor(actor(key,offset))
    window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(*size);window.SetMultiSamples(8)
    window.AddRenderer(ren);ren.ResetCamera();cam=ren.GetActiveCamera();centre=cam.GetFocalPoint()
    cam.SetPosition(*[a+b for a,b in zip(centre,direction)]);cam.SetViewUp(*up)
    cam.ParallelProjectionOn();ren.ResetCamera();cam.Zoom(1.08);ren.ResetCameraClippingRange();window.Render()
    image=vtk.vtkWindowToImageFilter();image.SetInput(window);image.Update()
    writer=vtk.vtkPNGWriter();writer.SetFileName(str(WORK/(name+'.png')));writer.SetInputConnection(image.GetOutputPort());writer.Write()
    projections={}
    for label,point in (points or {}).items():
        ren.SetWorldPoint(*point,1.);ren.WorldToDisplay();x,y,z=ren.GetDisplayPoint()
        projections[label]=[x/size[0],y/size[1]]
    window.Finalize()
    return {'image':name+'.png','projection':projections}

def main():
    whole=[(key,(0,0,0)) for key in ('arm','horns','gripper','fasteners')]
    near=[(key,(0,0,0)) for key in ('wrist','horns','gripper','fasteners')]
    report=json.loads((ROOT/'assembly-verification.json').read_text(encoding='utf8'))
    wrist=report['wrist_axis_point_source_cad_mm']
    points={'wrist':wrist,'gripper':[340,-39,286],'base':[22,-38,0]}
    views={}
    views['overall_iso']=render('overall_iso',whole,(850,-1150,680),points=points)
    views['overall_side']=render('overall_side',whole,(0,-1000,0),size=(1300,1450),points=points)
    views['overall_front']=render('overall_front',whole,(1000,0,0),size=(1000,1450))
    views['overall_top']=render('overall_top',whole,(0,0,1000),up=(0,1,0),size=(1600,750))
    views['connection_iso']=render('connection_iso',near,(190,-250,170),points=points)
    views['connection_photo']=render('connection_photo',near,(0,1000,80),size=(1700,1000),points=points)
    views['connection_side']=render('connection_side',near,(0,-1000,0),size=(1700,850))
    views['connection_top']=render('connection_top',near,(0,0,1000),up=(0,1,0),size=(1700,1000))
    views['connection_exploded']=render('connection_exploded',[
        ('wrist',(0,0,0)),('horns',(0,0,0)),('gripper',(65,0,0)),('fasteners',(65,0,0))],(190,-240,150),points=points)
    views['removed_fork']=render('removed_fork',[('removed_fork',(0,0,0))],(150,-150,150),size=(1000,650))
    (WORK/'view-projections.json').write_text(json.dumps(views,indent=2),encoding='utf8')
    print('Rendered',len(views),'CAD views',flush=True)

if __name__=='__main__':main()
