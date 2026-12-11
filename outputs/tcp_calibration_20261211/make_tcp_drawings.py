"""Draw CAD-derived reference frames and dimensions using retained CAD meshes."""
from pathlib import Path
import json
import math
import vtk
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor, white

ROOT = Path(__file__).resolve().parent
OLD = Path('D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/work')
WORK = ROOT / 'work'
OUT = ROOT / 'delivery'
W, H = landscape(A3)
FONT = 'Chinese'
INK, BLUE, RED, GREEN, GOLD = map(HexColor, ('#203444', '#087e99', '#c84343', '#298457', '#b57712'))
PALE = HexColor('#edf3f5')


def text(c, x, y, value, size=11, color=INK):
    c.setFont(FONT, size)
    c.setFillColor(color)
    c.drawString(x, y, value)


def line(c, a, b, color=INK, width=1):
    c.setStrokeColor(color)
    c.setLineWidth(width)
    c.line(*a, *b)


def arrow(c, a, b, color=BLUE):
    line(c, a, b, color, 1.4)
    angle = math.atan2(b[1]-a[1], b[0]-a[0])
    p = c.beginPath()
    p.moveTo(*b)
    for sign in (-1, 1):
        p.lineTo(b[0]-6*math.cos(angle+sign*.4), b[1]-6*math.sin(angle+sign*.4))
    p.close()
    c.setFillColor(color)
    c.drawPath(p, fill=1, stroke=0)


def dot(c, p, label='', dx=6, dy=7, color=GOLD):
    c.setFillColor(color)
    c.circle(*p, 3, fill=1, stroke=0)
    if label:
        text(c, p[0]+dx, p[1]+dy, label, 10, color)


def tag(c, x, y, value, size=11, color=INK):
    width = pdfmetrics.stringWidth(value, FONT, size)
    c.setFillColor(white)
    c.rect(x-3, y-3, width+6, size+6, fill=1, stroke=0)
    text(c, x, y, value, size, color)


def dimension(c, a, b, label):
    arrow(c, a, b, INK)
    arrow(c, b, a, INK)
    x = (a[0]+b[0])/2
    y = (a[1]+b[1])/2
    width = pdfmetrics.stringWidth(label, FONT, 10)
    if abs(a[1]-b[1]) < 1e-8:
        text(c, x-width/2, y+11, label, 10)
        return
    c.setFillColor(white)
    c.rect(x-width/2-4, y-3, width+8, 14, stroke=0, fill=1)
    text(c, x-width/2, y, label, 10)


def header(c, number, title, subtitle):
    c.setFillColor(BLUE)
    c.rect(30, H-70, 5, 40, stroke=0, fill=1)
    text(c, 48, H-47, title, 23)
    text(c, 48, H-67, subtitle, 10)
    text(c, W-158, H-46, f'TCP / {number:02}', 13)
    line(c, (30, H-84), (W-30, H-84), PALE)


def footer(c, n):
    line(c, (30, 65), (W-30, 65), PALE)
    text(c, 35, 45, 'RoArm-M2-S + Gripper-A | 单位 mm | CAD名义几何与待测HOME严格分开', 10)
    text(c, 35, 26, '2026-12-11 | Rev TCP-1 | 视图适配页面，不按纸面量尺寸 | 未连接或驱动实机', 9)
    text(c, W-112, 34, f'A3  {n}/3', 11)


def render_view(name, direction, points, full=False):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    colors = {'wrist': (.32,.36,.40), 'arm': (.32,.36,.40), 'horns': (.90,.62,.25),
              'gripper': (.1,.48,.59), 'fasteners': (.18,.18,.18)}
    keys = ('arm' if full else 'wrist', 'horns', 'gripper', 'fasteners')
    for key in keys:
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(OLD / (key+'.stl')))
        reader.Update()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(reader.GetOutput())
        item = vtk.vtkActor()
        item.SetMapper(mapper)
        item.GetProperty().SetColor(*colors[key])
        item.GetProperty().SetAmbient(.4)
        item.GetProperty().SetDiffuse(.6)
        ren.AddActor(item)
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    size = (1500, 634 if name == 'side' else 665 if name == 'top' else 1000)
    window.SetSize(*size)
    window.AddRenderer(ren)
    ren.ResetCamera()
    camera = ren.GetActiveCamera()
    center = camera.GetFocalPoint()
    camera.SetPosition(*[x+y for x,y in zip(center,direction)])
    camera.SetViewUp(*( (0,1,0) if direction[2] == 1000 else (0,0,1)))
    camera.ParallelProjectionOn()
    ren.ResetCamera()
    camera.Zoom(1.65 if name == 'side' else 1.25 if name == 'top' else 1.03)
    ren.ResetCameraClippingRange()
    window.Render()
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(WORK / (name+'.png')))
    writer.SetInputConnection(capture.GetOutputPort())
    writer.Write()
    projection = {}
    for label, point in points.items():
        ren.SetWorldPoint(*point, 1.)
        ren.WorldToDisplay()
        x,y,z = ren.GetDisplayPoint()
        projection[label] = (x/size[0], y/size[1])
    window.Finalize()
    return projection


def picture(c, name, projection, box):
    x,y,w,h = box
    c.drawImage(str(WORK / (name+'.png')), x, y, w, h)
    return {key:(x+a*w,y+b*h) for key,(a,b) in projection.items()}


def main():
    WORK.mkdir(exist_ok=True)
    OUT.mkdir(exist_ok=True)
    pdfmetrics.registerFont(TTFont(FONT, 'C:/Windows/Fonts/simhei.ttf'))
    g = json.loads((ROOT/'geometry/geometry.json').read_text('utf-8'))
    meta = json.loads((ROOT/'geometry/view_metadata.json').read_text('utf-8'))
    wrist = g['wrist']['origin_C_mm']
    body = g['wrist']['bracket_midpoint_C_mm']
    p0 = meta['reference_midpoints']['tip_front_face_centroid']
    points = dict(meta['points'], Wc=wrist, G=body, P0=p0)
    for i, axis in enumerate('XYZ'):
        p = list(body)
        p[i] += 28
        points[axis] = p
    views = {'iso': render_view('iso',(190,-250,170),points),
             'top': render_view('top',(0,0,1000),points),
             'side': render_view('side',(0,-1000,0),points)}
    path = OUT/'TCP坐标与尺寸图.pdf'
    c = canvas.Canvas(str(path), pagesize=(W,H))
    c.setTitle('RoArm-M2-S Gripper-A 固定TCP坐标、尺寸与HOME开度关系')

    header(c,1,'腕部、夹爪本体与固定 TCP','基于已交付STEP读回；P0是CAD保存开度的候选参考中点，真实HOME TCP尚待测定。')
    pp = picture(c,'iso',views['iso'],(32,275,740,493))
    text(c,45,H-112,'A  名义装配轴测：三轴随夹爪本体转动',13)
    dot(c,pp['G'])
    tag(c,pp['G'][0]-90,pp['G'][1]+80,'G / Wc（两原点相距约0.385）',10,GOLD)
    for axis,col in zip('XYZ',(RED,GREEN,BLUE)):
        arrow(c,pp['G'],pp[axis],col)
        tag(c,pp[axis][0]+5,pp[axis][1]+4,'+'+axis,12,col)
    dot(c,pp['P0'])
    tag(c,pp['P0'][0]-65,pp['P0'][1]-24,'P0：不是已确认TCP',10,GOLD)
    text(c,785,690,'坐标定义',14,BLUE)
    notes = ['C：已交付STEP全局，不等于控制程序基座。',
             'Wc：腕轴两舵盘承载面中点，轴平行C。',
             'G：双耳内面中心孔轴中点，夹爪本体基准。',
             '+X 前；+Y 左；+Z 上；X × Y = Z。',
             'Wr：程序腕参考系，需另测与Wc的对应。',
             'TCP：原HOME开度参考中心，之后固定于本体。']
    for i,t in enumerate(notes): text(c,785,662-28*i,t,10)
    text(c,785,455,'固定变换（列向量）',14,BLUE)
    text(c,785,427,'T_Wr_TCP = T_Wr_Wc · T_Wc_G · T_G_TCP(qH)',10)
    for i,t in enumerate(['qH 对应原HOME ID1=2514，当前未知。',
                           'T_Wr_Wc 未标定，不默认单位阵。',
                           'T开合不参与空间逆解，不重算固定TCP。',
                           'CAD舵盘45°仅用于孔型对齐，不是腕零位。']):
        text(c,785,400-23*i,t,10)
    c.setFillColor(PALE); c.roundRect(40,96,W-80,162,6,fill=1,stroke=0)
    entries = [('CAD已确定','腕轴、双耳孔与承载面、连杆孔距、候选参考点及名义装配变换。'),
               ('离线已验证','总装/局部STEP一致性、固定TCP变换计算与来源校验；模拟运动单独测试。'),
               ('待实物测量','参考点选择、qH或HOME左右点、实际侧偏、腕安装相位、编码器几何映射。'),
               ('待现场验收','工具方向与量值、连续按住/松开停止、间隙/碰撞、负载和实际精度。')]
    for i,(a,b) in enumerate(entries):
        text(c,55,229-35*i,a,12,BLUE);text(c,160,229-35*i,b,10)
    footer(c,1);c.showPage()

    header(c,2,'已测得的名义尺寸与参考点','测量对象为STEP精确几何；尺寸没有包含实机公差、变形、间隙及现场参考点选择差异。')
    pp=picture(c,'side',views['side'],(35,435,710,300))
    text(c,45,H-112,'B  侧视：腕轴到CAD候选中心',13)
    dot(c,pp['Wc'],'Wc',-18,12);dot(c,pp['P0'],'P0',8,8)
    y=pp['P0'][1]-53
    line(c,pp['Wc'],(pp['Wc'][0],y-10));line(c,pp['P0'],(pp['P0'][0],y-10))
    dimension(c,(pp['Wc'][0],y),(pp['P0'][0],y),'X = 108.536（保存CAD开度）')
    text(c,380,468,'Z = -10.208；中央指片中面参考',10)
    text(c,45,413,'C  俯视：左右参考点与四连杆',13)
    pp=picture(c,'top',views['top'],(35,88,710,315))
    for a,b in meta['link_pairs']:
        line(c,pp[a],pp[b],GOLD,1.7);dot(c,pp[a]);dot(c,pp[b])
    for side,label in [('left','L'),('right','R')]:
        dot(c,pp[side+'_tip_front_face_centroid'],label,8,7,RED)
    dot(c,pp['P0'],'P0',8,3,RED)
    a=pp['left_tip_front_face_centroid'];b=pp['right_tip_front_face_centroid']
    dimension(c,(a[0]+47,a[1]),(b[0]+47,b[1]),'87.853')
    text(c,785,694,'尺寸表 / 来源',14,BLUE)
    rows=[('双耳内距','38.020','Theta支架相对内面'),('耳板厚度','1.500','相对平面'),
          ('中心孔直径','10.800','解析圆柱'),('外围孔直径','3.200','解析圆柱'),
          ('孔分布圆直径','14.000','孔轴中心'),('连杆孔心距L','43.200','四根杆轴线'),
          ('固定支点向量','21，±21','每侧两孔轴'),('Wc→G侧偏','+0.385','承载面/耳内面中点'),
          ('被动侧名义间隙','0.770','承载面至耳内面'),('L/R前端参考间距','87.853','CAD当前开度'),
          ('L/R齿谷参考间距','86.400','CAD当前开度')]
    for i,(a,b,d) in enumerate(rows):
        y=665-i*32
        if i%2==0:c.setFillColor(PALE);c.rect(777,y-8,365,29,fill=1,stroke=0)
        text(c,785,y,a,10);text(c,925,y,b,10);text(c,1000,y,d,9)
    for i,t in enumerate(['尺寸为名义值，长小数不是实物精度。',
                           '0.770不是指定垫片厚度，双侧同装不等于无间隙。',
                           '87.853是选定点对距离，不是厂家标称净开口。',
                           '前端与齿谷中点相差约4.448 mm（沿X）。',
                           '需先确认实物上采用哪一条边/面及高度。']):
        text(c,785,270-24*i,t,10)
    footer(c,2);c.showPage()

    header(c,3,'开度关系与现场测量基准','先确定原HOME参考中心，再冻结为工具原点；不把移动中的两指尖中点重新定义为TCP。')
    text(c,45,700,'D  理想平行四连杆的参数关系',14,BLUE)
    for i,t in enumerate(['q=0 定义为保存CAD的横向展开状态；q正方向使两指向前折入。',
                           'q不是舵机显示角；qH、正负支路、有效行程及传动间隙尚未知。']):
        text(c,45,671-24*i,t,11)
    c.setFillColor(PALE);c.roundRect(40,478,690,146,6,fill=1,stroke=0)
    formulas=['以中央指片最前端小平面中心为候选（mm，q用弧度）：',
              'p_G(q) = [108.535744 + 43.2 sin(q), 0, -10.207566]',
              'd_tip(q) = 1.452637 + 86.4 cos(q)',
              '齿谷参考：d_valley(q) = 86.4 cos(q)',
              '原HOME固定点 = p_G(qH)；后续T只动夹指，不改此常量。']
    for i,t in enumerate(formulas):text(c,55,599-25*i,t,11)
    text(c,45,445,'机构示意（非行程图、不按比例）',12,BLUE)
    a=(135,330); b=(135,430); d=(270,330); e=(270,430)
    for p,q in [(a,b),(d,e),(a,d),(b,e)]:line(c,p,q,INK,2)
    for p,label in [(a,'A固定'),(d,'B固定'),(b,'A1活动'),(e,'B1活动')]:dot(c,p,label,8,-14)
    a2=(207,399);d2=(342,399)
    for p,q in [(a,a2),(d,d2),(a2,d2)]:line(c,p,q,GOLD,2)
    arrow(c,(375,370),(465,370),RED);text(c,387,385,'+X 前',11,RED)
    text(c,450,425,'蓝/黑：保存CAD示意',10)
    text(c,450,402,'金色：另一开度示意',10,GOLD)
    text(c,450,345,'夹指保持平行，两指参考中点沿X移动。',10)
    text(c,450,322,'开口值只能确定cos(q)，还需判断支路。',10)
    text(c,45,256,'直接测HOME两点可绕过传动相位未知',13,BLUE)
    for i,t in enumerate(['1. 在实物中央指片圈出左右参考点，记录面/边/高度及胶套。',
                           '2. 确认ID1=2514的原HOME开度；当前不在该开度则数据留空。',
                           '3. 用腕轴圆心与承载面中点建立Wc，分别测两点X/Y/Z投影。',
                           '4. 每点独立装夹测三次，记录量具分辨率和重复性；逐坐标取平均。',
                           '5. 另测工具轴和Wr←Wc变换，才可换算程序所需的工具轴偏移。']):
        text(c,45,228-25*i,t,10)
    text(c,778,700,'本批仍缺的数据',14,BLUE)
    missing=[('原HOME参考点','左右点选择、ID1=2514下坐标或qH。'),
             ('开度支路','固定支点→活动支点方向；不能只量开口。'),
             ('安装偏差','两侧贴合/垫片、实际侧偏与轴向相位。'),
             ('几何角映射','编码器增量、符号、零偏及腕参考基准。'),
             ('现场约束','基座/桌面关系、线缆、负载与有效行程。')]
    for i,(a,b) in enumerate(missing):
        text(c,778,663-i*70,a,12,BLUE);text(c,778,641-i*70,b,10)
    for i,t in enumerate(['来源：官方Gripper-A源STEP及两份已交付STEP。',
                           'geometry.json保留原始点、面号、矩阵和SHA256。',
                           '两份STEP各匹配67个夹爪实体；这是数据一致性。',
                           '未校准的Wr←Wc及HOME坐标保留null。',
                           '本图不授权回HOME、驱动、刷机或故障恢复。',
                           '现场批次范围和停止条件见《现场验收方案》。']):
        text(c,778,263-i*25,t,10)
    footer(c,3);c.save()
    (WORK/'view-projections.json').write_text(json.dumps(views,indent=2),'utf-8')
    print(path)


if __name__ == '__main__':
    main()
