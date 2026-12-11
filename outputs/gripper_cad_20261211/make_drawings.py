"""Chinese A3 assembly drawings from verified CAD views and user photo."""
from pathlib import Path
import argparse,json,math,shutil
from PIL import Image,ImageChops
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A3,landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor,Color,white
from cad_common import ROOT,WORK

OUT=ROOT/'delivery';W,H=landscape(A3)
FONT='CN';pdfmetrics.registerFont(TTFont(FONT,'C:/Windows/Fonts/simhei.ttf'))
INK=HexColor('#203444');TEAL=HexColor('#087e99');GOLD=HexColor('#d79223');LIGHT=HexColor('#e8eef1')

def txt(c,x,y,text,size=10,color=INK):
    c.setFillColor(color);c.setFont(FONT,size);c.drawString(x,y,text)

def line(c,x1,y1,x2,y2,color=INK,width=.65):
    c.setStrokeColor(color);c.setLineWidth(width);c.line(x1,y1,x2,y2)

def arrow(c,a,b,color=TEAL,width=1.2,head=6):
    line(c,*a,*b,color,width);angle=math.atan2(b[1]-a[1],b[0]-a[0])
    p=c.beginPath();p.moveTo(*b)
    p.lineTo(b[0]-head*math.cos(angle-.4),b[1]-head*math.sin(angle-.4))
    p.lineTo(b[0]-head*math.cos(angle+.4),b[1]-head*math.sin(angle+.4));p.close()
    c.setFillColor(color);c.drawPath(p,stroke=0,fill=1)

def dim(c,a,b,label,vertical=False):
    arrow(c,a,b,INK,.6,4);arrow(c,b,a,INK,.6,4)
    if vertical:
        c.saveState();c.translate((a[0]+b[0])/2-7,(a[1]+b[1])/2);c.rotate(90)
        c.setFillColor(white);c.rect(-42,-3,84,14,stroke=0,fill=1);txt(c,-38,0,label,9);c.restoreState()
    else:
        x=(a[0]+b[0])/2-pdfmetrics.stringWidth(label,FONT,9)/2
        c.setFillColor(white);c.rect(x-4,(a[1]+b[1])/2-3,pdfmetrics.stringWidth(label,FONT,9)+8,14,stroke=0,fill=1)
        txt(c,x,(a[1]+b[1])/2,label,9)

def cropped(name):
    src=WORK/(name+'.png');dest=WORK/(name+'-crop.png')
    image=Image.open(src).convert('RGB');mask=ImageChops.difference(image,Image.new('RGB',image.size,'white')).convert('L')
    box=mask.point(lambda x:255 if x>12 else 0).getbbox()
    if box:
        l,t,r,b=box;box=(max(0,l-8),max(0,t-8),min(image.width,r+8),min(image.height,b+8));image=image.crop(box)
    image.save(dest);return dest

def picture(c,path,x,y,width,height):
    image=Image.open(path);factor=min(width/image.width,height/image.height)
    w,h=image.width*factor,image.height*factor
    x+=(width-w)/2;y+=(height-h)/2
    c.drawImage(str(path),x,y,w,h,mask='auto')
    return x,y,w,h

def header(c,number,title,subtitle):
    c.setFillColor(TEAL);c.rect(28,H-71,5,40,fill=1,stroke=0)
    txt(c,46,H-47,title,23);txt(c,47,H-65,subtitle,10)
    txt(c,W-145,H-45,f'RA2-GA / A{number:02}',12)
    line(c,28,H-83,W-28,H-83,LIGHT,1)

def footer(c,page,title):
    y=23;line(c,28,y+51,W-28,y+51)
    txt(c,36,y+34,'RoArm-M2-S + Gripper-A | '+title,11)
    txt(c,36,y+15,'单位 mm  /  CAD名义装配姿态  /  图示不作为编码器HOME或加工公差依据',9)
    line(c,W-303,y,W-303,y+51,LIGHT)
    txt(c,W-292,y+34,'比例：视图适配页面，尺寸以标注为准',9)
    txt(c,W-292,y+15,f'2026-12-11  ·  Rev A  ·  {page}/3  ·  A3',9)

def label(c,x,y,title,body,width=500):
    txt(c,x,y,title,11,TEAL)
    cursor=y-20
    for text in body:
        # Drawing notes are deliberately line-sized, not dense paragraphs.
        txt(c,x,cursor,text,10);cursor-=17
    return cursor

def main(photo):
    report=json.loads((ROOT/'assembly-verification.json').read_text(encoding='utf8'))
    b=report['assembly_bounds_source_cad_mm'];dims=[b[i+3]-b[i] for i in range(3)]
    views={n:cropped(n) for n in ('overall_iso','overall_side','overall_front','overall_top',
          'connection_iso','connection_side','connection_top','connection_exploded','connection_photo','removed_fork')}
    path=OUT/'RoArm-M2-S_Gripper-A_实机连接参考装配图.pdf'
    c=canvas.Canvas(str(path),pagesize=(W,H));c.setTitle('RoArm-M2-S + Gripper-A 实机连接参考装配图')
    c.setAuthor('Project CAD assembly - official Waveshare source models')
    header(c,1,'带基座总装图','原末端舵机保留作腕部；Gripper-A自带舵机负责夹爪开合。连接拓扑与用户照片可见侧一致。')
    txt(c,44,H-111,'01  总装轴测图',12)
    picture(c,views['overall_iso'],40,178,610,535)
    txt(c,704,H-111,'02  侧视图',12)
    x,y,w,h=picture(c,views['overall_side'],720,360,380,350)
    dim(c,(x-18,y),(x-18,y+h),f'{dims[2]:.2f} 总高',True)
    dim(c,(x,y-15),(x+w,y-15),f'{dims[0]:.2f}')
    txt(c,704,307,'03  俯视图',12)
    x,y,w,h=picture(c,views['overall_top'],710,170,410,120)
    dim(c,(x+w+14,y),(x+w+14,y+h),f'{dims[1]:.2f}',True)
    c.setFillColor(LIGHT);c.roundRect(40,91,W-80,66,5,stroke=0,fill=1)
    txt(c,55,135,'深灰：保留的机械臂、基座及桌边固定夹   蓝色：新增Gripper-A   金色：保留的腕部舵盘',10)
    txt(c,55,116,'原夹爪活动输出叉已移除；保留前臂、末端固定架及原末端舵机。夹爪开度沿用官方CAD保存状态。',10)
    txt(c,55,98,'包络尺寸仅对应本图姿态，含桌边固定夹；不是机械臂最大伸展范围，也不是TCP标定值。',9)
    footer(c,1,'总装 / 基座保留');c.showPage()

    header(c,2,'末端直连与孔位详图','Gripper-A自带Theta双耳支架替换原活动输出叉；不叠装旧输出叉，不新增虚构转接板。')
    txt(c,42,H-112,'A  连接后的腕部局部',12)
    picture(c,views['connection_iso'],38,405,600,280)
    txt(c,42,385,'B  沿工具前方分解显示',12)
    picture(c,views['connection_exploded'],38,190,600,180)
    arrow(c,(250,180),(400,180));txt(c,264,162,'蓝色整体仅作分解平移',9)
    txt(c,694,H-112,'C  单侧耳板孔型（两侧同轴）',12)
    cx,cy,scale=891,546,9
    c.setStrokeColor(INK);c.setLineWidth(1)
    c.roundRect(cx-98,cy-98,196,196,20,stroke=1,fill=0)
    c.setDash(5,3);c.circle(cx,cy,7*scale,stroke=1,fill=0);c.setDash()
    # Merged centre/bolt circular features reproduce the supplier's flower opening.
    for dx,dz in ((0,0),(7,0),(-7,0),(0,7),(0,-7)):
        radius=5.4 if dx==dz==0 else 1.6
        c.circle(cx+dx*scale,cy+dz*scale,radius*scale,stroke=1,fill=0)
    c.setDash(3,2);line(c,cx-114,cy,cx+114,cy,LIGHT);line(c,cx,cy-114,cx,cy+114,LIGHT);c.setDash()
    arrow(c,(1044,596),(cx+5.4*scale,cy+2),INK,.65,4);txt(c,1030,608,'中心直径 10.8',10)
    arrow(c,(1042,470),(cx+7*scale,cy-5),INK,.65,4);txt(c,1031,453,'4孔，直径 3.2',10)
    dim(c,(cx-7*scale,cy-123),(cx+7*scale,cy-123),'分布圆直径 14')
    txt(c,756,394,'相邻小孔中心距 9.899；对向孔中心距 14.00',10)
    txt(c,756,376,'孔型示意非完整板外形；板轮廓以STEP为准',9)
    label(c,694,338,'D  两耳与舵盘的轴向关系',[
        f"两耳内距：{report['ear_inner_spacing_mm']:.2f}；耳板厚度：1.50。",
        '驱动侧按CAD外侧承载面定位贴合。',
        f"另一侧名义间隙：{report['nominal_passive_side_gap_mm']:.2f}，实物尚未测定。",
        '该间隙不是指定垫片厚度；不能据此拧弯支架。',
        '孔型对齐使用模型舵盘绕腕轴+45°的显示姿态。',
        '不是花键重装指令，也不是实机零位或HOME。'])
    txt(c,44,126,'紧固件：用户确认两侧相同，各4颗、合计8颗；CAD仅建模螺钉头外观，杆长与螺纹啮合未实测。',10)
    txt(c,44,106,'局部静态检查：新增夹爪对邻近保留件未检出实体重叠；完整腕部运动行程尚未验证。',10)
    footer(c,2,'末端 / 安装接口');c.showPage()

    header(c,3,'实机照片与CAD对应','以用户提供的连接照片核对安装拓扑；没有用单张照片反求实际尺寸或编码器角度。')
    txt(c,42,H-113,'实机：可见侧连接',12)
    picture(c,photo,40,430,540,275)
    txt(c,640,H-113,'CAD：同侧观察的名义连接',12)
    picture(c,views['connection_photo'],632,430,515,275)
    label(c,45,397,'照片已经支持的对应关系',[
        '1. Gripper-A的双耳侧板直接跨接原末端舵机。',
        '2. 照片可见侧四颗螺钉；用户确认另一侧相同，共八颗。',
        '3. 原末端舵机与夹爪自带舵机分开保留。',
        '4. 原夹持用输出叉未与新的双耳支架叠装。'])
    label(c,640,397,'照片仍不能确定的内容',[
        '实际轴向间隙、是否有垫片及螺纹啮合长度。',
        '腕部编码器角度、原HOME姿态与指尖参考TCP位置。',
        '两侧各四个螺钉头均已绘出，未虚构螺杆长度。',
        '线缆仅在照片保留；CAD不把软线作为刚性定位基准。'])
    line(c,42,287,W-42,287,LIGHT)
    txt(c,45,266,'源模型与交付范围',12,TEAL)
    txt(c,45,245,'机械臂：微雪 RoArm-M2-S TYPE-1 WRIST（包含基座、桌边固定夹）；夹爪：Gripper-A 带隔离柱。',10)
    txt(c,45,225,'STEP采用原厂几何；总装含保留机械臂、两舵盘、Gripper-A与双侧共8个螺钉头外观组。',10)
    txt(c,45,205,'“拆除件”清单针对本次官方腕部参考模型；这份图不要求你再拆改已经安装好的机械臂。',10)
    txt(c,45,176,'官方来源',11,TEAL)
    txt(c,45,157,'https://www.waveshare.net/wiki/RoArm-M2-S',9)
    txt(c,45,141,'https://www.waveshare.net/wiki/Gripper-A',9)
    txt(c,45,116,'源模型提示：夹爪舵机1个壳体保留原厂拓扑告警；安装支架与孔位不受该壳体告警影响。',10)
    txt(c,45,98,'图纸状态：按照片连接关系建立的参考装配；可用于查看和尺寸核对，不代表实机标定完成。',9)
    footer(c,3,'实机对应 / 来源');c.save()
    shutil.copy2(views['overall_iso'],OUT/'总装预览.png')
    shutil.copy2(views['connection_photo'],OUT/'末端安装预览.png')
    print('PDF drawing written: '+path.name,flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--photo',type=Path,required=True)
    main(parser.parse_args().photo)
