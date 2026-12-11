"""Export local board metrology evidence, keeping scene images off the remote."""
from pathlib import Path
import hashlib
import json
import shutil
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parent
OUT=Path('D:/codex/机械臂/交付TCP/RoArm-M2-S_Gripper-A_固定TCP_2026-12-11/第一步实机检查/标识板尺度_2026-12-12')


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def copy(source,target):
    target.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source,target)
    assert sha(source)==sha(target)


def main():
    for name in ('标识板尺度标定-20261212.md','board-metric-002.json','stage1-status-003.json','board-plan.md'):
        copy(ROOT/name,OUT/name)
    for source in (ROOT/'registration').iterdir():
        if source.is_file() and source.suffix in ('.json','.md','.png'):
            copy(source,OUT/'registration'/source.name)
    copy(ROOT/'camera-002/board-metric-preview.png',OUT/'标识板检测与坐标轴.png')
    source=Image.open(ROOT/'registration/additional_view_targets.png').convert('RGB')
    image=Image.new('RGB',(1080,990),'white')
    image.paste(source.crop((0,0,1080,750)),(0,0))
    draw=ImageDraw.Draw(image)
    font=ImageFont.truetype('C:/Windows/Fonts/simhei.ttf',23)
    notes=[('A 黄框：后固定支点；需要露出完整轴承环和圆心。','#8a7300'),
           ('B 橙框：前固定支点；当前被中央支架遮住，优先补看此处。','#b84e00'),
           ('C/D 青绿框：两侧活动支点；需辨清轴承上下层和连杆端点。','#007c77'),
           ('E 紫框：夹爪固定本体方向特征；用于核对左右和朝向。','#9c269a'),
           ('沿S方向绕左侧30–45°并降低视角；保留标识板，机械臂不动。','#203444')]
    for index,(text,color) in enumerate(notes):draw.text((18,770+index*40),text,font=font,fill=color)
    image.save(OUT/'下一视角需要看清的位置.png')
    board=json.loads((ROOT/'board-metric-002.json').read_text('utf-8'))
    registration=json.loads((ROOT/'registration/registration_result.json').read_text('utf-8'))
    assert board['frame_count']==12 and max(board['reprojection_rms_px_range'])<1
    assert registration['can_pass_stage1_from_this_registration'] is False
    files={p.relative_to(OUT).as_posix():sha(p) for p in OUT.rglob('*') if p.is_file() and p.name!='交付校验.json'}
    (OUT/'交付校验.json').write_text(json.dumps({'date':'2026-12-12','board_pose_estimated':True,
        'stage1_tcp_passed':False,'files_sha256':files},ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    vault=Path('D:/Obsidian/我的资料库/机械臂/2026-12-12-固定TCP标识板尺度实测.md')
    copy(ROOT/'标识板尺度标定-20261212.md',vault)
    print(json.dumps({'file_count':len(files)+1,'copies_verified':True,'stage1_tcp_passed':False,'output':str(OUT)},ensure_ascii=True))


if __name__=='__main__':main()
