"""Package reviewed offline files and runnable sources; no installation or devices."""
import hashlib
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from pypdf import PdfReader

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]
CONTROL = ROOT.parent/'angle_control_20261211'
TARGET = Path('D:/codex/机械臂/交付TCP/RoArm-M2-S_Gripper-A_固定TCP_2026-12-11')
VAULT = Path('D:/Obsidian/我的资料库/机械臂/2026-12-11-RoArm-M2-S固定TCP离线交付.md')


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def copy(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)
    if digest(source) != digest(destination):
        raise ValueError(f'Copy hash mismatch: {destination}')


def main():
    TARGET.mkdir(parents=True, exist_ok=True)
    pdf = ROOT/'delivery/TCP坐标与尺寸图.pdf'
    reader = PdfReader(pdf)
    assert len(reader.pages) == 3
    expected = [('腕部','固定'),('108.536','87.853'),('43.2','2514')]
    for page, words in zip(reader.pages, expected):
        content = page.extract_text()
        assert all(word in content for word in words), words
    copy(pdf, TARGET/pdf.name)
    for index,name in enumerate(('01-坐标系与状态.png','02-尺寸与参考点.png','03-开度与测量方法.png'),1):
        copy(ROOT/f'work/tcp-page-{index}.png',TARGET/name)
    for name in ('README.md','实测记录.md','现场验收方案.md','离线验证报告.md',
                 'source-verification.json','integration-verification.json'):
        copy(ROOT/name,TARGET/name)
    for path in (ROOT/'geometry').iterdir():
        if path.is_file() and path.suffix in ('.json','.md'):
            copy(path,TARGET/'geometry'/path.name)
    for path in CONTROL.rglob('*'):
        relative=path.relative_to(CONTROL)
        if not path.is_file() or any(part in ('runs','__pycache__','.pytest_cache') for part in relative.parts):
            continue
        if path.suffix in ('.py','.json','.md','.ps1','.txt'):
            copy(path,TARGET/'控制程序'/relative)
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip()
    files={str(p.relative_to(TARGET)).replace('\\','/'):{'sha256':digest(p),'bytes':p.stat().st_size}
           for p in TARGET.rglob('*') if p.is_file() and p.name!='交付文件校验.json'}
    manifest={'date':'2026-12-11','source_commit':commit,'source_repository':str(REPO),
              'hardware_access':False,'pdf_pages':3,'files':files}
    (TARGET/'交付文件校验.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    archive=TARGET.with_suffix('.zip')
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as zipped:
        for p in TARGET.rglob('*'):
            if p.is_file():zipped.write(p,p.relative_to(TARGET))
    with zipfile.ZipFile(archive) as zipped:
        assert zipped.testzip() is None
        assert len(zipped.namelist())==len(files)+1
        for name,info in files.items():
            assert hashlib.sha256(zipped.read(name)).hexdigest()==info['sha256'],name
    VAULT.parent.mkdir(parents=True,exist_ok=True)
    note=(ROOT/'README.md').read_text('utf-8')
    note += f'\n\n本地交付目录：[{TARGET.name}]({TARGET.as_posix()})\n\n代码来源提交：`{commit}`。\n'
    VAULT.write_text(note,'utf-8',newline='\n')
    assert VAULT.read_text('utf-8')==note
    print(json.dumps({'directory':str(TARGET),'archive':str(archive),'file_count':len(files)+1,
                      'pdf_pages':3,'archive_verified':True,'vault_verified':True,
                      'source_commit':commit},ensure_ascii=True))


if __name__=='__main__':
    main()
