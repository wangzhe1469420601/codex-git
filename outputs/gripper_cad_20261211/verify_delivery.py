"""Reopen final CAD and check final PDF; expected supplier exception is explicit."""
import json,hashlib
from pathlib import Path
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepCheck import BRepCheck_Analyzer
from pypdf import PdfReader
from cad_common import ROOT,bounds,volume

def main():
    results=[]
    for path in (ROOT/'delivery').glob('*.step'):
        print('Reopening '+path.name.encode('ascii','backslashreplace').decode(),flush=True)
        r=STEPControl_Reader();assert int(r.ReadFile(str(path)))==1
        assert r.TransferRoots()>0;shape=r.OneShape();count=0;invalid=[]
        e=TopExp_Explorer(shape,TopAbs_SOLID)
        while e.More():
            solid=e.Current()
            if not BRepCheck_Analyzer(solid).IsValid():
                invalid.append({'index':count,'volume_mm3':volume(solid),'bounds_mm':bounds(solid)})
            count+=1;e.Next()
        row={'file':path.name,'bytes':path.stat().st_size,'read_ok':True,'solid_count':count,
             'supplier_invalid_solids_preserved':invalid,'bounds_mm':bounds(shape),
             'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
        results.append(row);print(json.dumps(row,ensure_ascii=True),flush=True)
        (ROOT/'step-reopen-verification.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
        assert len(invalid)==1,'Unexpected additional invalid solids'
        expected_box=[300.64320477,-61.74976102,301.31653123,325.36320497,-16.52976092,315.41653133]
        assert max(abs(a-b) for a,b in zip(invalid[0]['bounds_mm'],expected_box))<.001,'Invalid solid is not the known source housing'
    path=next((ROOT/'delivery').glob('*.pdf'));pdf=PdfReader(path)
    assert len(pdf.pages)==3
    texts=[p.extract_text() for p in pdf.pages]
    assert all(len(t)>100 for t in texts)
    assert '8' in texts[1] and '10.8' in texts[1] and '0.77' in texts[1]
    assert '另一侧相同' in texts[2]
    report={'date':'2026-12-11','step_checks':results,'pdf':{'file':path.name,'pages':3,'text_check':True,
             'sha256':hashlib.sha256(path.read_bytes()).hexdigest()},
            'hardware_access':False,'physical_home_verified':False,
            'known_limitation':'One original Gripper-A servo housing has BRepCheck_SubshapeNotInShape; retained and documented, not an all-valid CAD claim'}
    (ROOT/'delivery-verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print('Final STEP and PDF checks complete; supplier exception retained explicitly',flush=True)

if __name__=='__main__':main()
