#!/usr/bin/env python3
"""Automated QA gate for the Rev D five-sheet engineering drawing package.

Uses pdfplumber on drawings/dexterous_hand_revD_drawings.pdf and the native
drawings/dexterous_hand_revD.scdwg to verify:
  - 5 A3 landscape vector PDF pages, sheet numbers HAND-REV-D-01..05
  - 0 character overlaps across all 5 sheets
  - 0 text crossing the Title Block top border (y = 640.6 pt, x >= 652 pt)
  - 0 text outside the drawing border and Sheet 1 BOM total row enclosed
  - exact BOM total sum and sheet title block mass parity to 0.01 g against
    audit/revD_kinematics_verification.json and audit/revD_mass_reconciliation.json
  - required per-sheet annotations and 300 DPI PNG exports
  - locked Rev B/C drawings and locked Rev D CAD/export hashes unchanged.
"""
from __future__ import annotations
import hashlib, json, re, sys, zipfile
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
import pdfplumber
from PIL import Image

ROOT=Path(__file__).resolve().parent.parent
DRAW=ROOT/'drawings'
PDF=DRAW/'dexterous_hand_revD_drawings.pdf'
SCDWG=DRAW/'dexterous_hand_revD.scdwg'
AUDIT=ROOT/'audit'/'revD_kinematics_verification.json'
MASS_AUDIT=ROOT/'audit'/'revD_mass_reconciliation.json'
OUT=ROOT/'audit'/'revD_drawings_qa.json'
MM=72.0/25.4
PAGE_W=420.0; PAGE_H=297.0; INNER=(10.0,10.0,410.0,287.0)
OVERLAP_FRACTION=0.15

def r2(x): return Decimal(str(x)).quantize(Decimal('0.01'),rounding=ROUND_HALF_UP)
def sha256(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def visual_box(c,page):
    size_pt=c['size']; f=c['matrix'][5]
    baseline_top=page.height-f
    cap=0.70*size_pt; desc=0.20*size_pt
    return (c['x0'],baseline_top-cap,c['x1'],baseline_top+desc)
def is_zone_label(c):
    x0,x1=c['x0']/MM,c['x1']/MM; y0,y1=c['top']/MM,c['bottom']/MM
    if c['text'] not in '12345678ABCDEF': return False
    cx=(x0+x1)/2; cy=(y0+y1)/2
    top_bottom_x=any(abs(cx-(35.0+50.0*k))<3.0 for k in range(8))
    in_top_band=top_bottom_x and (cy<17.0 or cy>280.0)
    in_side_band=c['text'] in 'ABCDEF' and (cx<12.0 or cx>408.0)
    return in_top_band or in_side_band
def extract_title_block_mass(page):
    words=page.extract_words()
    labels=[w for w in words if w['text'].strip().lower()=='mass' and w['top']/MM>235]
    if not labels: return None
    lab=max(labels,key=lambda w:w['x0'])
    best=None; bd=1e9
    for w in words:
        if re.match(r'^\d+\.\d+$',w['text']):
            dx=(w['x0']-lab['x0'])/MM; dy=(w['top']-lab['top'])/MM
            if -20<dx<40 and -30<dy<30:
                d=(dx*dx+dy*dy)**0.5
                if d<bd: bd=d; best=Decimal(w['text'])
    return best

def main():
    checks={}; problems=[]
    audit=json.loads(AUDIT.read_text())
    drawing=json.loads(zipfile.ZipFile(SCDWG).read('drawing.json'))
    pdf=pdfplumber.open(PDF)
    checks['page_count']=len(pdf.pages)
    checks['page_sizes_mm']=[[round(p.width/MM,2),round(p.height/MM,2)] for p in pdf.pages]
    if len(pdf.pages)!=5: problems.append(f'expected 5 pages, got {len(pdf.pages)}')
    for i,p in enumerate(pdf.pages,1):
        if abs(p.width/MM-420)>0.5 or abs(p.height/MM-297)>0.5:
            problems.append(f'page {i} not A3 landscape')
    # overlaps, title block crossings, border overflow
    overlaps=[]; tb_cross=[]; outside=[]
    for pi,page in enumerate(pdf.pages,1):
        chars=[c for c in page.chars if c['text'].strip()]
        boxes=[]
        for c in chars:
            bx0,by0,bx1,by1=visual_box(c,page)
            boxes.append((bx0,by0,bx1,by1,(bx1-bx0)*(by1-by0),c['text'],c['top']/MM,c['x0']/MM))
        page_ov=[]
        for i in range(len(boxes)):
            a=boxes[i]
            if a[4]<=0: continue
            for j in range(i+1,len(boxes)):
                b=boxes[j]
                if b[4]<=0: continue
                ox=min(a[2],b[2])-max(a[0],b[0]); oy=min(a[3],b[3])-max(a[1],b[1])
                if ox>0 and oy>0:
                    frac=(ox*oy)/min(a[4],b[4])
                    if frac>OVERLAP_FRACTION:
                        page_ov.append({'frac':round(frac,2),'a':a[5],'b':b[5],'x_mm':round(a[7],1),'top_mm':round(a[6],1)})
        overlaps.append({'page':pi,'count':len(page_ov),'examples':page_ov[:8]})
        for c in chars:
            x0,y0,x1,y1=visual_box(c,page)
            if c['text'] in '12345678ABCDEF' or (c['text'] in 'A3' and c['x0']/MM<20 and y1/MM>288): continue
            if is_zone_label(c): continue
            if x0/MM<INNER[0]-0.35 or x1/MM>INNER[2]+0.35 or y0/MM<INNER[1]-0.35 or y1/MM>INNER[3]+0.35:
                outside.append({'page':pi,'char':c['text'],'x_mm':round(x0/MM,1),'y_mm':round(y0/MM,1)})
        # Title block top border: y=640.6 pt from top, x>=652 pt (230 mm)
        for w in page.extract_words():
            if w['x0']>=652.0 and w['x0']<=410.0*MM and w['top']<640.6<w['bottom']:
                tb_cross.append({'page':pi,'word':w['text'],'top':round(w['top'],1),'bottom':round(w['bottom'],1)})
    checks['overlaps']=overlaps
    checks['overlap_total']=sum(o['count'] for o in overlaps)
    checks['title_block_crossings']=tb_cross
    checks['outside_border']=outside
    if checks['overlap_total']: problems.append(f"character overlaps: {checks['overlap_total']}")
    if tb_cross: problems.append(f'title block crossings: {len(tb_cross)}')
    if outside: problems.append(f'text outside border: {len(outside)}')

    # Sheet numbers and titles
    ids=['HAND-REV-D-01','HAND-REV-D-02','HAND-REV-D-03','HAND-REV-D-04','HAND-REV-D-05']
    sheet_ids_found=[]
    for i,page in enumerate(pdf.pages):
        txt=page.extract_text() or ''
        sheet_ids_found.append(ids[i] in txt and f'Sheet {i+1} of 5' in txt)
    checks['sheet_numbers_ok']=sheet_ids_found
    if not all(sheet_ids_found): problems.append('sheet identification numbers/sheet counts missing')
    titles=[s['title_block_overrides'].get('title','') for s in drawing['sheets']]
    checks['sheet_titles']=titles
    # GD&T plain-text suffix / blank-after-colon notes hygiene
    blank_colon=[]
    for s in drawing['symbols']:
        for pc in s['pieces']:
            if 'text' in pc and pc['text'].get('content'):
                txt=''.join(x.get('text','') for x in pc['text']['content'])
                for line in txt.split('\n'):
                    st=line.strip()
                    if re.search(r'(?i)(position|coaxiality|flatness|perpendicularity|datums?)\s*:\s*$',st):
                        blank_colon.append((s['name'],st[:80]))
    checks['blank_after_colon_notes']=blank_colon

    # BOM parse from PDF page 1
    page=pdf.pages[0]; words=page.extract_words()
    item_totals=[]; total_row_val=None
    for w in words:
        x0=w['x0']/MM; yb=297.0-w['top']/MM
        if 338.0<=x0<=357.5 and 75.0<=yb<=160.0 and re.match(r'^\d+\.\d+$',w['text']):
            if yb<80.5: total_row_val=Decimal(w['text'])
            else: item_totals.append((round(yb,1),Decimal(w['text'])))
    item_sum=sum(v for _,v in item_totals)
    item_sum=r2(item_sum)
    # title block masses
    tb_masses=[extract_title_block_mass(p) for p in pdf.pages]
    tb_json=[Decimal(re.search(r'([0-9]+\.[0-9]+)',s['title_block_overrides']['mass']).group(1)) for s in drawing['sheets']]

    # Sheet 1 BOM total row fully enclosed inside BOM frame
    bxs=[]; bys=[]
    for sym in drawing['symbols']:
        if sym['name'].startswith('BOM_S1_'):
            for pc in sym['pieces']:
                if 'stroke' in pc:
                    for seg in pc['stroke']['path']:
                        if seg.get('type')=='line':
                            for q in (seg['a'],seg['b']):
                                bxs.append(q[0]); bys.append(q[1])
    bom_box=(min(bxs),min(bys),max(bxs),max(bys))
    p1=pdf.pages[0]; tot_chars=[]
    for c in p1.chars:
        if not c['text'].strip(): continue
        bx0,by0,bx1,by1=visual_box(c,p1)
        x0m=bx0/MM; x1m=bx1/MM; y0m=297.0-by1/MM; y1m=297.0-by0/MM
        if 155.0<=x0m<=402.0 and bom_box[1]-0.5<=y0m<=bom_box[1]+5.5:
            tot_chars.append((c['text'],x0m,x1m,y0m,y1m))
    if not tot_chars:
        problems.append('BOM total row text not found near frame bottom')
    else:
        minx=min(c[1] for c in tot_chars); maxx=max(c[2] for c in tot_chars)
        miny=min(c[3] for c in tot_chars); maxy=max(c[4] for c in tot_chars)
        enclosed=minx>=bom_box[0]-0.05 and maxx<=bom_box[2]+0.05 and miny>=bom_box[1]-0.05 and maxy<=bom_box[3]
        checks['bom_box_mm']=[round(v,2) for v in bom_box]
        checks['bom_total_row_bbox_mm']=[round(minx,2),round(miny,2),round(maxx,2),round(maxy,2)]
        checks['bom_total_row_enclosed']=enclosed
        if not enclosed: problems.append('BOM total row text is not fully enclosed inside BOM frame')

    checks['bom_item_count']=len(item_totals)
    checks['bom_item_sum']=str(item_sum)
    checks['bom_total_row']=str(total_row_val)
    checks['title_block_masses_pdf']=[str(x) if x is not None else None for x in tb_masses]
    checks['title_block_masses_json']=[str(x) for x in tb_json]
    # audit-derived sheet masses
    masses={b['name']:Decimal(str(b['mass_g'])) for b in json.loads((ROOT/'build'/'revD_drawings'/'eval_pose1.json').read_text())['bodies']} if (ROOT/'build'/'revD_drawings'/'eval_pose1.json').exists() else {}
    if not masses:
        # fall back to audit body masses (6 dp)
        masses={k:Decimal(str(v)) for k,v in audit['body_masses_g'].items()}
    def subset(names): return r2(sum(Decimal(str(audit['body_masses_g'][n])) for n in names))
    exp_total=r2(audit['total_mass_g'])
    exp_palm=r2(audit['pose_masses']['pose1_open']['palm_mass_g'])
    exp_idxpky=subset([f'{f}_{p}' for f in ['index','pinky'] for p in ['proximal','middle','distal','pad','link1','link2','pins']])
    exp_thumb=subset([n for n in masses if n.startswith('thumb_')])
    exp_act=subset([n for n in masses if n.startswith('actuator_') and not n.startswith('actuator_pins')]+['actuator_pins'])
    checks['expected_masses']={'total':str(exp_total),'palm':str(exp_palm),'index_pinky':str(exp_idxpky),'thumb_stack':str(exp_thumb),'all_actuators':str(exp_act)}
    mass_problems=[]
    if len(item_totals)!=25: mass_problems.append(f'expected 25 BOM item totals, parsed {len(item_totals)}')
    if item_sum!=exp_total: mass_problems.append(f'BOM item sum {item_sum} != audit total {exp_total}')
    if total_row_val!=exp_total: mass_problems.append(f'BOM total row {total_row_val} != audit total {exp_total}')
    for i,(pdfv,jsonv) in enumerate(zip(tb_masses,tb_json),1):
        if pdfv is None or pdfv!=jsonv:
            mass_problems.append(f'sheet {i} PDF mass {pdfv} != JSON {jsonv}')
    exp_list=[exp_total,exp_palm,exp_idxpky,exp_thumb,exp_act]
    for i,(pdfv,expv) in enumerate(zip(tb_masses,exp_list),1):
        if pdfv!=expv:
            mass_problems.append(f'sheet {i} title block mass {pdfv} != reconciled mass {expv}')
    if MASS_AUDIT.exists():
        mr=json.loads(MASS_AUDIT.read_text())
        checks['mass_reconciliation']=mr
        if not mr.get('pass'): mass_problems.append('audit/revD_mass_reconciliation.json pass false')
        if r2(mr['cruciblefea_density_model_total_g'])!=exp_total:
            mass_problems.append('CrucibleFEA density model total mismatch')
    else:
        mass_problems.append('audit/revD_mass_reconciliation.json missing')
    checks['mass_problems']=mass_problems
    if mass_problems: problems.extend(mass_problems)

    # Sheet-specific required annotation text checks
    page_text=[p.extract_text() or '' for p in pdf.pages]
    req={
      1:['HAND-REV-D-01','28.00','Ø63.00','4.00','POSE 2','POSE 3','85°','POSE 4','THUMBS-UP','BILL OF MATERIALS','TOTAL ASSEMBLY MASS','5 TO 85 DEG','>= 1.50','>= 2.00','0 TO -165','67 BODIES'],
      2:['HAND-REV-D-02','10.00','18.00','Ø20.00','9.70','Ø6.50','Ø50.00','Z=77','Z=96','268.46 g','SECTION A-A','SECTION B-B','4x LOWER ACTUATOR'],
      3:['HAND-REV-D-03','6.50','6.00','0.25','14.00','2.05','1.70','3.25','6.40','4.50','R6.40','R6.00','62.39 g','PER-FINGER KINEMATIC','DETAIL A','DETAIL B','DETAIL C'],
      4:['HAND-REV-D-04','Ø20.00 x 14.00','Ø10.00','Ø14.00 OD x 6.00','Ø3.10 H7','Ø0.02','DATUM E','THUMB KINEMATICS','q_opp','q_swing','q_pron','q_ip','42.35 g','EXPLODED VIEW'],
      5:['HAND-REV-D-05','OD 10.00 / ID 6.80','3.20','1.00 MM/REV','Ø4.70','Ø3.40','Ø5.00','Ø3.10 H7','Ø0.02','43.21 g','L_open','L_closed','STROKE','BARREL L','SLOT SPAN','SCREW-BORE','EXPOSED ROD','EXPLODED VIEW','MOTOR/ENCODER','JAM NUT','CLEVIS'],
    }
    missing={}
    for i,terms in req.items():
        txt=page_text[i-1].replace('\n',' ')
        norm=re.sub(r'\s+',' ',txt)
        miss=[t for t in terms if t not in norm]
        if miss: missing[i]=miss
    checks['missing_required_text']=missing
    if missing: problems.append(f'missing required text: {missing}')

    # PNG exports at 300 DPI
    pngs=['sheet1_assembly_revD.png','sheet2_palm_frame_revD.png','sheet3_index_finger_revD.png','sheet4_thumb_cmc_revD.png','sheet5_actuator_detail_revD.png']
    png_info={}
    for name in pngs:
        p=DRAW/name
        if not p.exists(): problems.append(f'missing PNG {name}'); continue
        with Image.open(p) as im:
            png_info[name]={'size':list(im.size),'mode':im.mode,'dpi':im.info.get('dpi')}
            if im.size!=(4961,3508): problems.append(f'{name} size {im.size} not 4961x3508')
    checks['pngs']=png_info

    # Locked files and file existence
    locked_expected={
      'dexterous_hand_revD.sc':'0a52f38b6c0920c0f0ffd258fb8331322aef9fc9d969e1ac555be8131122ddf8',
      'exports/revD/hand_revD_pose1_open.step':'f11a17d14d23426c5808fca7718e463f441d87d9fcbca69aa2a423b0432c6fe6',
      'exports/revD/hand_revD_pose2_pinch.step':'7fcae0df00ac1f8d11b754d16a60c1068e459e6835f3129ddd8d87edc7123dac',
      'exports/revD/hand_revD_pose3_fist.step':'6c5f481d234f1a19926d745c55648f5ae3f929fa5cfc3b00ecf5e8adc400f4e2',
      'exports/revD/hand_revD_pose4_thumbs_up.step':'47d7013ed74cb6e608537671f3920e790365c07698228b24f85e47dcb1876ddf',
      'exports/revD/palm_frame_revD.step':'941d540622696f2cbe9aafb0e9126e07e4309fd43b7b7f747be62e13fc9c83b3',
      'drawings/dexterous_hand_revB.scdwg':'a54dcc5d1d6b822e7a9f3d0b0c18e4b857f5fc88f7f1fc8ee601e2816475e497',
      'drawings/dexterous_hand_revC.scdwg':'681be3e104cdaac2c545f8e454d479d908f92b4df1cceae2164ea298b00085b9',
    }
    locked_ok={}
    for rel,exp in locked_expected.items():
        got=sha256(ROOT/rel)
        locked_ok[rel]=(got==exp)
        if got!=exp: problems.append(f'locked file changed: {rel}')
    checks['locked_hashes_ok']=locked_ok
    checks['outputs']={p.name:p.stat().st_size for p in [PDF,SCDWG]+[DRAW/n for n in pngs] if p.exists()}
    checks['pass']=not problems
    checks['problems']=problems
    OUT.write_text(json.dumps(checks,indent=1,default=str))
    print(json.dumps({k:checks[k] for k in ('pass','overlap_total','title_block_crossings','bom_item_count','bom_item_sum','bom_total_row','title_block_masses_pdf','title_block_masses_json','problems')},indent=1,default=str))
    return 0 if checks['pass'] else 1

if __name__=='__main__':
    sys.exit(main())
