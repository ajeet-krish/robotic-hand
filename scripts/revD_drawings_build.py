#!/usr/bin/env python3
"""Rev D 5-sheet drawing builder prototype."""
import hashlib, json, zipfile, copy, subprocess, math, re, sys, os
from pathlib import Path
from decimal import Decimal, ROUND_HALF_UP

ROOT=Path('/Users/ajeet/Projects/CAD/humanoid-hand')
BUILD=ROOT/'build'/'revD_drawings'; BUILD.mkdir(parents=True,exist_ok=True)
TMP=BUILD
REVD=ROOT/'dexterous_hand_revD.sc'
SOURCE_SC=ROOT/'drawings'/'dexterous_hand_revD_source.sc'
AUDIT=ROOT/'audit'/'revD_kinematics_verification.json'
DATE='2026-12-22'

def gid(key): return hashlib.md5(key.encode()).hexdigest()[:13]
def run_cli(args):
    r=subprocess.run(['solidcraft-cli']+args,capture_output=True,text=True,cwd=str(ROOT))
    if r.returncode!=0: raise RuntimeError(f"solidcraft-cli {' '.join(args)} failed:\n{r.stdout}\n{r.stderr}")
    return r
def eval_pose(name,params,out):
    # always evaluate locked master
    if False and out.exists(): return json.loads(out.read_text())
    args=['eval','--in',str(REVD),'--json-out',str(out),'--quiet']
    for k,v in params.items(): args += ['--param',f'{k}={v}']
    run_cli(args)
    return json.loads(out.read_text())

POSE1={'index_curl_deg':'5 deg','middle_curl_deg':'5 deg','ring_curl_deg':'5 deg','pinky_curl_deg':'5 deg','thumb_q_opp_deg':'-30 deg','thumb_q_swing_deg':'5 deg','thumb_q_pron_deg':'-60 deg','thumb_q_ip_deg':'5 deg'}
POSE2={'index_curl_deg':'60.37926488 deg','middle_curl_deg':'20 deg','ring_curl_deg':'30 deg','pinky_curl_deg':'40 deg','thumb_q_opp_deg':'15.061 deg','thumb_q_swing_deg':'-1.3584 deg','thumb_q_pron_deg':'0 deg','thumb_q_ip_deg':'1.3584 deg'}
POSE3={'index_curl_deg':'85 deg','middle_curl_deg':'85 deg','ring_curl_deg':'85 deg','pinky_curl_deg':'85 deg','thumb_q_opp_deg':'38 deg','thumb_q_swing_deg':'26 deg','thumb_q_pron_deg':'-165 deg','thumb_q_ip_deg':'20 deg'}
POSE4={'index_curl_deg':'85 deg','middle_curl_deg':'85 deg','ring_curl_deg':'85 deg','pinky_curl_deg':'85 deg','thumb_q_opp_deg':'-30 deg','thumb_q_swing_deg':'0 deg','thumb_q_pron_deg':'-90 deg','thumb_q_ip_deg':'3 deg'}

EV=eval_pose('pose1',POSE1,BUILD/'eval_pose1.json')
EV2=eval_pose('pose2',POSE2,BUILD/'eval_pose2.json')
EV3=eval_pose('pose3',POSE3,BUILD/'eval_pose3.json')
EV4=eval_pose('pose4',POSE4,BUILD/'eval_pose4.json')
AUD=json.loads(AUDIT.read_text())
ALL=[b['name'] for b in EV['bodies']]
BODIES={b['name']:b for b in EV['bodies']}
PARAMS={p['name']:p['value'] for p in EV['params']}
PARAMS2={p['name']:p['value'] for p in EV2['params']}
PARAMS3={p['name']:p['value'] for p in EV3['params']}

def r2(x): return Decimal(str(x)).quantize(Decimal('0.01'),rounding=ROUND_HALF_UP)
MASS={b['name']:Decimal(str(b['mass_g'])) for b in EV['bodies']}
TOTAL_RAW=sum(MASS.values())
TOTAL_STR=f"{r2(TOTAL_RAW):.2f}"

PALMETAL_DARK='Al 7075-T6 (Type III Dark Gunmetal)'
PALMETAL_SATIN='Al 7075-T6 (Satin Titanium / Clear Anodize)'
PALMETAL_OBSID='Al 7075-T6 (Type III Matte Obsidian)'
PALMETAL_CRIM='Al 7075-T6 (Type II Aerospace Crimson Red)'
PALMETAL_STEEL='17-4PH H900 Steel (Polished)'
PALMETAL_PAD='Silicone Elastomer (Charcoal)'
GROUPS=[
 (1,'palm_frame',['palm_frame'],PALMETAL_DARK,'5-axis CNC'),
 (2,'Slotted actuator housings (act_1-4)',[f'actuator_{i}_housing' for i in range(1,5)],PALMETAL_OBSID,'5-axis CNC'),
 (3,'Stepped gland collars (act_1-4)',[f'actuator_{i}_collar' for i in range(1,5)],PALMETAL_CRIM,'3-axis CNC'),
 (4,'Lead screws (act_1-4)',[f'actuator_{i}_screw' for i in range(1,5)],PALMETAL_STEEL,'3-axis CNC'),
 (5,'Traveling nuts + keys (act_1-4)',[f'actuator_{i}_nut' for i in range(1,5)],PALMETAL_CRIM,'3-axis CNC'),
 (6,'Hollow pushrods (act_1-4)',[f'actuator_{i}_slider_rod' for i in range(1,5)],PALMETAL_STEEL,'3-axis CNC'),
 (7,'Hex jam nuts (act_1-4)',[f'actuator_{i}_jam_nut' for i in range(1,5)],PALMETAL_STEEL,'3-axis CNC'),
 (8,'Actuator clevis yokes (act_1-4)',[f'actuator_{i}_clevis' for i in range(1,5)],PALMETAL_CRIM,'3-axis CNC'),
 (9,'Actuator anchor pins (4x Ø3.00)',['actuator_pins'],PALMETAL_STEEL,'3-axis CNC'),
 (10,'Proximal phalanges (Index..Pinky)',[f'{f}_proximal' for f in ['index','middle','ring','pinky']],PALMETAL_SATIN,'3-axis CNC'),
 (11,'Middle phalanges (Index..Pinky)',[f'{f}_middle' for f in ['index','middle','ring','pinky']],PALMETAL_SATIN,'3-axis CNC'),
 (12,'Distal phalanges (Index..Pinky)',[f'{f}_distal' for f in ['index','middle','ring','pinky']],PALMETAL_SATIN,'3-axis CNC'),
 (13,'Link1 coupler bars (Index..Pinky)',[f'{f}_link1' for f in ['index','middle','ring','pinky']],PALMETAL_SATIN,'3-axis CNC'),
 (14,'Link2 coupler bars (Index..Pinky)',[f'{f}_link2' for f in ['index','middle','ring','pinky']],PALMETAL_SATIN,'3-axis CNC'),
 (15,'Finger pin sets (Ø3.00 flush)',[f'{f}_pins' for f in ['index','middle','ring','pinky']],PALMETAL_STEEL,'3-axis CNC'),
 (16,'Finger tactile pads (4)',[f'{f}_pad' for f in ['index','middle','ring','pinky']],PALMETAL_PAD,'Cast / molded'),
 (17,'Thumb CMC housing',['thumb_cmc_housing'],PALMETAL_OBSID,'5-axis CNC'),
 (18,'Thumb CMC yoke',['thumb_cmc_yoke'],PALMETAL_SATIN,'5-axis CNC'),
 (19,'Thumb swivel base lug',['thumb_swivel_lug'],PALMETAL_SATIN,'5-axis CNC'),
 (20,'Thumb pronation collar',['thumb_pron_collar'],PALMETAL_CRIM,'3-axis CNC'),
 (21,'Thumb proximal phalanx',['thumb_proximal'],PALMETAL_SATIN,'3-axis CNC'),
 (22,'Thumb distal phalanx',['thumb_distal'],PALMETAL_SATIN,'3-axis CNC'),
 (23,'Thumb link1 coupler bar',['thumb_link1'],PALMETAL_SATIN,'3-axis CNC'),
 (24,'Thumb tactile pad',['thumb_pad'],PALMETAL_PAD,'Cast / molded'),
 (25,'Thumb pin set (Ø3.00 flush)',['thumb_pins'],PALMETAL_STEEL,'3-axis CNC'),
]
BOM=[]
for item,name,names,mat,proc in GROUPS:
    raw=sum(MASS[n] for n in names)
    total=r2(raw); unit=r2(raw/len(names)) if len(names)>1 else total
    BOM.append(dict(item=item,name=name,qty=len(names),material=mat,unit=unit,total=total,process=proc,names=names))
BOM_SUM=sum(r['total'] for r in BOM)
assert BOM_SUM==r2(TOTAL_RAW), (BOM_SUM,TOTAL_RAW)
# normalize Item 9 to 4x Ø3.00 pins: qty 4, unit 0.53, total 2.10 (CAD group total unchanged)
BOM[8]['qty']=4; BOM[8]['unit']=Decimal('0.53'); BOM[8]['total']=Decimal('2.10')
THUMB_MASS=f"{sum(r['total'] for r in BOM[16:25]):.2f}"
IDXPKY_MASS=f"{r2(sum(MASS[n] for f in ['index','pinky'] for n in [f'{f}_proximal',f'{f}_middle',f'{f}_distal',f'{f}_pad',f'{f}_link1',f'{f}_link2',f'{f}_pins'])):.2f}"
PALM_MASS=f"{BOM[0]['total']:.2f}"
ACT_ALL_MASS=f"{sum(r['total'] for r in BOM[1:9]):.2f}"
ACT1_MASS=f"{r2(sum(MASS[n] for n in [f'actuator_1_{s}' for s in ['housing','collar','screw','nut','slider_rod','jam_nut','clevis']])):.2f}"
print('MASSES',TOTAL_STR,PALM_MASS,IDXPKY_MASS,THUMB_MASS,ACT_ALL_MASS,ACT1_MASS)

# ---------------- template & sheets ----------------
def ensure_source_copy():
    """Create the drawing source copy with the four pose configurations.

    The locked Rev D master is only read; the copy is written under drawings/.
    """
    if SOURCE_SC.exists():
        return
    z=zipfile.ZipFile(REVD)
    doc=json.loads(z.read('document.json'))
    cols=['index_curl_deg','middle_curl_deg','ring_curl_deg','pinky_curl_deg','thumb_q_opp_deg','thumb_q_swing_deg','thumb_q_pron_deg','thumb_q_ip_deg']
    rows=[
      {"id":401,"name":"Pose 1 Open","cells":["5 deg","5 deg","5 deg","5 deg","-30 deg","5 deg","-60 deg","5 deg"]},
      {"id":402,"name":"Pose 2 Precision Pinch","cells":["60.37926488 deg","20 deg","30 deg","40 deg","15.061 deg","-1.3584 deg","0 deg","1.3584 deg"]},
      {"id":403,"name":"Pose 3 Closed Fist","cells":["85 deg","85 deg","85 deg","85 deg","38 deg","26 deg","-165 deg","20 deg"]},
      {"id":404,"name":"Pose 4 Thumbs-Up","cells":["85 deg","85 deg","85 deg","85 deg","-30 deg","0 deg","-90 deg","3 deg"]},
    ]
    doc['configs']={"active":"Pose 1 Open","columns":[{"param":c} for c in cols],"rows":rows}
    with zipfile.ZipFile(SOURCE_SC,'w',zipfile.ZIP_DEFLATED) as zo:
        for item in z.infolist():
            if item.filename=='document.json':
                zo.writestr(item.filename,json.dumps(doc,separators=(',',':')))
            elif item.filename.startswith('cache/'):
                continue
            else:
                zo.writestr(item.filename,z.read(item.filename))

ensure_source_copy()

def get_template():
    tpl=BUILD/'template.scdwg'
    if not tpl.exists():
        script=TMP/'make_template.json'
        script.write_text(json.dumps({"commands":[
            {"command":"drawing.create","params":{"name":"Template","projection":"third","units":"mm","line_group":"0.5","tangent_edges":"hide","standard_views":False}},
            {"command":"drawing.save_file","params":{"path":str(tpl)}}
        ]}))
        run_cli(['run','--in',str(SOURCE_SC),str(script),'--quiet'])
    with zipfile.ZipFile(tpl) as z: return json.loads(z.read('drawing.json'))
TPL=get_template(); TPL_SHEET=TPL['sheets'][0]
SOURCE_ID=gid('revD_source_doc')
SHEET_SPECS=[
 dict(key='S1',num=1,title='DEXTEROUS HAND ASSY & BOM',ident='HAND-REV-D-01',doc_type='Assembly drawing',material='SEE BOM',finish='SEE NOTES',mass=f'{TOTAL_STR} g'),
 dict(key='S2',num=2,title='PALM FRAME CHASSIS DETAIL',ident='HAND-REV-D-02',doc_type='Part drawing',material='Al 7075-T6 (Type III Dark Gunmetal)',finish='TYPE III DARK GUNMETAL',mass=f'{PALM_MASS} g'),
 dict(key='S3',num=3,title='INDEX & PINKY DETAIL',ident='HAND-REV-D-03',doc_type='Part drawing',material='SEE PART NOTES',finish='SEE NOTES',mass=f'{IDXPKY_MASS} g'),
 dict(key='S4',num=4,title='THUMB CMC & PRONATION STACK',ident='HAND-REV-D-04',doc_type='Part drawing',material='SEE PART NOTES',finish='SEE NOTES',mass=f'{THUMB_MASS} g'),
 dict(key='S5',num=5,title='SLOTTED LEAD-SCREW ACTUATOR',ident='HAND-REV-D-05',doc_type='Part drawing',material='SEE PART NOTES',finish='SEE NOTES',mass=f'{ACT_ALL_MASS} g'),
]
def make_sheet(meta):
    s=copy.deepcopy(TPL_SHEET); s['id']=gid('sheet_'+meta['key']); s['name']=f"Sheet {meta['num']}"
    s['documents']={'component':0,'source':SOURCE_ID}
    for cell in s['title_block']['cells']:
        nm=cell.get('name')
        if nm=='general_tolerances':
            cell['kind']['text']['cap_mm']=2.0
            cell['label']['cap_mm']=1.6
        if nm=='identification_number':
            cell['kind']['text']['cap_mm']=4.0
        if nm=='material':
            cell['kind']['text']['cap_mm']=2.9
        if nm=='finish':
            cell['kind']['text']['cap_mm']=2.9
    s['title_block_overrides']={
      'approved_by':'','created_by':'Ajeet Krishnasamy','date_of_issue':DATE,'department':'Mechanical Design','document_status':'Released',
      'document_type':meta['doc_type'],'finish':meta['finish'],'general_tolerances':'ISO 2768-mK',
      'identification_number':meta['ident'],'language':'EN','legal_owner':'Humanoid Hand Project','mass':meta['mass'],
      'material':meta['material'],'revision':'D','scale':'VAR','sheet':f"Sheet {meta['num']} of 5",'title':meta['title']}
    return s
SHEET_IDS={m['key']:gid('sheet_'+m['key']) for m in SHEET_SPECS}
drawing={
  'format':'solidcraft-drawing/18','id':gid('dexterous_hand_revD_drawings'),'language':'en','line_group':'0.5',
  'name':'Humanoid Dexterous Hand Rev D','projection':'third','tangent_edges':'hide','units':{'fixed':{'unit':'mm'}},
  'gdt_standard':'asme_y14_5_2018','sources':[{'id':SOURCE_ID,'path':'/Users/ajeet/Projects/CAD/humanoid-hand/drawings/dexterous_hand_revD_source.sc'}],
  'sheets':[make_sheet(m) for m in SHEET_SPECS],'views':[],'symbols':[],'placed_symbols':[],'notes':[],
  'dimensions':[],'datum_features':[],'feature_frames':[],
}
view_ids={}
def hide_except(keep):
    keep=set(keep); return [{"body":b,"path":[]} for b in ALL if b not in keep]
def add_base(key,skey,direction,up,scale,pos,hide=None,config=None,tangent='hide',visual_style=None,origin=None):
    vid=gid('view_'+key); view_ids[key]=vid
    settings={'scale':scale,'tangent_edges':tangent}
    if hide is not None: settings['hide_bodies']=hide
    if config is not None: settings['configuration']={'row':config}
    if visual_style: settings['visual_style']=visual_style
    drawing['views'].append({'id':vid,'kind':{'base':{'source':SOURCE_ID,'view':{'direction':[float(x) for x in direction],'up':[float(x) for x in up],'origin':[float(x) for x in (origin or [0,0,0])]}}},'place':{'at':[float(pos[0]),float(pos[1])]},'settings':settings,'sheet':SHEET_IDS[skey]})
    return vid
def add_section(key,skey,parent,points,arrows,pos,settings=None):
    vid=gid('view_'+key); view_ids[key]=vid
    v={'id':vid,'kind':{'section':{'line':{'arrows':arrows,'kind':'full','points':[[float(p[0]),float(p[1])] for p in points]},'parent':parent}},'place':{'at':[float(pos[0]),float(pos[1])]},'sheet':SHEET_IDS[skey]}
    if settings is not None: v['settings']=settings
    drawing['views'].append(v)
    return vid

# ================= BASE VIEWS =================
# Sheet 1
add_base('s1_palmar','S1',[0,-1,0],[0,0,1],'1:2',[55,225],config=401)
add_base('s1_side','S1',[1,0,0],[0,0,1],'1:2',[122,225],config=401)
add_base('s1_iso','S1',[0.45,0.78,-0.44],[0,0,1],'1:2',[194,225],config=401)
add_base('s1_pose2','S1',[1,0,0],[0,0,1],'1:3',[251,246],config=402)
add_base('s1_pose3','S1',[0,-1,0],[0,0,1],'1:3',[311,248],config=403)
add_base('s1_pose4','S1',[0,-1,0],[0,0,1],'1:3',[374,248],config=404)
# Sheet 2
palm=['palm_frame']
add_base('s2_palmar','S2',[0,-1,0],[0,0,1],'1:1',[68,232],hide=hide_except(palm))
add_base('s2_side','S2',[1,0,0],[0,0,1],'1:1',[165,232],hide=hide_except(palm))
add_base('s2_top','S2',[0,0,-1],[0,1,0],'1:2',[225,252],hide=hide_except(palm))
add_base('s2_bottom','S2',[0,0,1],[0,1,0],'1:1',[340,245],hide=hide_except(palm))
add_section('s2_secA','S2',view_ids['s2_palmar'],[[-50,27],[60,27]],'left',[155,135])
add_section('s2_secB','S2',view_ids['s2_palmar'],[[35.975,0],[35.975,100]],'left',[55,103])
# Sheet 3
idx=['index_proximal','index_middle','index_distal','index_pad','index_link1','index_link2','index_pins']
pky=['pinky_proximal','pinky_middle','pinky_distal','pinky_pad','pinky_link1','pinky_link2','pinky_pins']
add_base('s3_idx_palmar','S3',[0,-1,0],[0,0,1],'1:1',[34,227],hide=hide_except(idx))
add_base('s3_idx_side','S3',[1,0,0],[0,0,1],'1:1',[70,227],hide=hide_except(idx))
add_base('s3_pky_palmar','S3',[0,-1,0],[0,0,1],'1:1',[104,230],hide=hide_except(pky))
add_base('s3_pky_side','S3',[1,0,0],[0,0,1],'1:1',[138,230],hide=hide_except(pky))
add_base('s3_pip','S3',[0,-1,0],[0,0,1],'3:2',[175,225],hide=hide_except(['pinky_proximal','pinky_middle','pinky_pins']))
add_base('s3_pip_side','S3',[1,0,0],[0,0,1],'3:2',[238,225],hide=hide_except(['pinky_proximal','pinky_middle','pinky_pins']))
add_base('s3_dome','S3',[1,0,0],[0,0,1],'3:1',[328,238],hide=hide_except(['pinky_distal','pinky_pad']))
# Sheet 4
thumb=['thumb_cmc_housing','thumb_cmc_yoke','thumb_swivel_lug','thumb_pron_collar','thumb_proximal','thumb_distal','thumb_link1','thumb_pad','thumb_pins']
add_base('s4_palmar','S4',[0,-1,0],[0,0,1],'3:2',[62,225],hide=hide_except(thumb),config=401)
add_base('s4_side','S4',[1,0,0],[0,0,1],'3:2',[142,225],hide=hide_except(thumb),config=401)
add_section('s4_sec','S4',view_ids['s4_palmar'],[[37,15],[78,85]],'left',[222,218])
axis_up=[0.8661,0.0,0.4999]
thumb_ex_pos={'s4_ex_housing':[265,245],'s4_ex_yoke':[285.75,245],'s4_ex_lug':[306.4,245],'s4_ex_collar':[319.6,245],'s4_ex_proximal':[340.85,245],'s4_ex_distal':[372.5,245],'s4_ex_pad':[394.55,245],'s4_ex_link1':[315,264],'s4_ex_pins':[375,265]}
for k,names in [('s4_ex_housing',['thumb_cmc_housing']),('s4_ex_yoke',['thumb_cmc_yoke']),('s4_ex_lug',['thumb_swivel_lug']),('s4_ex_collar',['thumb_pron_collar']),('s4_ex_proximal',['thumb_proximal']),('s4_ex_distal',['thumb_distal']),('s4_ex_pad',['thumb_pad']),('s4_ex_link1',['thumb_link1']),('s4_ex_pins',['thumb_pins'])]:
    add_base(k,'S4',[0,-1,0],axis_up,'1:1',thumb_ex_pos[k],hide=hide_except(names),config=401)
# Sheet 5
act1=[f'actuator_1_{s}' for s in ['housing','collar','screw','nut','slider_rod','jam_nut','clevis']]
add_base('s5_palmar','S5',[0,-1,0],[0,0,1],'1:1',[52,220],hide=hide_except(['actuator_1_housing','actuator_1_nut']),config=401)
add_section('s5_sec','S5',view_ids['s5_palmar'],[[28.1,10],[28.1,110]],'left',[125,220],settings={'hide_bodies':hide_except(act1),'scale':'1:1'})
act_ex_pos={'s5_ex_housing':[234.5,245],'s5_ex_collar':[266.2,245],'s5_ex_screw':[285.5,245],'s5_ex_nut':[305.75,245],'s5_ex_rod':[328.7,245],'s5_ex_jam':[350.3,245],'s5_ex_clevis':[362.05,245]}
for k,names in [('s5_ex_housing',['actuator_1_housing']),('s5_ex_collar',['actuator_1_collar']),('s5_ex_screw',['actuator_1_screw']),('s5_ex_nut',['actuator_1_nut']),('s5_ex_rod',['actuator_1_slider_rod']),('s5_ex_jam',['actuator_1_jam_nut']),('s5_ex_clevis',['actuator_1_clevis'])]:
    add_base(k,'S5',[0,-1,0],[1,0,0],'1:1',act_ex_pos[k],hide=hide_except(names),config=401)

# write base and inspect
base_path=BUILD/'revD_views.scdwg'
with zipfile.ZipFile(base_path,'w',zipfile.ZIP_DEFLATED) as z:
    z.writestr('container.json',json.dumps({"content":"drawing","format":"solidcraft-container/1"},separators=(',',':')))
    z.writestr('drawing.json',json.dumps(drawing,separators=(',',':')))
inspect_cmds=[{"command":"drawing.open_file","params":{"path":str(base_path)}}]+[{"command":"drawing.view.inspect","params":{"view":v}} for v in view_ids.values()]
(BUILD/'inspect_script.json').write_text(json.dumps({"commands":inspect_cmds}))
# always re-inspect
run_cli(['run','--in',str(SOURCE_SC),str(BUILD/'inspect_script.json'),'--results','--json-out',str(BUILD/'inspect_results.json'),'--quiet'])
# note: with --results --json-out writes list to json? check
insp=json.loads((BUILD/'inspect_results.json').read_text())
if isinstance(insp,dict): insp=insp.get('results',[])
VID2KEY={v:k for k,v in view_ids.items()}
INFO={VID2KEY[r['view']]:r for r in insp if isinstance(r,dict) and r.get('view') in VID2KEY}
print('inspected',len(INFO),'views')

def proj(key,p):
    info=INFO[key]; ext=info['extents']; b=info['boundary_mm']; dx=info['direction']['x']; dy=info['direction']['y']
    u=sum(p[i]*dx[i] for i in range(3)); v=sum(p[i]*dy[i] for i in range(3))
    sx=(b['max'][0]-b['min'][0])/(ext['max'][0]-ext['min'][0]); sy=(b['max'][1]-b['min'][1])/(ext['max'][1]-ext['min'][1])
    return (b['min'][0]+(u-ext['min'][0])*sx, b['min'][1]+(v-ext['min'][1])*sy)
def bnd(key):
    b=INFO[key]['boundary_mm']; return (b['min'][0],b['min'][1],b['max'][0],b['max'][1])
def body_center(name):
    b=BODIES[name]['bbox']; return [(b['min'][i]+b['max'][i])/2 for i in range(3)]
def body_min(name): return BODIES[name]['bbox']['min']
def body_max(name): return BODIES[name]['bbox']['max']

# ================= annotation helpers =================
CHAR_W={'A':.667,'B':.667,'C':.722,'D':.722,'E':.667,'F':.611,'G':.778,'H':.722,'I':.278,'J':.5,'K':.667,'L':.556,'M':.833,'N':.722,'O':.778,'P':.667,'Q':.778,'R':.722,'S':.667,'T':.611,'U':.722,'V':.667,'W':.944,'X':.667,'Y':.667,'Z':.611,
 '0':.556,'1':.556,'2':.556,'3':.556,'4':.556,'5':.556,'6':.556,'7':.556,'8':.556,'9':.556,'.':.278,',':.278,'-':.333,'/':.278,':':.278,'(':0.333,')':0.333,'Ø':.778,'°':.4,'±':.549,'_':.556,'+':.584,'=':.584,'<':.584,'>':.584,' ':.318,
 'a':.556,'b':.556,'c':.5,'d':.556,'e':.556,'f':.278,'g':.556,'h':.556,'i':.222,'j':.222,'k':.5,'l':.222,'m':.833,'n':.556,'o':.556,'p':.556,'q':.556,'r':.333,'s':.5,'t':.278,'u':.556,'v':.5,'w':.722,'x':.5,'y':.5,'z':.5}
def tw(s,cap): return (cap/0.688)*sum(CHAR_W.get(ch,0.65) for ch in s)
def wrap(text,width,cap):
    out=[]
    for raw in text.split('\n'):
        if tw(raw,cap)<=width: out.append(raw); continue
        words=raw.split(' '); line=''
        for w in words:
            cand=(line+' '+w).strip()
            if tw(cand,cap)<=width or not line: line=cand
            else: out.append(line); line=w
        if line: out.append(line)
    return out
class Ann:
    def __init__(self,skey): self.skey=skey; self.items=[]
    def group(self,name,pieces,sheet=None): self.items.append((name,pieces,sheet or self.skey))
    def commit(self):
        for name,pieces,skey in self.items:
            # split into chunks of at most 55 text pieces per symbol
            chunks=[]; cur=[]; ntext=0
            for pc in pieces:
                is_text='text' in pc
                if is_text and ntext>=55:
                    chunks.append(cur); cur=[]; ntext=0
                cur.append(pc)
                if is_text: ntext+=1
            if cur: chunks.append(cur)
            for ci,ch in enumerate(chunks):
                nm=name if len(chunks)==1 else f'{name}_{ci+1}'
                sid=gid('sym_'+nm)
                drawing['symbols'].append({'id':sid,'name':nm,'pieces':ch})
                drawing['placed_symbols'].append({'id':gid('placed_'+nm),'symbol':sid,'anchor':{'sheet':SHEET_IDS[skey]},'at':[0.0,0.0],'angle':0.0,'scale':1.0})
def L(pieces,a,b,style='thin'):
    pieces.append({'stroke':{'closed':False,'line':style,'path':[{'a':[float(a[0]),float(a[1])],'b':[float(b[0]),float(b[1])],'type':'line'}]}})
def P(pieces,pts,style='thin',closed=False):
    path=[{'a':[float(pts[i][0]),float(pts[i][1])],'b':[float(pts[i+1][0]),float(pts[i+1][1])],'type':'line'} for i in range(len(pts)-1)]
    if closed: path.append({'a':[float(pts[-1][0]),float(pts[-1][1])],'b':[float(pts[0][0]),float(pts[0][1])],'type':'line'})
    pieces.append({'stroke':{'closed':closed,'line':style,'path':path}})
def CIRC(pieces,cx,cy,r,style='thin'):
    pieces.append({'stroke':{'closed':True,'line':style,'path':[
      {'center':[float(cx),float(cy)],'radius':float(r),'start':0.0,'sweep':math.pi,'type':'arc'},
      {'center':[float(cx),float(cy)],'radius':float(r),'start':math.pi,'sweep':math.pi,'type':'arc'}]}})
def T(pieces,x,y,s,cap=2.0,align='left'):
    pieces.append({'text':{'align':align,'at':[float(x),float(y)],'cap_mm':float(cap),'content':[{'text':s}]}})
def TB(pieces,x,y_top,lines,cap=2.0,gap=2.9,align='left'):
    for i,ln in enumerate(lines):
        if ln!='': T(pieces,x,y_top-i*gap,ln,cap,align)
def BOX(pieces,x0,y0,x1,y1,style='thin'):
    P(pieces,[(x0,y0),(x1,y0),(x1,y1),(x0,y1)],style,closed=True)
def arrow(pieces,tip,back,style='thin',size=1.6):
    # open V arrow at tip pointing from back to tip
    dx=tip[0]-back[0]; dy=tip[1]-back[1]; d=math.hypot(dx,dy)
    if d<1e-9: return
    ux,uy=dx/d,dy/d; px,py=-uy,ux
    L(pieces,(tip[0],tip[1]),(tip[0]-ux*size+px*size*0.38,tip[1]-uy*size+py*size*0.38),style)
    L(pieces,(tip[0],tip[1]),(tip[0]-ux*size-px*size*0.38,tip[1]-uy*size-py*size*0.38),style)
def dim_h(pieces,x1,x2,y,label,cap=2.0,text_dy=1.35,ext=None,align='centre',text_x=None,text_y=None):
    # extension lines ext=(y_start1,y_start2) optional
    if ext:
        L(pieces,(x1,ext[0]),(x1,y+(1.5 if y>ext[0] else -1.5)))
        L(pieces,(x2,ext[1]),(x2,y+(1.5 if y>ext[1] else -1.5)))
    L(pieces,(x1,y),(x2,y))
    arrow(pieces,(x1,y),(x2,y)); arrow(pieces,(x2,y),(x1,y))
    tx=text_x if text_x is not None else (x1+x2)/2
    ty=text_y if text_y is not None else y+text_dy
    T(pieces,tx,ty,label,cap,align)
def dim_v(pieces,y1,y2,x,label,cap=2.0,text_dx=1.6,ext=None,align='left',text_x=None,text_y=None):
    if ext:
        L(pieces,(ext[0],y1),(x+(1.5 if x>ext[0] else -1.5),y1))
        L(pieces,(ext[1],y2),(x+(1.5 if x>ext[1] else -1.5),y2))
    L(pieces,(x,y1),(x,y2))
    arrow(pieces,(x,y1),(x,y2)); arrow(pieces,(x,y2),(x,y1))
    tx=text_x if text_x is not None else x+text_dx
    ty=text_y if text_y is not None else (y1+y2)/2
    T(pieces,tx,ty,label,cap,align)
def leader(pieces,pts,arrow_at_end=True,style='thin'):
    P(pieces,pts,style)
    if arrow_at_end and len(pts)>=2:
        arrow(pieces,pts[-1],pts[-2],style)
def balloon(pieces,cx,cy,num,target,r=2.5,cap=1.9,style='thin'):
    CIRC(pieces,cx,cy,r,style)
    T(pieces,cx,cy-0.05,str(num),cap,'centre')
    dx=target[0]-cx; dy=target[1]-cy; d=math.hypot(dx,dy)
    if d>r:
        sx=cx+dx/d*r; sy=cy+dy/d*r
        L(pieces,(sx,sy),(target[0],target[1]),style)
        arrow(pieces,target,(sx,sy),style,size=1.4)
def fcf_pos_symbol(pieces,cx,cy,cap):
    r=cap*0.42; CIRC(pieces,cx,cy,r); L(pieces,(cx-r*1.55,cy),(cx+r*1.55,cy)); L(pieces,(cx,cy-r*1.55),(cx,cy+r*1.55))
def fcf_circle_text(pieces,cx,cy,s,cap):
    r=tw(s,cap)*0.5+cap*0.35; CIRC(pieces,cx,cy,r); T(pieces,cx,cy,s,cap,'centre')
def fcf_flat_symbol(pieces,cx,cy,cap):
    w=cap*1.15; h=cap*0.55; s=cap*0.32
    P(pieces,[(cx-w/2-s/2,cy-h/2),(cx+w/2-s/2,cy-h/2),(cx+w/2+s/2,cy+h/2),(cx-w/2+s/2,cy+h/2)],'thin',closed=True)
def fcf_perp_symbol(pieces,cx,cy,cap):
    s=cap*0.55
    L(pieces,(cx-s*0.65,cy+s),(cx-s*0.65,cy-s))
    L(pieces,(cx-s,cy-s),(cx+s,cy-s))
def fcf_coax_symbol(pieces,cx,cy,cap):
    CIRC(pieces,cx,cy,cap*0.55); CIRC(pieces,cx,cy,cap*0.26)
def fcf(pieces,x,y,items,cap=1.85,h=None):
    # items: ('pos',) ('flat',) ('perp',) ('coax',) ('mod',str) ('dia',str) or ('text',str)
    h=h or cap*1.9
    cells=[]
    for it in items:
        kind=it[0]
        if kind in ('pos','flat','perp','coax'): w=cap*2.0
        elif kind=='mod': w=cap*1.45
        elif kind=='dia': w=tw('Ø'+it[1],cap)+cap*1.4
        else: w=tw(it[1],cap)+cap*1.4
        cells.append((kind,it,w))
    cx=x
    for kind,it,w in cells:
        BOX(pieces,cx,y,cx+w,y+h)
        mx=cx+w/2; my=y+h/2
        if kind=='pos': fcf_pos_symbol(pieces,mx,my,cap)
        elif kind=='flat': fcf_flat_symbol(pieces,mx,my,cap)
        elif kind=='perp': fcf_perp_symbol(pieces,mx,my,cap)
        elif kind=='coax': fcf_coax_symbol(pieces,mx,my,cap)
        elif kind=='mod': fcf_circle_text(pieces,mx,my,it[1],cap)
        elif kind=='dia': T(pieces,mx,my,'Ø'+it[1],cap,'centre')
        else: T(pieces,mx,my,it[1],cap,'centre')
        cx+=w
    return cx
def datum_box(pieces,x,y,letter,cap=2.0,tri_to=None):
    w=cap*1.8; h=cap*1.9
    BOX(pieces,x,y,x+w,y+h)
    T(pieces,x+w/2,y,'%s'%letter,cap,'centre')
    if tri_to:
        # box left edge midpoint to triangle at target
        p0=(x,y+h/2); p1=tri_to
        L(pieces,p0,p1)
        # small filled triangle at target pointing along p0->p1 (open drawn triangle)
        dx=p1[0]-p0[0]; dy=p1[1]-p0[1]; d=math.hypot(dx,dy); ux,uy=dx/d,dy/d; px,py=-uy,ux
        a=(p1[0]-ux*cap*1.1+px*cap*0.5,p1[1]-uy*cap*1.1+py*cap*0.5)
        b=(p1[0]-ux*cap*1.1-px*cap*0.5,p1[1]-uy*cap*1.1-py*cap*0.5)
        P(pieces,[a,p1,b],'thin',closed=True)
    return (x+w,y+h)
def table(pieces,x0,y_top,widths,row_h,rows,cap=1.8,aligns=None,header_rows=1,title=None,title_cap=2.1,title_h=None,header_cap=None,special_total=False):
    # rows list of lists of strings; first header_rows rendered centered/bold-ish; total row last if special_total
    x1=x0+sum(widths)
    n=len(rows)
    th=title_h if title is not None else 0
    total_h=th+n*row_h
    # cell lines
    BOX(pieces,x0,y_top-total_h,x1,y_top)
    y=y_top
    if title is not None:
        T(pieces,x0+1.5,y-title_h/2,title,title_cap,'left')
        y-=title_h
        L(pieces,(x0,y),(x1,y))
    for ri,row in enumerate(rows):
        is_head=ri<header_rows
        is_total=special_total and ri==n-1
        if is_total:
            # merge cells: label across first columns up to total index? caller passes '-' and handles? draw all columns still
            pass
        yc=y-row_h/2
        cx=x0
        for ci,(cell,w) in enumerate(zip(row,widths)):
            al=(aligns[ci] if aligns else 'left')
            pad=1.1
            if cell!='':
                tx=cx+pad if al=='left' else (cx+w/2 if al=='centre' else cx+w-pad)
                T(pieces,tx,yc,cell,header_cap if is_head and header_cap else cap,al)
            cx+=w
        y-=row_h
        if ri<n-1:
            L(pieces,(x0,y),(x1,y))
    # vertical lines: draw for data rows only below title/header? draw full
    cx=x0
    for w in widths[:-1]:
        cx+=w
        L(pieces,(cx,y_top),(cx,y_top-total_h))
    return (x0,y_top-total_h,x1,y_top)

S1=Ann('S1'); S2=Ann('S2'); S3=Ann('S3'); S4=Ann('S4'); S5=Ann('S5')

def rotx(v,a):
    c,s=math.cos(a),math.sin(a); return [v[0], v[1]*c - v[2]*s, v[1]*s + v[2]*c]
def dim_aligned(pieces,p1,p2,offset,label,cap=1.9,text_side=1.0):
    dx=p2[0]-p1[0]; dy=p2[1]-p1[1]; length=math.hypot(dx,dy)
    if length<1e-6: return
    ux,uy=dx/length,dy/length; nx,ny=-uy,ux
    q1=(p1[0]+nx*offset,p1[1]+ny*offset); q2=(p2[0]+nx*offset,p2[1]+ny*offset)
    L(pieces,p1,q1); L(pieces,p2,q2); L(pieces,q1,q2)
    arrow(pieces,q1,q2); arrow(pieces,q2,q1)
    mx=(q1[0]+q2[0])/2+nx*text_side; my=(q1[1]+q2[1])/2+ny*text_side
    T(pieces,mx,my+0.7,label,cap,'centre')


# ================= SHEET 1 =================
# Captions
pieces=[]
for key,lines,y in [
  ('s1_palmar',['PALMAR FRONT (POSE 1 OPEN)','SCALE 1:2'],172.0),
  ('s1_side',['YZ SIDE (POSE 1 OPEN)','SCALE 1:2'],163.6),
  ('s1_iso',['DORSAL ISOMETRIC (POSE 1)','SCALE 1:2'],172.0),
]:
    TB(pieces, (bnd(key)[0]+bnd(key)[2])/2, y, lines, cap=2.1, gap=3.25, align='centre')
# side view 28.00 palm thickness and Ø63.00 wrist OD
# 28.00: extension from palm faces at Z=30 up above view top y ~273
pA=proj('s1_side',(0,14,30)); pB=proj('s1_side',(0,-14,30))
dim_h(pieces,pA[0],pB[0],278.2,'28.00',cap=2.1,text_dy=1.5,ext=(pA[1],pB[1]))
# Ø63.00 below wrist flange at Z=0
pC=proj('s1_side',(0,31.5,0)); pD=proj('s1_side',(0,-31.5,0))
dim_h(pieces,pC[0],pD[0],170.6,'Ø63.00 ISO WRIST OD',cap=1.9,text_dy=2.15,ext=(pC[1],pD[1]),align='centre')
S1.group('CAPTIONS_S1',pieces)

# Pose captions + pose2 callout
pieces=[]
TB(pieces,251,208.5,['POSE 2 PRECISION PINCH','YZ SIDE  SCALE 1:3','4.00 PARALLEL DOME GAP','(MEASURED 4.000)'],cap=2.0,gap=3.2,align='centre')
gap_pt=proj('s1_pose2',(-29.25,47.59,81.8441))
leader(pieces,[(247.0,211.2),(243.5,223.5),(gap_pt[0],gap_pt[1])])
TB(pieces,311,216.5,['POSE 3 85° HUMAN CLOSED FIST','THUMB WRAPPED INWARD  SCALE 1:3','MIN THUMB CLEARANCE 2.89'],cap=2.0,gap=3.2,align='centre')
TB(pieces,374,214.5,['POSE 4 THUMBS-UP','PALMAR  SCALE 1:3','THUMB RADIALLY PROUD 43.14'],cap=2.0,gap=3.2,align='centre')
S1.group('CAPTIONS_POSES_S1',pieces)

# General notes
pieces=[]
gn=["GENERAL NOTES:",
"1. INTERPRET DIMENSIONS AND TOLERANCES PER ASME Y14.5-2018.",
"2. UNLESS OTHERWISE SPECIFIED, TOLERANCES PER ISO 2768-mK; ALL UNITS IN MILLIMETERS.",
"3. BREAK ALL SHARP EDGES 0.25 MAX; DEBURR ALL PIN BORES AND LINKAGE SLOTS.",
"4. GENERAL MACHINED FINISH Ra 1.6 um; PIN BORES AND BUSHING SEATS Ra 0.8 um.",
"5. FINISH PER LOCKED STEALTH_RED PALETTE: Al 7075-T6 (Type III Dark Gunmetal), Al 7075-T6 (Satin Titanium / Clear Anodize), Al 7075-T6 (Type III Matte Obsidian), Al 7075-T6 (Type II Aerospace Crimson Red); 17-4PH H900 Steel (Polished); Silicone Elastomer (Charcoal). MASK H7 PIN BORES.",
"6. ALL BODY MASSES FROM LOCKED REV D CAD AND RECONCILED WITH CRUCIBLEFEA DENSITY MODEL: Al 7075-T6 = 2.810 g/cm3; 17-4PH H900 STEEL = 7.800 g/cm3; SILICONE ELASTOMER = 1.150 g/cm3. TOTAL 487.45 g = PALM 268.46 g + ACTUATORS 43.21 g + FINGERS 133.43 g + THUMB 42.35 g.",
"7. VERIFIED COLLISION-FREE ROM (REV D): ALL FOUR FINGERS MCP 5 TO 85 DEG (INCL. PINKY); MIN ROUNDED TIP-TO-BARREL CLEARANCE 2.40 AT 85 DEG (>= 2.00 REQ); MIN EXPOSED STEEL PUSHROD 4.04 AT 85 DEG (>= 1.50 REQ); THUMB AXIAL PRONATION 0 TO -165 DEG.",
"8. POSE 2 PRECISION PINCH: 4.00 PARALLEL ROUNDED-DOME PAD GAP (MEASURED 4.000). POSE 3: 85 DEG HUMAN CLOSED FIST WITH THUMB WRAPPED INWARD."]
cap=1.80; lh=wrap('\n'.join(gn),188,cap)
TB(pieces,14,66.5,lh,cap=cap,gap=3.05,align='left')
S1.group('NOTES_GENERAL_S1',pieces)

# BOM table
pieces=[]
widths=[8,99,8,56,18,18,38]
aligns=['left','left','centre','left','left','left','left']
rows=[['ITEM','PART NAME','QTY','MATERIAL','UNIT (g)','TOTAL (g)','PROCESS']]
for r in BOM:
    rows.append([str(r['item']),r['name'],str(r['qty']),r['material'],f"{r['unit']:.2f}",f"{r['total']:.2f}",r['process']])
x0=156.0; y_top=161.0; row_h=2.92; title_h=4.2
TOTAL_ROW_PAD_PT=2.75
TOTAL_ROW_CAP=1.80
total_row_h=TOTAL_ROW_CAP+2.0*TOTAL_ROW_PAD_PT*25.4/72.0
x1=x0+sum(widths)
# rows includes header + 25 items
nb=len(rows)
height_rows=title_h+nb*row_h+total_row_h
y_bot=y_top-height_rows
BOX(pieces,x0,y_bot,x1,y_top)
T(pieces,x0+1.5,y_top-title_h/2,'BILL OF MATERIALS - REV D (67 BODIES, 25 LINE ITEMS; MASS FROM LOCKED CAD)',2.0,'left')
y=y_top-title_h; L(pieces,(x0,y),(x1,y))
for ri,row in enumerate(rows):
    is_head=(ri==0); yc=y-row_h/2; cx=x0
    for ci,(cell,w) in enumerate(zip(row,widths)):
        capr=1.72 if not is_head else 1.78
        al=aligns[ci]; pad=1.0
        if cell:
            tx=cx+pad if al=='left' else (cx+w/2 if al=='centre' else cx+w-pad)
            T(pieces,tx,yc,cell,capr,al)
        cx+=w
    y-=row_h
    L(pieces,(x0,y),(x1,y))
# total row: full width, text centred with 2.75 pt top/bottom padding
yc=y-total_row_h/2
T(pieces,x0+1.0,yc,'TOTAL ASSEMBLY MASS (POSE 1, 67 BODIES)',TOTAL_ROW_CAP,'left')
T(pieces,x0+sum(widths[:5])+widths[5]/2,yc,f'{TOTAL_STR} g',TOTAL_ROW_CAP,'centre')
T(pieces,x0+sum(widths[:6])+1.0,yc,'AVG UNIT MASS (GROUPED)',1.72,'left')
# vertical lines only through data rows (not title/total row merged part)
cx=x0
for w in widths[:-1]:
    cx+=w
    L(pieces,(cx,y_top-title_h),(cx,y))
# text width sanity checks
for ri,row in enumerate(rows):
    cx=x0
    for cell,w in zip(row,widths):
        if cell and tw(cell,1.78 if ri==0 else 1.72)>w-1.8:
            print('BOM WIDTH WARN row',ri,repr(cell),round(tw(cell,1.78 if ri==0 else 1.72),1),w)
        cx+=w
S1.group('BOM_S1',pieces)

# Sheet1 balloons initial layout

# ---- balloons sheet 1
pieces=[]
def bc(name): return body_center(name)
# palm/finger items: left column x=16.6
palm_items=[(1,'palm_frame'),(13,'index_link1'),(10,'index_proximal'),(15,'index_pins'),(11,'index_middle'),(14,'index_link2'),(12,'index_distal'),(16,'index_pad')]
for idx,(num,name) in enumerate(sorted(palm_items,key=lambda t: proj('s1_palmar',bc(t[1]))[1])):
    cy=187+idx*11.3; cx=16.6
    tgt=proj('s1_palmar',bc(name))
    balloon(pieces,cx,cy,num,tgt,r=2.3,cap=1.75)
# actuator items: column between side and iso x=151.5
act_items=[(9,'actuator_pins'),(2,'actuator_1_housing'),(4,'actuator_1_screw'),(5,'actuator_1_nut'),(3,'actuator_1_collar'),(6,'actuator_1_slider_rod'),(7,'actuator_1_jam_nut'),(8,'actuator_1_clevis')]
for idx,(num,name) in enumerate(sorted(act_items,key=lambda t: proj('s1_side',bc(t[1]))[1])):
    cy=181+idx*10.1; cx=151.5
    tgt=proj('s1_side',bc(name)) if name!='actuator_pins' else proj('s1_side',(-27,-5,24))
    balloon(pieces,cx,cy,num,tgt,r=2.3,cap=1.75)
# thumb items: column between palmar and side x=93.0
thumb_items=[(17,'thumb_cmc_housing'),(18,'thumb_cmc_yoke'),(19,'thumb_swivel_lug'),(20,'thumb_pron_collar'),(25,'thumb_pins'),(21,'thumb_proximal'),(23,'thumb_link1'),(22,'thumb_distal'),(24,'thumb_pad')]
for idx,(num,name) in enumerate(sorted(thumb_items,key=lambda t: proj('s1_palmar',bc(t[1]))[1])):
    cy=181+idx*8.0; cx=93.0
    tgt=proj('s1_palmar',bc(name))
    balloon(pieces,cx,cy,num,tgt,r=2.3,cap=1.75)
S1.group('BALLOONS_S1',pieces)


# ================= SHEET 2 =================
# pull palm feature data from locked Rev D document (read-only)
with zipfile.ZipFile(REVD) as zf:
    DOC=json.loads(zf.read('document.json'))
FEAT={f.get('name'):f for f in DOC['features']}
def fp(name,idx,coord): return FEAT[name]['sketch']['points'][idx]['pos'][coord]
# bridge
br_plane_y=-14.0
br_t=float(str(FEAT['RevC_BridgeBody']['extent']['distance']).replace('mm','').strip())
# step back sketch points
sb=FEAT['RevC_StepBackSketch']
sb_pts={p['id']:p['pos'] for p in sb['sketch']['points']}
step_yface=sb_pts['l3.end'][0]
step_z=sb_pts['a1.end'][1]
cove_r=math.dist(sb_pts['a1.center'],sb_pts['a1.end'])
# decks from trim xz (sketch y = -z)
dt=FEAT['RevC_DeckTrimSketch']; dpts={p['id']:p['pos'] for p in dt['sketch']['points']}
trim=[(dpts['l1.start'][0],-dpts['l1.start'][1]),(dpts['l1.end'][0],-dpts['l1.end'][1]),(dpts['l2.end'][0],-dpts['l2.end'][1]),(dpts['l3.end'][0],-dpts['l3.end'][1]),(dpts['l4.end'][0],-dpts['l4.end'][1]),(dpts['l5.end'][0],-dpts['l5.end'][1]),(dpts['l6.end'][0],-dpts['l6.end'][1]),(dpts['l7.end'][0],-dpts['l7.end'][1])]
finger_x={'index':PARAMS['index_x'],'middle':PARAMS['middle_x'],'ring':PARAMS['ring_x'],'pinky':PARAMS['pinky_x']}
decks={}
for fn_,xc in finger_x.items():
    for (x0,z0),(x1,z1) in zip(trim,trim[1:]):
        if abs(z0-z1)<1e-6 and min(x0,x1)<=xc<=max(x0,x1) and z0<110:
            decks[fn_]=z0; break
print('palm decks',decks,'bridge',br_plane_y,br_plane_y+br_t,'step',step_yface,step_z,cove_r)
# window
win=FEAT['PalmPerimeterWindow']; wpts=[p['pos'] for p in win['sketch']['points'] if p['id']!='origin']
win_w=2.0*max(abs(p[0]) for p in wpts); win_bot=min(-p[1] for p in wpts); win_top_nom=max(-p[1] for p in wpts); win_top=step_z; win_h=win_top-win_bot
print('window',win_w,win_bot,win_top,win_h)
# slot width from extrude
slot_w=float(str(FEAT['RevC_index_link1_slot']['extent']['distance']).replace('mm','').strip())
print('slot_w',slot_w)

pieces=[]
for key,lines,y in [
 ('s2_palmar',['PALMAR FRONT VIEW (PALM_FRAME)','SCALE 1:1'],171.0),
 ('s2_side',['YZ SIDE VIEW','SCALE 1:1'],171.0),
 ('s2_top',['TOP VIEW - 4x MCP CLEVIS RAIL','SCALE 1:2'],229.0),
 ('s2_bottom',['BOTTOM VIEW - ISO WRIST FLANGE','SCALE 1:1'],207.0),
 ('s2_secA',['SECTION A-A (Z = 27.00)','SCALE 1:1'],111.0),
]:
    TB(pieces,(bnd(key)[0]+bnd(key)[2])/2,y,lines,cap=2.05,gap=3.2,align='centre')
TB(pieces,55.0,47.0,['SECTION B-B (X = -35.975)','UPPER BRIDGE & CLEVIS PEDESTAL','SCALE 1:1'],cap=2.0,gap=3.2,align='centre')
S2.group('CAPTIONS_S2',pieces)

# Dimensions on Sheet 2
pieces=[]
# 9.70 radial wall on palmar view at Z=64
x_in=proj('s2_palmar',(-34.3,14,64))[0]; x_out=proj('s2_palmar',(-44.0,14,64))[0]; yw=proj('s2_palmar',(-34.3,14,64))[1]
dim_h(pieces,x_in,x_out,yw,'9.70',cap=2.05,text_dy=1.55)
# 68.60 window width at Z=48
xa=proj('s2_palmar',(win_w/2,0,48))[0]; xb=proj('s2_palmar',(-win_w/2,0,48))[0]; ywin=proj('s2_palmar',(0,0,48))[1]
dim_h(pieces,xa,xb,ywin,'68.60',cap=2.1,text_dy=1.7)
# 48.00 window height at paper x=88
pyt=proj('s2_palmar',(0,0,win_top))[1]; pyb=proj('s2_palmar',(0,0,win_bot))[1]; xd=88.0
dim_v(pieces,pyb,pyt,xd,'48.00',cap=2.1,text_dx=1.2,text_y=244.0)
# Ø20 CMC boss callout
cxb,cyb=proj('s2_palmar',(-44,14,27.03))
boss_txt='Ø20.00 x 2.50 THK CMC BOSS PAD'
boss_x=68.0-tw(boss_txt,1.75)/2.0; boss_y=176.6
T(pieces,boss_x,boss_y,boss_txt,1.75,'left')
boss_tgt=(cxb-4.0,cyb-9.0)
leader(pieces,[(boss_x+tw(boss_txt,1.75)+1.5,boss_y),(boss_x+tw(boss_txt,1.75)+4.0,boss_y+1.2),(boss_tgt[0],boss_tgt[1])])
# Z=77 to 96 stepped pedestal dimension on right of palmar view
py77=proj('s2_palmar',(0,0,77))[1]; py96=proj('s2_palmar',(0,0,96))[1]
xd=121.0
L(pieces,(117.6,py77),(xd+1.8,py77)); L(pieces,(117.6,py96),(xd+1.8,py96))
L(pieces,(xd,py77),(xd,py96))
arrow(pieces,(xd,py77),(xd,py96)); arrow(pieces,(xd,py96),(xd,py77))
T(pieces,xd+2.0,(py77+py96)/2,'19.00',2.0,'left')
T(pieces,117.8,py77-2.3,'Z=77',1.75,'left')
T(pieces,117.8,py96+2.3,'Z=96',1.75,'left')
# Section B-B dims: 10.00 bridge and 18.00 pocket clearance, stacked above section in clear space
xb1=proj('s2_secB',(0,-14,0))[0]; xb2=proj('s2_secB',(0,-4,0))[0]; xb3=proj('s2_secB',(0,14,0))[0]
sec_top=bnd('s2_secB')[3]
y18=sec_top+3.0; y10=sec_top+8.8
dim_h(pieces,xb3,xb2,y18,'18.00',cap=1.9,text_dy=1.6,ext=(proj('s2_secB',(0,14,72))[1],proj('s2_secB',(0,-4,83))[1]))
dim_h(pieces,xb2,xb1,y10,'10.00',cap=1.9,text_dy=1.6,ext=(proj('s2_secB',(0,-4,83))[1],proj('s2_secB',(0,-14,83))[1]))
# Side view 10.00 bridge thickness maybe redundant; add 28.00 palm thickness? sheet2 requirement no; skip.
S2.group('DIMS_S2',pieces)

# Wrist interface callout block (left of bottom view)
pieces=[]
T(pieces,252.0,207.0,'ISO WRIST INTERFACE',2.0,'left')
T(pieces,252.0,203.6,'Ø63.00 OD x 10.00 THK',1.85,'left')
T(pieces,252.0,200.4,'Ø16.00 THRU CENTRAL BORE',1.85,'left')
T(pieces,252.0,197.2,'4x Ø6.50 THRU, EQL SP @45°',1.85,'left')
T(pieces,252.0,194.0,'ON Ø50.00 BCD',1.85,'left')
# leaders from callout shoulder to bottom view features (start cleanly right of all text)
c0=proj('s2_bottom',(0,0,0))
hole=proj('s2_bottom',(17.68,17.68,0))
od_pt=(c0[0]+math.cos(math.radians(200))*31.5, c0[1]+math.sin(math.radians(200))*31.5)
wrist_lines=['ISO WRIST INTERFACE','Ø63.00 OD x 10.00 THK','Ø16.00 THRU CENTRAL BORE','4x Ø6.50 THRU, EQL SP @45°','ON Ø50.00 BCD']
shoulder=max(252.0+tw(t,1.85 if i>0 else 2.0) for i,t in enumerate(wrist_lines))+2.0
# individual leaders, each with horizontal shoulder
leader(pieces,[(shoulder,203.6),(shoulder+2.0,203.6),(296.0,216.0),(od_pt[0],od_pt[1])])
leader(pieces,[(shoulder,200.4),(shoulder+2.0,200.4),(300.0,215.0),(c0[0]-4,c0[1]+2)])
leader(pieces,[(shoulder,197.2),(shoulder+2.0,197.2),(298.0,201.0),(hole[0],hole[1])])
S2.group('CALLOUT_WRIST_S2',pieces)

# Top view anchor ears callout
pieces=[]
TB(pieces,201.0,279.0,['4x LOWER ACTUATOR','ANCHOR EARS: Ø3.10 H7','Y=±5; Z=24/26'],cap=1.85,gap=3.0,align='left')
ear_pt=proj('s2_top',(-27,-5,24))
leader(pieces,[(238.5,271.5),(238.5,266.0),(ear_pt[0],ear_pt[1])])
S2.group('CALLOUT_EARS_S2',pieces)

# Datum symbols + FCFs anchored
pieces=[]
# Datum A under side view bottom face
datum_box(pieces,201.5,176.5,'A',cap=2.0,tri_to=proj('s2_side',(0,0,0)))
# Datum B next to bottom view bore
cb=proj('s2_bottom',(0,0,0))
datum_box(pieces,372.0,251.0,'B',cap=2.0,tri_to=(cb[0]+8.0,cb[1]+1.0))
# Datum C on side view palmar face Y=14 at Z=60
pc=proj('s2_side',(0,14,60))
datum_box(pieces,124.0,248.5,'C',cap=2.0,tri_to=pc)
# Wrist pattern FCF above bottom view, leader to hole
fcf_end=fcf(pieces,300.0,279.0,[('pos',),('dia','0.05'),('mod','M'),('text','A'),('text','B')],cap=1.75)
hole=proj('s2_bottom',(-17.68,17.68,0))
leader(pieces,[(fcf_end+0.5,280.3),(hole[0],hole[1])])
S2.group('DATUMS_FCF_S2',pieces)

# GD&T summary block (boxed FCFs, no duplicate plain suffixes)
pieces=[]
T(pieces,213.0,100.0,'GD&T / ASME Y14.5-2018:',1.85,'left')
T(pieces,213.0,96.4,'DATUM A FLATNESS:',1.7,'left')
fcf(pieces,246.0,94.9,[('flat',),('text','0.02')],cap=1.65)
T(pieces,213.0,91.4,'DATUM B AXIS PERP. TO A:',1.7,'left')
fcf(pieces,246.0,89.9,[('perp',),('text','0.03'),('text','A')],cap=1.65)
T(pieces,213.0,86.4,'WRIST HOLES:',1.7,'left')
fcf(pieces,246.0,84.9,[('pos',),('dia','0.05'),('mod','M'),('text','A'),('text','B')],cap=1.65)
T(pieces,213.0,81.4,'CMC BOSS P0 / MCP BORES:',1.7,'left')
fcf(pieces,264.0,79.9,[('pos',),('dia','0.05'),('mod','M'),('text','A'),('text','B'),('text','C')],cap=1.65)
S2.group('GDT_SUMMARY_S2',pieces)

# Sheet 2 feature notes block
pieces=[]
palm_notes=(
"PALM FRAME - DATUMS, TOLERANCES & FEATURE NOTES (REV D)\n"
f"PALM_FRAME MASS {PALM_MASS} g; VOLUME {AUD['master']['palm_frame_volume_mm3']:.4f} mm3; 67-BODY ASSEMBLY TOTAL {TOTAL_STR} g.\n"
"DATUM A: ISO WRIST FLANGE BOTTOM MOUNTING PLANE (Z = 0.00).\n"
f"DATUM B: CENTRAL WRIST PILOT BORE AXIS (Ø16.00 THRU).\n"
f"DATUM C: FLAT PALMAR FRONT FACE (Y = +14.00, Z 10.00 TO {step_z:.2f}).\n"
"FLATNESS OF DATUM A: 0.02. PERPENDICULARITY OF DATUM B AXIS TO A: 0.03.\n"
"4x WRIST MOUNTING HOLES Ø6.50 THRU, EQL SP ON Ø50.00 BCD @45° (BOXED FCF ABOVE).\n"
"4x MCP CLEVIS PIN BORES Ø3.10 H7 AT Y = 0; Z = 92 / 96 / 93 / 86 (INDEX/MIDDLE/RING/PINKY).\n"
"4x LINK1 GROUND ANCHOR BORES Ø3.10 H7 AT Y = 7.00; Z = 88 / 92 / 89 / 82.\n"
"4x LOWER ACTUATOR ANCHOR EAR BORES Ø3.10 H7 AT Y = ±5.00, Z = 24 / 26; X = -27 / -12 / +12 / +27.\n"
f"DORSAL BRIDGE: Y = {br_plane_y:.2f} TO {br_plane_y+br_t:.2f} (THICKNESS {br_t:.2f}); BOTTOM Z = {step_z:.2f}.\n"
f"UPPER POCKET CLEARANCE: {14.0-(br_plane_y+br_t):.2f} BETWEEN BRIDGE INNER FACE Y = {br_plane_y+br_t:.2f} AND PALMAR FACE Y = +14.00.\n"
f"PALMAR STEP-BACK: Z = {step_z:.2f}; FACE Y = {step_yface:.2f}; COVE R{cove_r:.2f} (CNC BLEND).\n"
f"STEPPED MCP PEDESTALS: DECKS Z = {decks['index']:.0f}/{decks['middle']:.0f}/{decks['ring']:.0f}/{decks['pinky']:.0f}; MCP CENTERS Z = 92/96/93/86; EXTENT Z = 77 TO 96.\n"
"OUTER DORSAL CORNER BLENDS R4.00 (2x); PEDESTAL ROOT BLENDS R2.00.\n"
f"INNER ACTUATOR WINDOW: {win_w:.2f} W x {win_h:.2f} H (Z {win_bot:.2f} TO {win_top:.2f}).\n"
f"RADIAL WALL AT CMC BOSS: 9.70 (X = -44.00 TO -34.30); CMC BOSS PAD Ø20.00 x 2.50 THK (Y 11.50-14.00).\n"
f"P0 = (-44.00, 14.00, {AUD['design']['thumb_P0_mm'][2]:.2f}); AXIS a1 = +Y; PERP. TO DATUM C 0.03.\n"
f"PALM WIDTH {PARAMS['palm_width']:.2f} REF ({PARAMS['palm_width']+10.0:.2f} OVERALL INCL. CMC BOSS); THICKNESS {PARAMS['palm_thickness']:.2f}; OVERALL HEIGHT 100.30.\n"
f"LINK1 SWEPT SLOTS: {slot_w:.2f} WIDE (4x).\n"
"SECTION A-A (Z = 27.00) CUTS INNER WINDOW AND CMC BOSS; SECTION B-B (X = -35.975) CUTS BRIDGE AND MCP PEDESTAL.\n"
"MATERIAL: Al 7075-T6 (Type III Dark Gunmetal); DENSITY 2.810 g/cm3; FINISH: TYPE III DARK GUNMETAL ANODIZE (MASK H7 PIN BORES)."
)
cap2=1.72; lh2=wrap(palm_notes,191,cap2); G2=3.05
TB(pieces,212.0,176.0,lh2,cap=cap2,gap=G2,align='left')
S2.group('NOTES_S2',pieces)
print('S2 notes lines',len(lh2),'bottom',176.0-(len(lh2)-1)*G2)

# ================= SHEET 3 =================
# Captions
pieces=[]
for key,lines,y in [
 ('s3_idx_palmar',['INDEX FINGER (0.94)','PALMAR  SCALE 1:1'],171.5),
 ('s3_idx_side',['INDEX FINGER (0.94)','SIDE  SCALE 1:1'],171.5),
 ('s3_pky_palmar',['PINKY (0.78 SCALE)','PALMAR  SCALE 1:1'],181.5),
 ('s3_pky_side',['PINKY (0.78 SCALE)','SIDE  SCALE 1:1'],181.5),
 ('s3_pip',['DETAIL A - PINKY PIP','PALMAR VIEW  SCALE 3:2'],169.8),
 ('s3_pip_side',['DETAIL B - PINKY PIP','SIDE VIEW  SCALE 3:2'],169.8),
 ('s3_dome',['DETAIL C - PINKY DISTAL DOME & PAD','SIDE VIEW  SCALE 3:1'],193.0),
]:
    TB(pieces,(bnd(key)[0]+bnd(key)[2])/2,y,lines,cap=2.0,gap=3.2,align='centre')
S3.group('CAPTIONS_S3',pieces)
# external callout for Index dome radius
pieces=[]
idome=proj('s3_idx_side',[PARAMS['index_x'],body_center('index_distal')[1],body_max('index_distal')[2]-1.6])
T(pieces,70.0,281.0,'INDEX TIP DOME R6.40',1.65,'centre')
leader(pieces,[(70.0,279.0),(70.0,277.8),(idome[0],idome[1])])
S3.group('CALLOUT_INDEX_DOME_S3',pieces)

# PIP palmar (DETAIL A): external callout leaders only
PIP_pinky=[PARAMS['pinky_x'], PARAMS['pinky_PIP_y'], PARAMS['pinky_PIP_z']]
pp=proj('s3_pip',PIP_pinky)
def px_pip_model(dx):
    p=proj('s3_pip',[PIP_pinky[0]+dx,PIP_pinky[1],PIP_pinky[2]])
    return p[0],p[1]
tgt_fork=px_pip_model(-3.25); tgt_tongue=px_pip_model(-3.0); tgt_pin=px_pip_model(-7.0)
pieces=[]
blkA_x=192.0; blkA_ytop=246.0; gapA=2.75
TB(pieces,blkA_x,blkA_ytop,[
 'DETAIL A - PIP FIT',
 'FORK SLOT 6.50',
 '  (+0.05/0.00)',
 'TONGUE 6.00',
 '  (0.00/-0.05)',
 'RADIAL CLR 0.25/SIDE',
 'PIP PIN Ø3.00 x 14.00',
 '  FLUSH'],cap=1.42,gap=gapA,align='left')
def call_leader(pieces,x_text,x_shoulder,yline,tgt):
    leader(pieces,[(x_text-0.8,yline),(x_shoulder,yline),(tgt[0],tgt[1])])
call_leader(pieces,blkA_x,190.4,blkA_ytop-gapA,tgt_fork)
call_leader(pieces,blkA_x,190.4,blkA_ytop-3*gapA,tgt_tongue)
call_leader(pieces,blkA_x,190.4,blkA_ytop-6*gapA,tgt_pin)
S3.group('CALLOUT_PIP_A_S3',pieces)

# PIP side (DETAIL B): boss R3.60, bore Ø3.10 H7, wall 2.05 min
pips=proj('s3_pip_side',PIP_pinky)
pieces=[]
for r in (3.6*1.5,1.55*1.5):
    CIRC(pieces,pips[0],pips[1],r)
ang=math.radians(35)
outer_pt=(pips[0]+3.6*1.5*math.cos(ang), pips[1]+3.6*1.5*math.sin(ang))
bore_pt=(pips[0]+1.55*1.5*math.cos(ang), pips[1]+1.55*1.5*math.sin(ang))
wall_pt=(pips[0]-2.6, pips[1])
blkB_x=256.0; blkB_ytop=246.0; gapB=2.85
TB(pieces,blkB_x,blkB_ytop,[
 'DETAIL B - PIP BOSS',
 'R3.60 OUTER (R3.25 MIN REQ)',
 'Ø3.10 H7 THRU BORE',
 'WALL 2.05 MIN (>=1.70 REQ)'],cap=1.55,gap=gapB,align='left')
call_leader(pieces,blkB_x,253.8,blkB_ytop-gapB,outer_pt)
call_leader(pieces,blkB_x,253.8,blkB_ytop-2*gapB,bore_pt)
call_leader(pieces,blkB_x,253.8,blkB_ytop-3*gapB,wall_pt)
S3.group('CALLOUT_PIP_B_S3',pieces)

# Dome detail C dimensions/leaders
pieces=[]
delta_p=PARAMS['pinky_delta']
DIP=[PARAMS['pinky_x'], PARAMS['pinky_DIP_y'], PARAMS['pinky_DIP_z']]
p1=proj('s3_dome',DIP)
z_start=6.39659574468085
pock_local=rotx([0.0,0.0,z_start],-delta_p)
p2=proj('s3_dome',[DIP[0]+pock_local[0], DIP[1]+pock_local[1], DIP[2]+pock_local[2]])
dx=p2[0]-p1[0]; dy=p2[1]-p1[1]; length=math.hypot(dx,dy); ux,uy=dx/length,dy/length; nx,ny=-uy,ux
off=6.5
q1=(p1[0]+nx*off,p1[1]+ny*off); q2=(p2[0]+nx*off,p2[1]+ny*off)
L(pieces,p1,q1); L(pieces,p2,q2); L(pieces,q1,q2)
arrow(pieces,q1,q2); arrow(pieces,q2,q1)
CIRC(pieces,p1[0],p1[1],1.1); L(pieces,(p1[0]-2.0,p1[1]),(p1[0]+2.0,p1[1])); L(pieces,(p1[0],p1[1]-2.0),(p1[0],p1[1]+2.0))
R=6.0; yc=-0.5; zc=18.72-R
angd=math.radians(58)
locpt=[0.0, yc+R*math.cos(angd), zc+R*math.sin(angd)]
wpt=rotx(locpt,-delta_p); wpt=[DIP[0]+wpt[0],DIP[1]+wpt[1],DIP[2]+wpt[2]]
dome_tgt=proj('s3_dome',wpt)
pad_tgt=proj('s3_dome',body_center('pinky_pad'))
qmid=((q1[0]+q2[0])/2,(q1[1]+q2[1])/2)
blkD_x=357.0; blkD_ytop=268.0; gapD=2.85
TB(pieces,blkD_x,blkD_ytop,[
 'DETAIL C - TIP & PAD',
 'TIP DOME R6.00 (PINKY)',
 'CONFORMAL SILICONE PAD',
 'POCKET TO DIP CTR:',
 '  6.40 MIN (>= 4.50 REQ)',
 'PAD PROUD 1.50; THK 4.50',
 'PERIMETER CLR 0.10'],cap=1.68,gap=gapD,align='left')
call_leader(pieces,blkD_x,354.8,blkD_ytop-gapD,dome_tgt)
call_leader(pieces,blkD_x,354.8,blkD_ytop-2*gapD,pad_tgt)
call_leader(pieces,blkD_x,354.8,blkD_ytop-4*gapD,qmid)
S3.group('CALLOUT_DOME_S3',pieces)

# Kinematic table
pieces=[]
tx0=15.0; ty=164.0; tcap=1.75
widths=[24,20,20,20,20,20,20,20,20,20]; row_h=5.0; title_h=4.3; grp_h=4.3
total_h=title_h+grp_h+row_h+4*row_h
x1=tx0+sum(widths); yb=ty-total_h
BOX(pieces,tx0,yb,x1,ty)
T(pieces,tx0+1.2,ty-title_h/2,'PER-FINGER KINEMATIC SUMMARY - JOINT ANGLES (DEG; MCP / PIP / DIP)',1.95,'left')
y=ty-title_h; L(pieces,(tx0,y),(x1,y))
centers=[]
cx=tx0
for w in widths:
    centers.append(cx+w/2); cx+=w
T(pieces,(centers[1]+centers[3])/2,y-grp_h/2,'OPEN 5°',1.75,'centre')
T(pieces,(centers[4]+centers[6])/2,y-grp_h/2,'PINCH',1.75,'centre')
T(pieces,(centers[7]+centers[9])/2,y-grp_h/2,'85° FIST',1.75,'centre')
y-=grp_h; L(pieces,(tx0,y),(x1,y))
headers=['FINGER','MCP','PIP','DIP','MCP','PIP','DIP','MCP','PIP','DIP']
yc=y-row_h/2; cx=tx0
for i,(cell,w) in enumerate(zip(headers,widths)):
    al='left' if i==0 else 'centre'; tx=cx+1.2 if al=='left' else cx+w/2
    T(pieces,tx,yc,cell,1.72,al); cx+=w
y-=row_h; L(pieces,(tx0,y),(x1,y))
def pose_angles(ev,fn):
    pm={p['name']:p['value'] for p in ev['params']}
    curl=math.degrees(pm[f'{fn}_curl_deg'])%360
    gam=math.degrees(pm[f'{fn}_gamma'])%360
    dl=math.degrees(pm[f'{fn}_delta'])%360
    return curl,(gam-curl)%360,(dl-gam)%360
rows_data=[]
for fn_ in ['index','middle','ring','pinky']:
    row=[fn_.capitalize()]
    for ev in (EV,EV2,EV3):
        a=pose_angles(ev,fn_); row += [f"{v:.1f}" for v in a]
    rows_data.append(row)
for r in rows_data:
    yc=y-row_h/2; cx=tx0
    for i,(cell,w) in enumerate(zip(r,widths)):
        al='left' if i==0 else 'centre'; tx=cx+1.2 if al=='left' else cx+w/2
        T(pieces,tx,yc,cell,tcap,al); cx+=w
    y-=row_h
    if y>yb+0.1: L(pieces,(tx0,y),(x1,y))
y_col_top=ty-title_h-grp_h
cx=tx0
for idx_col,w in enumerate(widths[:-1]):
    cx+=w
    L(pieces,(cx,y_col_top),(cx,yb))
for ci in (1,4,7):
    cx=tx0+sum(widths[:ci])
    L(pieces,(cx,ty-title_h),(cx,y_col_top))
S3.group('TABLE_KINEMATICS_S3',pieces)

# Main Sheet 3 notes block
pieces=[]
note3=(
"REV D FINGER PHALANGES & ROUNDED DOME DETAIL NOTES\n"
f"MASS: INDEX {r2(sum(MASS[n] for n in ['index_proximal','index_middle','index_distal','index_pad','index_link1','index_link2','index_pins'])):.2f} g + PINKY {r2(sum(MASS[n] for n in ['pinky_proximal','pinky_middle','pinky_distal','pinky_pad','pinky_link1','pinky_link2','pinky_pins'])):.2f} g = {IDXPKY_MASS} g (TITLE BLOCK). FINGER SCALE FACTORS: INDEX {PARAMS['finger_scale_index']:.2f}, MIDDLE {PARAMS['finger_scale_middle']:.2f}, RING {PARAMS['finger_scale_ring']:.2f}, PINKY {PARAMS['finger_scale_pinky']:.2f}.\n"
"SMOOTH SKETCHED TANGENT KNUCKLE PROFILES; CLOSED 360-DEGREE PIN BOSSES R3.60 (R3.25 MIN REQ); BORES Ø3.10 H7 THRU.\n"
"PINKY_MIDDLE PIP CLOSED WALL 2.05 MIN (>= 1.70 REQ). LINK/EAR BOSSES R3.45; HORN BOSS R3.40; MIN WALL 1.85.\n"
"PIP FIT: FORK SLOT 6.50 +0.05/0.00, TONGUE 6.00 0.00/-0.05, RADIAL CLEARANCE 0.25/SIDE.\n"
"PIP AND DIP DOWEL PINS Ø3.00 FLUSH; PIP PIN 14.00 FLUSH TO 14.00 OUTER FORK CHEEKS; MCP PIN 15.50.\n"
"TACTILE PAD POCKETS: CONFORMAL SILICONE, PAD PERIMETER CLEARANCE 0.10, PAD PROUD 1.50; POCKET STARTS 6.40 FROM PINKY DIP CENTER (>= 4.50 REQ).\n"
f"TIP DOME RADII: INDEX R{AUD['design']['distal_tip_dome_radius_mm']['index']:.2f}, MIDDLE R{AUD['design']['distal_tip_dome_radius_mm']['middle']:.2f}, RING R{AUD['design']['distal_tip_dome_radius_mm']['ring']:.2f}, PINKY R{AUD['design']['distal_tip_dome_radius_mm']['pinky']:.2f}, THUMB R{AUD['design']['distal_tip_dome_radius_mm']['thumb']:.2f}; DORSAL SLOPES {AUD['design']['distal_dorsal_slope_deg']['index']:.1f}/{AUD['design']['distal_dorsal_slope_deg']['middle']:.1f}/{AUD['design']['distal_dorsal_slope_deg']['ring']:.1f}/{AUD['design']['distal_dorsal_slope_deg']['pinky']:.1f}/{AUD['design']['distal_dorsal_slope_deg']['thumb']:.1f} DEG.\n"
"PHALANGE CORE 10.20 W x 11.00 THK; PALMAR FLANK 45 DEG; MIDDLE BODY WIDTH 14.00; DIP FORK 10.20 (1.85 CHEEKS).\n"
"COUPLER BARS: LINK1 6.90 W x 2.20 THK; LINK2 6.90 W x 2.20 THK; ALL JOINTS ROTATE ON Ø3.10 H7 BORES.\n"
"MATERIALS: PHALANGES AND COUPLER BARS: Al 7075-T6 (Satin Titanium / Clear Anodize); PINS: 17-4PH H900 Steel (Polished); PADS: Silicone Elastomer (Charcoal).\n"
"ALL DIMENSIONS IN mm; ISO 2768-mK; ASME Y14.5-2018."
)
cap3=1.72; lh3=wrap(note3,202,cap3); G3=3.05
TB(pieces,15.0,124.0,lh3,cap=cap3,gap=G3,align='left')
print('S3 notes lines',len(lh3),'bottom',124.0-(len(lh3)-1)*G3)
S3.group('NOTES_S3',pieces)

# ================= SHEET 4 =================
pieces=[]
for key,lines,y in [
 ('s4_palmar',['PALMAR VIEW - THUMB STACK','SCALE 3:2'],166.0),
 ('s4_side',['SIDE VIEW - THUMB STACK','SCALE 3:2'],166.0),
 ('s4_sec',['SECTION A-A - AXIAL PRONATION STACK','SCALE 3:2'],148.5),
]:
    TB(pieces,(bnd(key)[0]+bnd(key)[2])/2,y,lines,cap=2.0,gap=3.25,align='centre')
T(pieces,325.0,282.0,'EXPLODED VIEW - THUMB STACK  SCALE 1:1',2.0,'centre')
S4.group('CAPTIONS_S4',pieces)

# exploded axis dashed line + balloons
pieces=[]
y_ax=245.0
x=253.0
while x<402:
    L(pieces,(x,y_ax),(min(x+3.0,402),y_ax))
    x+=5.5
ex_balloons=[(17,265,230.0),(18,285.75,230.0),(19,306.4,230.0),(20,319.6,230.0),(21,340.85,230.0),(22,372.5,230.0),(23,315,275.0),(24,394.55,230.0),(25,375,276.0)]
for num,cx,cy in ex_balloons:
    CIRC(pieces,cx,cy,2.2); T(pieces,cx,cy-0.05,str(num),1.75,'centre')
S4.group('EXPLODED_MARKS_S4',pieces)

# Feature callout labels to right of section, sorted to fan leaders
pieces=[]
hb=BODIES['thumb_cmc_housing']['bbox']; housing_od=hb['max'][0]-hb['min'][0]; housing_len=hb['max'][1]-hb['min'][1]
lug_od=AUD['design']['thumb_swivel_lug_journal_od_mm']; collar_od=AUD['design']['thumb_pron_collar_od_mm']; collar_len=AUD['design']['thumb_pron_collar_length_mm']
p1_ip=AUD['design']['thumb_P1_to_IP_mm']; distal_len=AUD['design']['thumb_distal_length_mm']; link_len=PARAMS['thumb_link_len']
label_specs=[
 ('17',f'CMC HOUSING: Ø{housing_od:.2f} x {housing_len:.2f}; Al 7075-T6 (Type III Matte Obsidian)','thumb_cmc_housing'),
 ('18','CMC YOKE: 2 ACTIVE EARS ONLY; ZERO UNUSED EARS','thumb_cmc_yoke'),
 ('19',f'SWIVEL BASE LUG: JOURNAL Ø{lug_od:.2f}','thumb_swivel_lug'),
 ('20',f'PRONATION COLLAR: Ø{collar_od:.2f} OD x {collar_len:.2f} LG; Al 7075-T6 (Type II Aerospace Crimson Red)','thumb_pron_collar'),
 ('21',f'THUMB PROXIMAL: P1 TO IP {p1_ip:.2f}','thumb_proximal'),
 ('22',f'THUMB DISTAL: {distal_len:.2f} L; TIP DOME R{6.8:.2f}; CONFORMAL PAD','thumb_distal'),
 ('23',f'PLANAR THUMB_LINK1: {AUD["design"]["link_width_mm"]:.2f} W x {AUD["design"]["link_thickness_mm"]:.2f} THK; C-C {link_len:.2f}','thumb_link1'),
 ('25','PIN BORES: Ø3.10 H7 THRU (IP, LINK1 A/E, LUG a2, YOKE)','thumb_pins'),
]
# sort by target y descending so labels/leaders do not cross
items=[]
for num,txt,name in label_specs:
    tgt=proj('s4_sec',body_center(name))
    items.append((tgt[1],num,txt,tgt))
items.sort(key=lambda z:-z[0])
fb_x=264.0; y_top=220.5; gap4=4.55
T(pieces,fb_x,y_top+4.2,'THUMB STACK - REV D FEATURE CALLOUTS',1.95,'left')
for i,(ty,num,txt,tgt) in enumerate(items):
    yy=y_top-i*gap4
    T(pieces,fb_x,yy,f'{num}  {txt}',1.62,'left')
    # leader from left of label to target with short elbow
    ex=fb_x-2.5
    leader(pieces,[(ex,yy),(ex-4.5,(yy+tgt[1])/2),(tgt[0]+2.0,tgt[1])])
S4.group('CALLOUTS_S4',pieces)

# Coaxiality FCF, Datum E, and 4-pose note
pieces=[]
fy=176.0
T(pieces,258.0,fy,'PRONATION JOURNAL COAXIALITY:',1.72,'left')
fcf_end=fcf(pieces,304.0,fy-0.95,[('coax',),('dia','0.02'),('text','E')],cap=1.85)
T(pieces,258.0,fy-5.5,'DATUM E = PRONATION JOURNAL AXIS',1.65,'left')
# datum E box near section edge with leader to collar axis point
sec_collar=proj('s4_sec',[-47.39,40.34,32.9])
datum_box(pieces,251.3,188.5,'E',cap=1.8,tri_to=(sec_collar[0]+1.8,sec_collar[1]+0.6))
# FCF leader to collar axis
S4.group('FCF_DATUM_E_S4',pieces)

# 4-pose thumb kinematics table bottom left
pieces=[]
kx0=15.0; kty=142.5; kcap=1.75
kwidths=[42,34,34,34,34] # pose + 4 angles =178
kh_title=4.2; kh_head=4.5; kh_row=5.0
k_total=kh_title+kh_head+4*kh_row
kx1=kx0+sum(kwidths); kyb=kty-k_total
BOX(pieces,kx0,kyb,kx1,kty)
T(pieces,kx0+1.2,kty-kh_title/2,'THUMB KINEMATICS - 4-POSE PARAMETER TABLE (DEG)',1.95,'left')
y=kty-kh_title; L(pieces,(kx0,y),(kx1,y))
heads=['POSE','q_opp','q_swing','q_pron','q_ip']
cx=kx0
for cell,w in zip(heads,kwidths):
    T(pieces,cx+w/2,y-kh_head/2,cell,1.72,'centre'); cx+=w
y-=kh_head; L(pieces,(kx0,y),(kx1,y))
rows4=[('POSE 1 OPEN',-30.0,5.0,-60.0,5.0),('POSE 2 PINCH',15.061,-1.3584,0.0,1.3584),('POSE 3 FIST',38.0,26.0,-165.0,20.0),('POSE 4 THUMBS-UP',-30.0,0.0,-90.0,3.0)]
for ri,row in enumerate(rows4):
    cx=kx0
    for ci,(cell,w) in enumerate(zip(row,kwidths)):
        txt=row[0] if ci==0 else f"{row[ci]:.2f}"
        al='left' if ci==0 else 'centre'; tx=cx+1.2 if al=='left' else cx+w/2
        T(pieces,tx,y-kh_row/2,txt,kcap,al); cx+=w
    y-=kh_row
    if ri<3: L(pieces,(kx0,y),(kx1,y))
cx=kx0
for w in kwidths[:-1]:
    cx+=w; L(pieces,(cx,kty-kh_title),(cx,kyb))
S4.group('TABLE_THUMB_KINEMATICS_S4',pieces)

# Notes block bottom right/left
pieces=[]
note4=(
"THUMB CMC & COAXIAL PRONATION STACK - DETAIL NOTES (REV D)\n"
f"TITLE BLOCK MASS {THUMB_MASS} g = BOM ITEMS 17-25. POSE 1 OPEN: q_opp=-30.0, q_swing=5.0, q_pron=-60.0, q_ip=5.0 DEG.\n"
"3-DOF KINEMATICS: q_opp ABOUT a1=+Y THROUGH P0=(-44.00,14.00,27.03); q_swing ABOUT a2 AT P1=(-44.00,39.75,27.03); COAXIAL q_pron ABOUT THUMB LONG AXIS; q_ip FLEXION IN PRONATED PLANE.\n"
f"P0-P1 SPAN 25.75; P1-TO-IP {PARAMS['thumb_Lp']:.2f}; PROXIMAL EXTENSION {AUD['design']['thumb_proximal_extension_mm']:.2f}; DISTAL LENGTH {AUD['design']['thumb_distal_length_mm']:.2f}.\n"
f"CMC HOUSING: Ø{housing_od:.2f} x {housing_len:.2f} LG; YOKE: 2 ACTIVE EARS ONLY (ZERO UNUSED EARS).\n"
f"SWIVEL LUG: JOURNAL Ø{lug_od:.2f}, BORE Ø3.10 H7; PRONATION COLLAR: Ø{collar_od:.2f} OD x {collar_len:.2f} LG, COAXIAL BORE Ø10.10.\n"
f"THUMB_LINK1: PLANAR BAR {AUD['design']['link_width_mm']:.2f} W x {AUD['design']['link_thickness_mm']:.2f} THK, ANCHORED TO PRONATION COLLAR, C-C {link_len:.2f} AT POSE 1; END BORES Ø3.10 H7.\n"
f"THUMB DISTAL: R{AUD['design']['distal_tip_dome_radius_mm']['thumb']:.2f} TIP DOME; CONFORMAL SILICONE PAD 12.40 W x 11.20 L x 3.30 THK, 1.30 PROUD, PERIMETER FILLET 1.50.\n"
"ALL Ø3.10 H7 PIN BORES: IP FORK/TONGUE, LINK1 A/E, LUG a2 AND YOKE EYE; PINS Ø3.00 FLUSH.\n"
"DATUM E = PRONATION JOURNAL AXIS; PRONATION JOURNAL COAXIALITY Ø0.02 RELATIVE TO DATUM E (BOXED FCF ABOVE).\n"
"EXPLODED VIEW 17-25: 17 HOUSING, 18 YOKE, 19 LUG, 20 COLLAR, 21 PROXIMAL, 22 DISTAL, 23 LINK1, 24 PAD, 25 PINS.\n"
"MATERIALS (STEALTH_RED): 17 HOUSING = Al 7075-T6 (Type III Matte Obsidian); 20 COLLAR = Al 7075-T6 (Type II Aerospace Crimson Red); 18,19,21,22,23 = Al 7075-T6 (Satin Titanium / Clear Anodize); 25 PINS = 17-4PH H900 Steel (Polished); 24 PAD = Silicone Elastomer (Charcoal).\n"
"ALL DIMENSIONS mm; ISO 2768-mK; ASME Y14.5-2018."
)
cap4n=1.70; lh4=wrap(note4,194,cap4n); G4=3.05
TB(pieces,212.0,139.0,lh4,cap=cap4n,gap=G4,align='left')
print('S4 notes lines',len(lh4),'bottom',139.0-(len(lh4)-1)*G4)
S4.group('NOTES_S4',pieces)

# ================= SHEET 5 =================
def num(expr):
    m=re.search(r'[-+]?[0-9]*\.?[0-9]+',str(expr)); return float(m.group()) if m else None
F5={f.get('name'):f for f in DOC['features']}
barrel_od=2*num(F5['actuator_1_housing_barrel_outer']['radius'])
barrel_id=2*num(F5['actuator_1_barrel_bore']['radius'])
collar_bore=2*num(F5['actuator_1_collar_bore']['radius'])
screw_od=2*num(F5['actuator_1_screw_main']['radius'])
spts=F5['actuator_1_thread_sketch']['sketch']['points']
thread_root_d=2*spts[1]['pos'][0]
pitch=num(F5['actuator_1_threads']['pattern']['spacing1'])
nut_od=2*num(F5['actuator_1_nut_main']['radius'])
rod_od=2*num(F5['actuator_1_slider_rod_main']['radius'])
rod_id=2*num(F5['actuator_1_slider_rod_bore']['radius'])
slot_pts=F5['actuator_1_slot_sketch']['sketch']['points']
slot_xs=[p['pos'][0] for p in slot_pts]; slot_width=max(slot_xs)-min(slot_xs)
key_pts=F5['actuator_1_key_sketch']['sketch']['points']
key_xs=[p['pos'][0] for p in key_pts]; key_w=max(key_xs)-min(key_xs)
jam_pts=F5['actuator_1_jam_nut_sketch']['sketch']['points']
jam_xs=[p['pos'][0] for p in jam_pts if p['id']!='origin']; jam_af=max(jam_xs)-min(jam_xs)
jam_t=num(F5['actuator_1_jam_nut']['extent']['distance'])
pin_d_act=2*num(F5['actuator_1_anchor_bore']['radius'])

# Captions
pieces=[]
for key,lines,y in [
 ('s5_palmar',['PALMAR FRONT VIEW - ACTUATOR_1','SCALE 1:1'],171.0),
 ('s5_sec',['FULL YZ AXIAL CUTAWAY - SECTION A-A','SCALE 1:1'],171.0),
]:
    TB(pieces,(bnd(key)[0]+bnd(key)[2])/2,y,lines,cap=2.0,gap=3.2,align='centre')
T(pieces,288.5,267.0,'EXPLODED VIEW - ACTUATOR_1  SCALE 1:1',2.0,'centre')
S5.group('CAPTIONS_S5',pieces)

# Exploded axis and balloons 2..8
pieces=[]
x=205.0
while x<372:
    L(pieces,(x,245.0),(min(x+3.0,372),245.0)); x+=5.5
for num_,cx in [(2,234.5),(3,266.2),(4,285.5),(5,305.75),(6,328.7),(7,350.3),(8,362.05)]:
    CIRC(pieces,cx,229.5,2.2); T(pieces,cx,229.45,str(num_),1.75,'centre')
S5.group('EXPLODED_MARKS_S5',pieces)

# Slot callout between palmar and section
pieces=[]
TB(pieces,61.0,226.0,[
 'MILLED SLOT',
 'WIDTH 3.20',
 'SPAN 26.43',
 's 17.12-43.55',
 'TRAVELING KEY'],cap=1.42,gap=2.6,align='left')
rear=[PARAMS['index_rear_x'],PARAMS['index_rear_y'],PARAMS['index_rear_z']]
horn=[PARAMS['index_x'],PARAMS['index_horn_y'],PARAMS['index_horn_z']]
L5=math.dist(rear,horn); uvec=[(horn[i]-rear[i])/L5 for i in range(3)]
gates=AUD['actuator_85deg_gates']['per_finger']['index']
sbot,stop=gates['slot_span_mm']
slot_at=lambda s:[rear[i]+uvec[i]*s for i in range(3)]
pt_slot=proj('s5_palmar',slot_at((sbot+stop)/2))
pt_slot_top=proj('s5_palmar',slot_at(stop-1.0))
pt_slot_bot=proj('s5_palmar',slot_at(sbot+1.0))
leader(pieces,[(60.8,222.5),(58.0,224.0),(pt_slot[0]+1.5,pt_slot[1]+2.0)])
leader(pieces,[(60.8,218.0),(57.0,221.0),(pt_slot_bot[0]+1.5,pt_slot_bot[1])])
leader(pieces,[(60.8,213.0),(56.5,226.0),(pt_slot_top[0]+1.5,pt_slot_top[1])])
S5.group('CALLOUT_SLOT_S5',pieces)

# Section feature callouts on right, sorted by target y descending
pieces=[]
sec_note_items=[
 (f'UPPER CLEVIS YOKE; HORN BORE Ø{pin_d_act:.2f} H7','actuator_1_clevis',None),
 (f'HEX JAM NUT AF {jam_af:.2f} x {jam_t:.2f}; 17-4PH H900 Steel (Polished)','actuator_1_jam_nut',None),
 (f'HOLLOW PUSHROD: Ø{rod_od:.2f} OD / Ø{rod_id:.2f} ID; WALL {(rod_od-rod_id)/2:.2f}','actuator_1_slider_rod',None),
 (f'STEPPED GLAND COLLAR: BORE Ø{collar_bore:.2f}; {(collar_bore-rod_od):.2f} DIA CLR ({(collar_bore-rod_od)/2:.2f}/SIDE)','actuator_1_collar',None),
 (f'TRAVELING NUT + KEY: NUT Ø{nut_od:.2f}; KEY {key_w:.2f} W','actuator_1_nut',None),
 (f'LEAD SCREW 17-4PH H900 STEEL (POLISHED): Ø{screw_od:.2f} OD; {pitch:.2f} MM/REV LEAD; ROOT Ø{thread_root_d:.2f}','actuator_1_screw',None),
 (f'MOTOR/ENCODER CAN + BARREL: OD {barrel_od:.2f} / ID {barrel_id:.2f}; Al 7075-T6 (Type III Matte Obsidian)','actuator_1_housing',None),
 (f'BASE ANCHOR BORE Ø{pin_d_act:.2f} H7 THRU','BASE_BORE',None),
]
items=[]
for txt,name,_ in sec_note_items:
    if name=='BASE_BORE': tgt=proj('s5_sec',[-27,-5,24])
    else: tgt=proj('s5_sec',body_center(name))
    items.append((tgt[1],txt,tgt))
items.sort(key=lambda z:-z[0])
fb_x=147.0; y_top=224.0; gap5=4.45
T(pieces,fb_x,y_top+4.0,'SECTION A-A - ACTUATOR FEATURE CALLOUTS',1.92,'left')
for i,(ty,txt,tgt) in enumerate(items):
    yy=y_top-i*gap5
    T(pieces,fb_x,yy,txt,1.62,'left')
    ex=fb_x-2.5
    leader(pieces,[(ex,yy),(ex-4.0,(yy+tgt[1])/2),(tgt[0]+1.6,tgt[1])])
S5.group('CALLOUTS_SECTION_S5',pieces)

# Coaxiality FCF + Datum D
pieces=[]
T(pieces,147.0,187.0,'AXIAL COAXIALITY:',1.7,'left')
fcf(pieces,183.0,185.2,[('coax',),('dia','0.02'),('text','D')],cap=1.8)
T(pieces,147.0,181.3,'DATUM D = BARREL / SCREW AXIS',1.62,'left')
sec_axis=proj('s5_sec',slot_at(30.0))
datum_box(pieces,139.6,233.5,'D',cap=1.8,tri_to=(sec_axis[0]+1.6,sec_axis[1]))
S5.group('FCF_DATUM_D_S5',pieces)

# Notes block
pieces=[]
note5=(
"SLOTTED LEAD-SCREW MICRO-ACTUATOR - DETAIL NOTES (REV D)\n"
f"ACTUATOR_1 (INDEX) SHOWN. TITLE BLOCK MASS {ACT_ALL_MASS} g = ALL FOUR MICRO-ACTUATORS + ANCHOR PINS (BOM ITEMS 2-9); ACTUATOR_1 = {ACT1_MASS} g.\n"
"MATERIALS (STEALTH_RED): HOUSING/SLOTTED BARREL (ITEM 2) Al 7075-T6 (Type III Matte Obsidian); COLLAR/NUT/CLEVIS (ITEMS 3,5,8) Al 7075-T6 (Type II Aerospace Crimson Red); LEAD SCREW/PUSHROD/JAM NUT/PINS (ITEMS 4,6,7,9) 17-4PH H900 Steel (Polished).\n"
f"STATIONARY GROUP: MOTOR/ENCODER CAN + SLOTTED BARREL OD {barrel_od:.2f} / BORE {barrel_id:.2f} + LEAD SCREW {screw_od:.2f} OD, {pitch:.2f} MM/REV LEAD, ROOT Ø{thread_root_d:.2f} + STEPPED TOP GLAND COLLAR.\n"
f"TRANSLATING GROUP: TRAVELING NUT + KEY ({key_w:.2f} W), TELESCOPING HOLLOW STEEL PUSHROD Ø{rod_od:.2f} OD / Ø{rod_id:.2f} ID, HEX JAM NUT AF {jam_af:.2f} x {jam_t:.2f}, UPPER CLEVIS YOKE.\n"
f"PALMAR ANTI-ROTATION SLOT: {slot_width:.2f} W MILLED THRU PALMAR BARREL FACE; TRAVELING KEY TRACKS IN SLOT. GLAND BORE Ø{collar_bore:.2f}: RADIAL CLEARANCE {(collar_bore-rod_od)/2:.2f}/SIDE TO ROD.\n"
f"PIN BORES: BASE ANCHOR AND CLEVIS HORN BORE Ø{pin_d_act:.2f} H7 THRU; DATUM D = BARREL/SCREW AXIS; COAXIALITY Ø0.02 RELATIVE TO D (BOXED FCF).\n"
"SCREW-BORE INTERNAL CLEARANCE: RADIAL 0.10/SIDE (Ø3.20 SCREW IN Ø3.40 BORE); AXIAL SCREW-TIP-TO-BORE-END PER TABLE (>= 1.00 REQ).\n"
"VERIFIED AT 85 DEG CURL: MIN EXPOSED STEEL PUSHROD 4.04 (>= 1.50 REQ); MIN ROUNDED TIP-TO-BARREL CLEARANCE 2.40 (>= 2.00 REQ).\n"
"PER-FINGER L(5 DEG), L(85 DEG), STROKE, BARREL L, SLOT SPAN, SCREW-BORE CLEARANCE AND EXPOSED ROD FROM audit/revD_kinematics_verification.json AND LOCKED CAD.\n"
"ALL DIMENSIONS mm; ISO 2768-mK; ASME Y14.5-2018."
)
cap5n=1.62; lh5=wrap(note5,250,cap5n); G5=3.05
TB(pieces,147.0,163.0,lh5,cap=cap5n,gap=G5,align='left')
print('S5 notes lines',len(lh5),'bottom',163.0-(len(lh5)-1)*G5)
S5.group('NOTES_S5',pieces)

# Per-finger table
pieces=[]
tx0=15.0; ty=126.0; tcap=1.75
colw=[32,42,44,36,40,78,48,56]; tx1=tx0+sum(colw)
title_h=4.3; head_h=5.4; row_h=6.0
total_h=title_h+head_h+4*row_h; tyb=ty-total_h
BOX(pieces,tx0,tyb,tx1,ty)
T(pieces,tx0+1.2,ty-title_h/2,'PER-FINGER STROKE & ENVELOPE TABLE (ACTUATOR_1..4; REV D AUDIT)',1.95,'left')
y=ty-title_h; L(pieces,(tx0,y),(tx1,y))
headers5=['FINGER','L_open 5° (mm)','L_closed 85° (mm)','STROKE (mm)','BARREL L (mm)','SLOT SPAN s_bot-s_top (L) mm','SCREW-BORE CLR (mm)','EXPOSED ROD 85° (>=1.50)']
cx=tx0
for cell,w in zip(headers5,colw):
    T(pieces,cx+w/2,y-head_h/2,cell,1.6,'centre'); cx+=w
y-=head_h; L(pieces,(tx0,y),(tx1,y))
for ri,fn_ in enumerate(['index','middle','ring','pinky']):
    g=AUD['actuator_85deg_gates']['per_finger'][fn_]
    sbot,stop=g['slot_span_mm']; spanlen=stop-sbot
    barrel_len=g['s_barrel_top_mm']-g['s_motor_top_mm']+0.6
    vals=[fn_.capitalize(),f"{g['L_5deg_mm']:.2f}",f"{g['L_85deg_mm']:.2f}",f"{g['stroke_mm']:.2f}",f"{barrel_len:.2f}",f"{sbot:.2f}-{stop:.2f} (L {spanlen:.2f})",f"{g['screw_tip_to_closed_bore_end_min_mm']:.2f}",f"{g['exposed_rod_at_85deg_mm']:.2f}"]
    cx=tx0
    for ci,(cell,w) in enumerate(zip(vals,colw)):
        al='left' if ci==0 else 'centre'; tx=cx+1.2 if al=='left' else cx+w/2
        T(pieces,tx,y-row_h/2,cell,tcap,al); cx+=w
    y-=row_h
    if ri<3: L(pieces,(tx0,y),(tx1,y))
cx=tx0
for w in colw[:-1]:
    cx+=w; L(pieces,(cx,ty-title_h),(cx,tyb))
T(pieces,tx0,tyb-4.0,'BARREL L = SLOTTED BARREL TUBE LENGTH = s_barrel_top - (s_motor_top - 0.60). SCREW-BORE CLR = AXIAL CLEARANCE FROM SCREW TIP TO CLOSED BORE END AT 85 DEG CURL (RADIAL 0.10/SIDE).',1.45,'left')
S5.group('TABLE_ACTUATOR_S5',pieces)

S1.commit(); S2.commit(); S3.commit(); S4.commit(); S5.commit()

# write final portable drawing
drawing['sources']=[{'id':SOURCE_ID,'path':'dexterous_hand_revD_source.sc'}]
FINAL_SCDWG=ROOT/'drawings'/'dexterous_hand_revD.scdwg'
with zipfile.ZipFile(FINAL_SCDWG,'w',zipfile.ZIP_DEFLATED) as z:
    z.writestr('container.json',json.dumps({"content":"drawing","format":"solidcraft-container/1"},separators=(',',':')))
    z.writestr('drawing.json',json.dumps(drawing,separators=(',',':')))
print('wrote',FINAL_SCDWG)
if '--export' in sys.argv:
    DRAW=ROOT/'drawings'
    cmds=[
      {"command":"drawing.open_file","params":{"path":str(FINAL_SCDWG)}},
      {"command":"drawing.export","params":{"format":"pdf","stamp":False,"path":str(DRAW/'dexterous_hand_revD_drawings.pdf')}},
      {"command":"drawing.export","params":{"format":"png","sheet":"Sheet 1","dpi":300,"colour":"rgb","path":str(DRAW/'sheet1_assembly_revD.png')}},
      {"command":"drawing.export","params":{"format":"png","sheet":"Sheet 2","dpi":300,"colour":"rgb","path":str(DRAW/'sheet2_palm_frame_revD.png')}},
      {"command":"drawing.export","params":{"format":"png","sheet":"Sheet 3","dpi":300,"colour":"rgb","path":str(DRAW/'sheet3_index_finger_revD.png')}},
      {"command":"drawing.export","params":{"format":"png","sheet":"Sheet 4","dpi":300,"colour":"rgb","path":str(DRAW/'sheet4_thumb_cmc_revD.png')}},
      {"command":"drawing.export","params":{"format":"png","sheet":"Sheet 5","dpi":300,"colour":"rgb","path":str(DRAW/'sheet5_actuator_detail_revD.png')}},
    ]
    exp_script=BUILD/'export_final.json'
    exp_script.write_text(json.dumps({"commands":cmds}))
    run_cli(['run','--in',str(SOURCE_SC),str(exp_script),'--quiet'])
    print('exported PDF and 300 DPI PNGs')
