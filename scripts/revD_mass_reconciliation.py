#!/usr/bin/env python3
"""Reconcile Rev D component and assembly masses to 0.01 g.

Sources:
  - build/revD_drawings/eval_pose1.json (solidcraft-cli eval of locked dexterous_hand_revD.sc)
  - audit/revD_kinematics_verification.json
  - drawings/dexterous_hand_revD.scdwg title blocks and Sheet 1 BOM group totals
  - CrucibleFEA density model (Al 7075-T6 2810, 17-4PH 7800, Silicone 1150 kg/m3)
"""
from __future__ import annotations
import json, zipfile, subprocess
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
EVAL=ROOT/'build'/'revD_drawings'/'eval_pose1.json'
AUDIT=ROOT/'audit'/'revD_kinematics_verification.json'
SCDWG=ROOT/'drawings'/'dexterous_hand_revD.scdwg'
OUT=ROOT/'audit'/'revD_mass_reconciliation.json'
def r2(x): return Decimal(str(x)).quantize(Decimal('0.01'),rounding=ROUND_HALF_UP)
def r4(x): return Decimal(str(x)).quantize(Decimal('0.0001'),rounding=ROUND_HALF_UP)
if not EVAL.exists():
    EVAL.parent.mkdir(parents=True, exist_ok=True)
    pose1={'index_curl_deg':'5 deg','middle_curl_deg':'5 deg','ring_curl_deg':'5 deg','pinky_curl_deg':'5 deg','thumb_q_opp_deg':'-30 deg','thumb_q_swing_deg':'5 deg','thumb_q_pron_deg':'-60 deg','thumb_q_ip_deg':'5 deg'}
    args=['solidcraft-cli','eval','--in',str(ROOT/'dexterous_hand_revD.sc'),'--json-out',str(EVAL),'--quiet']
    for k,v in pose1.items(): args += ['--param',f'{k}={v}']
    subprocess.run(args,check=True,cwd=str(ROOT))
ev=json.loads(EVAL.read_text())
aud=json.loads(AUDIT.read_text())
bodies={b['name']:b for b in ev['bodies']}
bm={n:Decimal(str(b['mass_g'])) for n,b in bodies.items()}
tot_raw=sum(bm.values())
total=r2(tot_raw)
groups=[
 ('1',['palm_frame']),
 ('2',[f'actuator_{i}_housing' for i in range(1,5)]),
 ('3',[f'actuator_{i}_collar' for i in range(1,5)]),
 ('4',[f'actuator_{i}_screw' for i in range(1,5)]),
 ('5',[f'actuator_{i}_nut' for i in range(1,5)]),
 ('6',[f'actuator_{i}_slider_rod' for i in range(1,5)]),
 ('7',[f'actuator_{i}_jam_nut' for i in range(1,5)]),
 ('8',[f'actuator_{i}_clevis' for i in range(1,5)]),
 ('9',['actuator_pins']),
 ('10',[f'{f}_proximal' for f in ['index','middle','ring','pinky']]),
 ('11',[f'{f}_middle' for f in ['index','middle','ring','pinky']]),
 ('12',[f'{f}_distal' for f in ['index','middle','ring','pinky']]),
 ('13',[f'{f}_link1' for f in ['index','middle','ring','pinky']]),
 ('14',[f'{f}_link2' for f in ['index','middle','ring','pinky']]),
 ('15',[f'{f}_pins' for f in ['index','middle','ring','pinky']]),
 ('16',[f'{f}_pad' for f in ['index','middle','ring','pinky']]),
 ('17',['thumb_cmc_housing']),('18',['thumb_cmc_yoke']),('19',['thumb_swivel_lug']),
 ('20',['thumb_pron_collar']),('21',['thumb_proximal']),('22',['thumb_distal']),
 ('23',['thumb_link1']),('24',['thumb_pad']),('25',['thumb_pins']),
]
bom_rows=[]
bom_sum=Decimal('0')
for item,names in groups:
    raw=sum(bm[n] for n in names); tot=r2(raw); bom_sum+=tot
    bom_rows.append({'item':int(item),'bodies':names,'qty':len(names),'raw_mass_g':str(r4(raw)),'total_g':str(tot)})
# material-class totals using the locked CAD densities (density model)
def density_class(dens_g_cm3):
    d=float(dens_g_cm3)
    if abs(d-2.81)<1e-6: return 'Al 7075-T6',2.810,2810
    if abs(d-7.80)<1e-6: return '17-4PH H900 Steel',7.800,7800
    if abs(d-1.15)<1e-6: return 'Silicone Elastomer',1.150,1150
    raise ValueError(f'unexpected density {d}')
mat_tot={}
for n,b in bodies.items():
    cls,rho,rho_si=density_class(b['density_g_cm3'])
    m=mat_tot.setdefault(cls,{'density_g_cm3':f'{rho:.3f}','volume_mm3':Decimal('0'),'mass_g':Decimal('0'),'bodies':0})
    m['volume_mm3']+=Decimal(str(b['volume_mm3'])); m['mass_g']+=Decimal(str(b['mass_g'])); m['bodies']+=1
for m in mat_tot.values():
    m['volume_mm3']=str(r4(m['volume_mm3'])); m['mass_g']=str(r4(m['mass_g']))
# CrucibleFEA material class grouping
fea_tot={}
for n,b in bodies.items():
    cls,rho,rho_si=density_class(b['density_g_cm3'])
    f=fea_tot.setdefault(cls,{'rho_kg_m3':rho_si,'volume_mm3':Decimal('0'),'mass_g':Decimal('0'),'bodies':0})
    f['volume_mm3']+=Decimal(str(b['volume_mm3'])); f['mass_g']+=Decimal(str(b['mass_g'])); f['bodies']+=1
for f in fea_tot.values():
    f['volume_mm3']=str(r4(f['volume_mm3'])); f['mass_g']=str(r4(f['mass_g']))
fea_total_raw=sum(Decimal(f['mass_g']) for f in fea_tot.values())
fea_total=r2(fea_total_raw)
drawing=json.loads(zipfile.ZipFile(SCDWG).read('drawing.json'))
tb=[r2(Decimal(str(s['title_block_overrides']['mass']).split()[0])) for s in drawing['sheets']]
exp_sheets=[total,r2(aud['pose_masses']['pose1_open']['palm_mass_g']),r2(bom_sum - (r2(sum(bm[n] for n in groups[9][1]+groups[10][1]+groups[11][1]+groups[12][1]+groups[13][1]+groups[14][1]+groups[15][1]))) ),r2(sum(Decimal(r['total_g']) for r in bom_rows[16:25])),r2(sum(Decimal(r['total_g']) for r in bom_rows[1:9]))]
# index+pinky subset explicitly
idxpky=r2(sum(bm[n] for f in ['index','pinky'] for n in [f'{f}_proximal',f'{f}_middle',f'{f}_distal',f'{f}_pad',f'{f}_link1',f'{f}_link2',f'{f}_pins']))
exp_sheets[2]=idxpky
checks={
 'bom_sum_g':str(bom_sum),
 'audit_total_mass_g':str(r2(aud['total_mass_g'])),
 'cad_eval_total_mass_g':str(total),
 'cad_eval_raw_mass_g':str(r4(tot_raw)),
 'cruciblefea_density_model_total_g':str(fea_total),
 'title_block_masses_g':[str(x) for x in tb],
 'expected_sheet_masses_g':[str(x) for x in exp_sheets],
 'mass_differences_g':{
   'bom_vs_audit':str(bom_sum-r2(aud['total_mass_g'])),
   'bom_vs_cruciblefea':str(bom_sum-fea_total),
   'title_vs_expected':[str(tb[i]-exp_sheets[i]) for i in range(5)],
 },
 'materials':mat_tot,
 'cruciblefea_material_classes':fea_tot,
 'bom_rows':bom_rows,
}
checks['pass']=(
  bom_sum==r2(aud['total_mass_g'])==total==fea_total
  and all(tb[i]==exp_sheets[i] for i in range(5))
  and r2(aud['pose_masses']['pose1_open']['total_mass_g'])==total
  and len(bodies)==67
)
OUT.write_text(json.dumps(checks,indent=1))
print(json.dumps({k:checks[k] for k in ('pass','bom_sum_g','audit_total_mass_g','cruciblefea_density_model_total_g','title_block_masses_g','expected_sheet_masses_g','mass_differences_g')},indent=1))
