import json, sys, os
TMP="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
configs={
 'index': dict(f='index', sign=-1, L1=38.255129, L2=26.03728776*0.94),
 'middle':dict(f='middle', sign=-1, L1=41.007963, L2=26.03728776*1.0),
 'ring':  dict(f='ring', sign=1, L1=38.714646, L2=26.03728776*0.95),
 'pinky': dict(f='pinky', sign=1, L1=30.920061, L2=26.03728776*0.78),
}
def cmds_for(c):
 f=c['f']; s=c['sign']; L1=c['L1']; L2=c['L2']; C=[]
 def add(cmd, **p): C.append({'command':cmd,'params':p})
 prox_main_cx = 1.75 if s==-1 else -1.75
 mid_main_cx = -0.80 if s==-1 else 0.80
 mid_lobe_cx = -1.5 if s==-1 else 1.5
 dist_lobe_cx = 2.975 if s==-1 else -2.975
 # proximal
 add('solid.box', length='6 mm', width='8 mm', height='13 mm', center=[0,0,'2.5 mm'], operation='new', body_name=f'{f}_proximal', name=f'{f}_proximal_tongue')
 add('solid.box', length='9.5 mm', width='13 mm', height=f'{f}_Lp - 11 mm', center=[f'{prox_main_cx} mm',0,f'({f}_Lp + 5 mm)/2'], operation='new', body_name=f'{f}_p_main', name=f'{f}_proximal_main')
 add('solid.box', length='10 mm', width='13 mm', height='9 mm', center=[0,0,f'{f}_Lp - 4.5 mm'], operation='new', body_name=f'{f}_p_fork', name=f'{f}_proximal_forkblock')
 add('solid.box', length='4 mm', width='6.5 mm', height='5 mm', center=[0,'8.75 mm','8 mm'], operation='new', body_name=f'{f}_p_horn', name=f'{f}_proximal_horn_tongue')
 add('solid.combine', target=f'{f}_proximal', tools=[f'{f}_p_main',f'{f}_p_fork',f'{f}_p_horn'], operation='join', name=f'{f}_proximal_join')
 add('solid.box', length='6.5 mm', width='16 mm', height='8 mm', center=[0,0,f'{f}_Lp - 2 mm'], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_pip_slot')
 add('solid.cylinder', diameter='pin_bore_d', height='8 mm', base=['-4 mm',0,0], axis=[1,0,0], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_mcp_bore')
 add('solid.cylinder', diameter='pin_bore_d', height='12 mm', base=['-6 mm',0,f'{f}_Lp'], axis=[1,0,0], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_pip_bore')
 add('solid.cylinder', diameter='pin_bore_d', height='6 mm', base=['-3 mm','11 mm','8 mm'], axis=[1,0,0], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_horn_bore')
 add('solid.box', length='3 mm', width='2 mm', height=f'{f}_Lp - 11 mm', center=[0,'-6 mm',f'({f}_Lp + 7 mm)/2'], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_dorsal_channel')
 add('solid.box', length='14 mm', width='5 mm', height=f'{f}_Lp - 26 mm', center=[0,0,f'({f}_Lp + 2 mm)/2'], operation='cut', targets=[f'{f}_proximal'], name=f'{f}_proximal_side_pocket')
 # middle
 add('solid.box', length='6 mm', width='9 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name=f'{f}_middle', name=f'{f}_middle_tongue')
 add('solid.box', length='11.4 mm', width='11.5 mm', height=f'{f}_Lm - 7 mm', center=[f'{mid_main_cx} mm',0,f'({f}_Lm + 7 mm)/2'], operation='new', body_name=f'{f}_m_shaft', name=f'{f}_middle_shaft')
 add('solid.box', length='3 mm', width='8 mm', height='14 mm', center=[f'{mid_lobe_cx} mm','-3 mm','-5 mm'], operation='new', body_name=f'{f}_m_lobe', name=f'{f}_middle_link1_lobe')
 add('solid.combine', target=f'{f}_middle', tools=[f'{f}_m_shaft',f'{f}_m_lobe'], operation='join', name=f'{f}_middle_join')
 add('solid.box', length='6.5 mm', width='16 mm', height='8 mm', center=[0,0,f'{f}_Lm - 2 mm'], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_dip_slot')
 add('solid.cylinder', diameter='pin_bore_d', height='8 mm', base=['-4 mm',0,0], axis=[1,0,0], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_pip_bore')
 if s==-1: dip_base='-7 mm'
 else: dip_base='-5.5 mm'
 add('solid.cylinder', diameter='pin_bore_d', height='12.5 mm', base=[dip_base,0,f'{f}_Lm'], axis=[1,0,0], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_dip_bore')
 l1_base='-4 mm' if s==-1 else '-2 mm'
 add('solid.cylinder', diameter='pin_bore_d', height='6 mm', base=[l1_base,f'{f}_em_y',f'{f}_em_z'], axis=[1,0,0], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_link1_bore')
 add('solid.box', length='3 mm', width='2 mm', height=f'{f}_Lm - 10 mm', center=[0,'-5.25 mm',f'({f}_Lm + 6 mm)/2'], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_dorsal_channel')
 add('solid.box', length='14 mm', width='4.5 mm', height=f'{f}_Lm - 18 mm', center=[0,0,f'({f}_Lm + 2 mm)/2'], operation='cut', targets=[f'{f}_middle'], name=f'{f}_middle_side_pocket')
 # distal
 add('solid.box', length='6 mm', width='8.5 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name=f'{f}_distal', name=f'{f}_distal_tongue')
 add('solid.box', length='12.5 mm', width='11 mm', height=f'{f}_Ld - 1.5 mm', center=[0,0,f'({f}_Ld + 1.5 mm)/2'], operation='new', body_name=f'{f}_d_main', name=f'{f}_distal_main')
 add('solid.box', length='3.95 mm', width='5 mm', height='10 mm', center=[f'{dist_lobe_cx} mm','-2.5 mm','-3 mm'], operation='new', body_name=f'{f}_d_lobe', name=f'{f}_distal_link2_lobe')
 add('solid.combine', target=f'{f}_distal', tools=[f'{f}_d_main',f'{f}_d_lobe'], operation='join', name=f'{f}_distal_join')
 add('solid.cylinder', diameter='pin_bore_d', height='16 mm', base=['-8 mm',0,0], axis=[1,0,0], operation='cut', targets=[f'{f}_distal'], name=f'{f}_distal_dip_bore')
 add('solid.cylinder', diameter='pin_bore_d', height='16 mm', base=['-8 mm',f'{f}_ed_y',f'{f}_ed_z'], axis=[1,0,0], operation='cut', targets=[f'{f}_distal'], name=f'{f}_distal_link2_bore')
 add('solid.box', length='11 mm', width='3.5 mm', height='14 mm', center=[0,'4.25 mm',f'{f}_Ld - 10 mm'], operation='cut', targets=[f'{f}_distal'], name=f'{f}_distal_tactile_cradle')
 add('solid.box', length='3 mm', width='2 mm', height=f'{f}_Ld - 9 mm', center=[0,'-5 mm',f'({f}_Ld + 3 mm)/2'], operation='cut', targets=[f'{f}_distal'], name=f'{f}_distal_dorsal_channel')
 # pad
 add('solid.box', length='10.8 mm', width='4.5 mm', height='13.8 mm', center=[0,'4.75 mm',f'{f}_Ld - 10 mm'], operation='new', body_name=f'{f}_pad', name=f'{f}_pad_body')
 # links
 add('sketch.create', plane='YZ', offset='-link_bar_t/2', name=f'{f.capitalize()}Link1Profile')
 add('sketch.slot.center_to_center', p0=[0,0], p1=[0,L1], width='link_bar_w')
 add('sketch.finish')
 add('solid.extrude', distance='link_bar_t', operation='new', body_name=f'{f}_link1', name=f'{f}_link1_body')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,0], axis=[1,0,0], operation='cut', targets=[f'{f}_link1'], name=f'{f}_link1_bore_A')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,L1], axis=[1,0,0], operation='cut', targets=[f'{f}_link1'], name=f'{f}_link1_bore_E')
 add('sketch.create', plane='YZ', offset='-link_bar_t/2', name=f'{f.capitalize()}Link2Profile')
 add('sketch.slot.center_to_center', p0=[0,0], p1=[0,L2], width='link_bar_w')
 add('sketch.finish')
 add('solid.extrude', distance='link_bar_t', operation='new', body_name=f'{f}_link2', name=f'{f}_link2_body')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,0], axis=[1,0,0], operation='cut', targets=[f'{f}_link2'], name=f'{f}_link2_bore_B')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,L2], axis=[1,0,0], operation='cut', targets=[f'{f}_link2'], name=f'{f}_link2_bore_E')
 # moves
 add('solid.move', bodies=[f'{f}_proximal'], axis=[1,0,0], angle=f'-{f}_curl_deg', origin=[0,0,0], translate=[f'{f}_x','0 mm',f'{f}_mcp_z'], name=f'{f}_proximal_place')
 add('solid.move', bodies=[f'{f}_middle'], axis=[1,0,0], angle=f'-{f}_gamma', origin=[0,0,0], translate=[f'{f}_x',f'{f}_PIP_y',f'{f}_PIP_z'], name=f'{f}_middle_place')
 add('solid.move', bodies=[f'{f}_distal'], axis=[1,0,0], angle=f'-{f}_delta', origin=[0,0,0], translate=[f'{f}_x',f'{f}_DIP_y',f'{f}_DIP_z'], name=f'{f}_distal_place')
 add('solid.move', bodies=[f'{f}_pad'], axis=[1,0,0], angle=f'-{f}_delta', origin=[0,0,0], translate=[f'{f}_x',f'{f}_DIP_y',f'{f}_DIP_z'], name=f'{f}_pad_place')
 add('solid.move', bodies=[f'{f}_link1'], axis=[1,0,0], angle=f'-{f}_L1_psi', origin=[0,0,0], translate=[f'{f}_x + {f}_link1_xoff',f'{f}_L1_A_y',f'{f}_L1_A_z'], name=f'{f}_link1_place')
 add('solid.move', bodies=[f'{f}_link2'], axis=[1,0,0], angle=f'-{f}_L2_psi', origin=[0,0,0], translate=[f'{f}_x + {f}_link2_xoff',f'{f}_L2_B_yw',f'{f}_L2_B_zw'], name=f'{f}_link2_place')
 # pins
 pin_defs=[]
 pin_defs.append([f'{f}_pins',f'{f}_x - 7.75 mm','0 mm',f'{f}_mcp_z','15.5 mm'])
 pin_defs.append([f'{f}_pin_tmp2',f'{f}_x - 5 mm',f'{f}_PIP_y',f'{f}_PIP_z','10 mm'])
 if s==-1: pin_defs.append([f'{f}_pin_tmp3',f'{f}_x - 6.5 mm',f'{f}_DIP_y',f'{f}_DIP_z','11.4 mm'])
 else: pin_defs.append([f'{f}_pin_tmp3',f'{f}_x - 4.9 mm',f'{f}_DIP_y',f'{f}_DIP_z','11.4 mm'])
 if s==-1:
  pin_defs.append([f'{f}_pin_tmp4',f'{f}_x - 7.75 mm',f'{f}_L1_A_y',f'{f}_L1_A_z','4 mm'])
  pin_defs.append([f'{f}_pin_tmp5',f'{f}_x - 5.95 mm',f'{f}_L1_E_y',f'{f}_L1_E_z','5.95 mm'])
  pin_defs.append([f'{f}_pin_tmp6',f'{f}_x + 4.3 mm',f'{f}_L2_B_yw',f'{f}_L2_B_zw','3.1 mm'])
  pin_defs.append([f'{f}_pin_tmp7',f'{f}_x + 0.5 mm',f'{f}_L2_E_yw',f'{f}_L2_E_zw','6.9 mm'])
 else:
  pin_defs.append([f'{f}_pin_tmp4',f'{f}_x + 3.75 mm',f'{f}_L1_A_y',f'{f}_L1_A_z','4 mm'])
  pin_defs.append([f'{f}_pin_tmp5',f'{f}_x + 0 mm',f'{f}_L1_E_y',f'{f}_L1_E_z','5.95 mm'])
  pin_defs.append([f'{f}_pin_tmp6',f'{f}_x - 7.4 mm',f'{f}_L2_B_yw',f'{f}_L2_B_zw','3.1 mm'])
  pin_defs.append([f'{f}_pin_tmp7',f'{f}_x - 7.4 mm',f'{f}_L2_E_yw',f'{f}_L2_E_zw','6.9 mm'])
 pin_defs.append([f'{f}_pin_tmp8',f'{f}_x - 3.5 mm',f'{f}_horn_y',f'{f}_horn_z','7 mm'])
 for name,x,y,z,h in pin_defs:
  add('solid.cylinder', diameter='pin_d', height=h, base=[x,y,z], axis=[1,0,0], operation='new', body_name=name, name=name)
 add('solid.combine', target=f'{f}_pins', tools=[p[0] for p in pin_defs[1:]], operation='join', touching='one_body', name=f'{f}_pins_join')
 return C

for name in sys.argv[1:]:
 cmds=cmds_for(configs[name]); out=os.path.join(TMP,f'v2_finger_{name}.json'); json.dump({'commands':cmds},open(out,'w'),indent=1); print(name,len(cmds),out)
