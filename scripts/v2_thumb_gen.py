import numpy as np, math, json, os
TMP="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
def Rx(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
Q=Rz(-36)@Ry(-2)@Rx(13)
tr=np.trace(Q); ang=math.acos((tr-1)/2); qaxis=np.array([Q[2,1]-Q[1,2],Q[0,2]-Q[2,0],Q[1,0]-Q[0,1]])/(2*math.sin(ang)); qang=math.degrees(ang)
v0=Q@np.array([1.,0,0]); u0=Q@np.array([0.,0,1]); w0=Q@np.array([0.,1.,0])
beta=44.8; a=np.array([0.,math.sin(math.radians(beta)),math.cos(math.radians(beta))]); C=np.array([-44.,6.,36.]); d=np.array([-10.6,-2.6,7.6]); M0=C+d
pvec=np.array([0.,math.cos(math.radians(beta)),-math.sin(math.radians(beta))])
Splus=C+6.25*a; Sminus=C-6.25*a
Pplus=M0+5.45*v0; Pminus=M0-5.45*v0
def unit(v): return v/np.linalg.norm(v)
armp_u=unit(Pplus-Splus); armp_L=np.linalg.norm(Pplus-Splus)
armm_u=unit(Pminus-Sminus); armm_L=np.linalg.norm(Pminus-Sminus)
A0=M0+7*w0-4*u0
P5=C+6.25*a+4.4*np.array([1.,0,0])-4.08*pvec
MCP_EAR_MINUS=M0-5.45*v0; MCP_EAR_PLUS=M0+3.25*v0
PADT=math.radians(-63.0)
cmds=[]
def add(cmd, **p): cmds.append({'command':cmd,'params':p})
def n(x): return [float(f'{v:.9f}') for v in x]
# ---------------- Yoke at open pose ----------------
add('solid.cylinder', diameter='18 mm', height='2 mm', base=n(Sminus), axis=n(a), operation='new', body_name='thumb_cmc_yoke', name='thumb_yoke_cmc_ear_minus')
add('solid.cylinder', diameter='18 mm', height='2 mm', base=n(C+4.25*a), axis=n(a), operation='new', body_name='ty_cmc_ear_p', name='thumb_yoke_cmc_ear_plus')
add('solid.cylinder', diameter='6 mm', height=f'{armp_L:.9f} mm', base=n(Splus), axis=n(armp_u), operation='new', body_name='ty_arm_p', name='thumb_yoke_arm_plus')
add('solid.cylinder', diameter='6 mm', height=f'{armm_L:.9f} mm', base=n(Sminus), axis=n(armm_u), operation='new', body_name='ty_arm_m', name='thumb_yoke_arm_minus')
add('solid.cylinder', diameter='10 mm', height='2.2 mm', base=n(MCP_EAR_MINUS), axis=n(v0), operation='new', body_name='ty_mcp_ear_m', name='thumb_yoke_mcp_ear_minus')
add('solid.cylinder', diameter='10 mm', height='2.2 mm', base=n(MCP_EAR_PLUS), axis=n(v0), operation='new', body_name='ty_mcp_ear_p', name='thumb_yoke_mcp_ear_plus')
add('solid.cylinder', diameter='6 mm', height='3.15 mm', base=n(A0+1.5*v0), axis=n(v0), operation='new', body_name='ty_anchor', name='thumb_yoke_anchor_boss')
add('solid.sphere', radius='2.8 mm', center=n(P5), operation='new', body_name='ty_horn_ball', name='thumb_yoke_horn_ball')
add('solid.combine', target='thumb_cmc_yoke', tools=['ty_cmc_ear_p','ty_arm_p','ty_arm_m','ty_mcp_ear_m','ty_mcp_ear_p','ty_anchor','ty_horn_ball'], operation='join', name='thumb_cmc_yoke_join')
# yoke bores before CMC move
add('solid.cylinder', diameter='5.2 mm', height='16 mm', base=n(C-8*a), axis=n(a), operation='cut', targets=['thumb_cmc_yoke'], name='thumb_yoke_cmc_bore')
add('solid.cylinder', diameter='pin_bore_d', height='12 mm', base=n(M0-6*v0), axis=n(v0), operation='cut', targets=['thumb_cmc_yoke'], name='thumb_yoke_mcp_bore')
add('solid.cylinder', diameter='pin_bore_d', height='5 mm', base=n(A0+1.0*v0), axis=n(v0), operation='cut', targets=['thumb_cmc_yoke'], name='thumb_yoke_anchor_bore')
add('solid.move', bodies=['thumb_cmc_yoke'], axis=n(a), angle='thumb_opp_rot', origin=n(C), name='thumb_cmc_yoke_cmc_place')
# ---------------- Thumb proximal ----------------
add('solid.box', length='6 mm', width='9 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name='thumb_proximal', name='thumb_proximal_tongue')
add('solid.box', length='12.6 mm', width='14 mm', height='thumb_prox_len - 10 mm', center=['-1.7 mm',0,'(thumb_prox_len + 4 mm)/2'], operation='new', body_name='tp_main', name='thumb_proximal_main')
add('solid.box', length='9.6 mm', width='14 mm', height='7 mm', center=['-0.2 mm',0,'thumb_prox_len - 3.5 mm'], operation='new', body_name='tp_fork', name='thumb_proximal_forkblock')
add('solid.combine', target='thumb_proximal', tools=['tp_main','tp_fork'], operation='join', name='thumb_proximal_join')
add('solid.box', length='6.5 mm', width='16 mm', height='8 mm', center=[0,0,'thumb_prox_len - 2 mm'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_distal_slot')
add('solid.cylinder', diameter='pin_bore_d', height='8 mm', base=['-4 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_mcp_bore')
add('solid.cylinder', diameter='pin_bore_d', height='12.5 mm', base=['-6.5 mm',0,'thumb_prox_len'], axis=[1,0,0], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_dip_bore')
add('solid.box', length='3 mm', width='2 mm', height='thumb_prox_len - 11 mm', center=[0,'-6.5 mm','(thumb_prox_len + 7 mm)/2'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_dorsal_channel')
add('solid.box', length='16 mm', width='5 mm', height='thumb_prox_len - 24 mm', center=[0,0,'thumb_prox_len/2'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_side_pocket')
# ---------------- Thumb distal ----------------
add('solid.box', length='6 mm', width='9 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name='thumb_distal', name='thumb_distal_tongue')
add('solid.box', length='15 mm', width='12 mm', height='26 mm', center=[0,0,'13 mm'], operation='new', body_name='td_main', name='thumb_distal_main')
add('solid.box', length='3.65 mm', width='5.5 mm', height='16 mm', center=['2.825 mm','-2.75 mm','-6 mm'], operation='new', body_name='td_lobe', name='thumb_distal_link1_lobe')
add('solid.combine', target='thumb_distal', tools=['td_main','td_lobe'], operation='join', name='thumb_distal_join')
add('solid.cylinder', diameter='pin_bore_d', height='16 mm', base=['-8 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_distal'], name='thumb_distal_dip_bore')
add('solid.cylinder', diameter='pin_bore_d', height='16 mm', base=['-8 mm','thumb_et_y','thumb_et_z'], axis=[1,0,0], operation='cut', targets=['thumb_distal'], name='thumb_distal_link1_bore')
add('solid.box', length='3 mm', width='2 mm', height='17 mm', center=[0,'-5.5 mm','14.5 mm'], operation='cut', targets=['thumb_distal'], name='thumb_distal_dorsal_channel')
# tilted cradle cutter
add('solid.box', length='13.2 mm', width='6 mm', height='16.2 mm', center=[0,'0.75 mm',0], operation='new', body_name='td_cradle_cut', name='thumb_cradle_cutter')
add('solid.move', bodies=['td_cradle_cut'], axis=[1,0,0], angle='-thumb_pad_tilt', origin=[0,0,0], translate=[0,'thumb_pad_yp','thumb_pad_zp'], name='thumb_cradle_cutter_place')
add('solid.combine', target='thumb_distal', tools=['td_cradle_cut'], operation='cut', name='thumb_distal_tilted_cradle')
# ---------------- Thumb pad ----------------
add('solid.box', length='12.8 mm', width='4.5 mm', height='15.8 mm', center=[0,0,0], operation='new', body_name='thumb_pad', name='thumb_pad_body')
add('solid.move', bodies=['thumb_pad'], axis=[1,0,0], angle='-thumb_pad_tilt', origin=[0,0,0], translate=[0,'thumb_pad_yp','thumb_pad_zp'], name='thumb_pad_tilt')
# ---------------- Thumb link1 ----------------
L1=28.0701730403
add('sketch.create', plane='YZ', offset='-link_bar_t/2', name='ThumbLink1Profile')
add('sketch.slot.center_to_center', p0=[0,0], p1=[0,L1], width='link_bar_w')
add('sketch.finish')
add('solid.extrude', distance='link_bar_t', operation='new', body_name='thumb_link1', name='thumb_link1_body')
add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_link1'], name='thumb_link1_bore_A')
add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,L1], axis=[1,0,0], operation='cut', targets=['thumb_link1'], name='thumb_link1_bore_E')
# ---------------- Moves to pose ----------------
qax=n(qaxis); qangstr=f'{qang:.9f} deg'; aax=n(a); Cc=n(C)
add('solid.move', bodies=['thumb_proximal'], axis=[1,0,0], angle='-thumb_curl_deg', origin=[0,0,0], name='thumb_proximal_flex')
add('solid.move', bodies=['thumb_proximal'], axis=qax, angle=qangstr, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name='thumb_proximal_qbase')
add('solid.move', bodies=['thumb_proximal'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_proximal_cmc')
add('solid.move', bodies=['thumb_distal'], axis=[1,0,0], angle='-thumb_delta', origin=[0,0,0], name='thumb_distal_flex')
add('solid.move', bodies=['thumb_distal'], axis=qax, angle=qangstr, origin=[0,0,0], translate=['thumb_dist_tx','thumb_dist_ty','thumb_dist_tz'], name='thumb_distal_qbase')
add('solid.move', bodies=['thumb_distal'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_distal_cmc')
add('solid.move', bodies=['thumb_pad'], axis=[1,0,0], angle='-thumb_delta', origin=[0,0,0], name='thumb_pad_flex')
add('solid.move', bodies=['thumb_pad'], axis=qax, angle=qangstr, origin=[0,0,0], translate=['thumb_dist_tx','thumb_dist_ty','thumb_dist_tz'], name='thumb_pad_qbase')
add('solid.move', bodies=['thumb_pad'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_pad_cmc')
add('solid.move', bodies=['thumb_link1'], axis=[1,0,0], angle='-thumb_L1_psi', origin=[0,0,0], translate=['thumb_link1_xoff','7 mm','-4 mm'], name='thumb_link1_construct')
add('solid.move', bodies=['thumb_link1'], axis=qax, angle=qangstr, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name='thumb_link1_qbase')
add('solid.move', bodies=['thumb_link1'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_link1_cmc')
# ---------------- Thumb pins ----------------
pin_defs=[
 ('thumb_pin_mcp',['-5.45 mm',0,0],'10.9 mm'),
 ('thumb_pin_dip',['-5 mm','thumb_Py','thumb_Pz'],'9.6 mm'),
 ('thumb_pin_A',['1.5 mm','7 mm','-4 mm'],'5.6 mm'),
 ('thumb_pin_E',['1 mm','thumb_E_y','thumb_E_z'],'6.1 mm'),
]
for name,base,h in pin_defs:
 add('solid.cylinder', diameter='pin_d', height=h, base=base, axis=[1,0,0], operation='new', body_name=name, name=name)
for name,_,_ in pin_defs:
 add('solid.move', bodies=[name], axis=qax, angle=qangstr, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name=name+'_qbase')
 add('solid.move', bodies=[name], axis=aax, angle='thumb_opp_rot', origin=Cc, name=name+'_cmc')
# CMC pin directly at final axis (axis invariant under opp)
add('solid.cylinder', diameter='4.9 mm', height='12.5 mm', base=n(C-6.25*a), axis=aax, operation='new', body_name='thumb_pin_cmc', name='thumb_pin_cmc')
add('solid.combine', target='thumb_pin_mcp', tools=['thumb_pin_dip','thumb_pin_A','thumb_pin_E','thumb_pin_cmc'], operation='join', touching='one_body', name='thumb_pins_join')
add('body.rename', body='thumb_pin_mcp', name='thumb_pins')
# ---------------- Actuator_5 ----------------
# barrel main starts at offset; eye and neck
add('solid.cylinder', diameter='thumb_actuator_barrel_d', height='thumb_actuator_barrel_len', base=['thumb_rear_x + thumb_act_ux * thumb_actuator_offset','thumb_rear_y + thumb_act_uy * thumb_actuator_offset','thumb_rear_z + thumb_act_uz * thumb_actuator_offset'], axis=['thumb_act_ux','thumb_act_uy','thumb_act_uz'], operation='new', body_name='actuator_5_barrel', name='actuator_5_barrel_main')
add('solid.cylinder', diameter='6.4 mm', height='4 mm', base=['thumb_rear_x - 2 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='new', body_name='a5_rear_eye_tmp', name='actuator_5_rear_eye')
add('solid.cylinder', diameter='4 mm', height='thumb_actuator_offset + 1 mm', base=['thumb_rear_x','thumb_rear_y','thumb_rear_z'], axis=['thumb_act_ux','thumb_act_uy','thumb_act_uz'], operation='new', body_name='a5_neck_tmp', name='actuator_5_neck')
add('solid.combine', target='actuator_5_barrel', tools=['a5_rear_eye_tmp','a5_neck_tmp'], operation='join', name='actuator_5_join_eye_neck')
add('solid.cylinder', diameter='pin_bore_d', height='9 mm', base=['thumb_rear_x - 4.5 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='cut', targets=['actuator_5_barrel'], name='actuator_5_rear_bore')
add('solid.cylinder', diameter='thumb_actuator_rod_d', height='thumb_act_rod_len', base=['thumb_act_barrel_end_x','thumb_act_barrel_end_y','thumb_act_barrel_end_z'], axis=['thumb_act_ux','thumb_act_uy','thumb_act_uz'], operation='new', body_name='actuator_5_rod', name='actuator_5_rod_main')
add('solid.sphere', radius='4 mm', center=['thumb_horn_x','thumb_horn_y','thumb_horn_z'], operation='new', body_name='a5_socket_tmp', name='actuator_5_socket_outer')
add('solid.combine', target='actuator_5_rod', tools=['a5_socket_tmp'], operation='join', name='actuator_5_join_socket')
add('solid.sphere', radius='3 mm', center=['thumb_horn_x','thumb_horn_y','thumb_horn_z'], operation='cut', targets=['actuator_5_rod'], name='actuator_5_socket_cavity')
# act5 rail ears on palm at rear point (x=-24): inner faces +-2.25, thickness1.8, outer +-4.05, radius4
add('solid.cylinder', diameter='8 mm', height='1.8 mm', base=['thumb_rear_x - 4.05 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='new', body_name='a5_rail_ear_l', name='actuator_5_rail_ear_l')
add('solid.cylinder', diameter='8 mm', height='1.8 mm', base=['thumb_rear_x + 2.25 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='new', body_name='a5_rail_ear_r', name='actuator_5_rail_ear_r')
add('solid.combine', target='palm_frame', tools=['a5_rail_ear_l','a5_rail_ear_r'], operation='join', name='palm_act5_rail_ears')
add('solid.cylinder', diameter='pin_bore_d', height='9 mm', base=['thumb_rear_x - 4.5 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='cut', targets=['palm_frame'], name='act5_rail_pin_bore')
add('solid.cylinder', diameter='pin_d', height='8.1 mm', base=['thumb_rear_x - 4.05 mm','thumb_rear_y','thumb_rear_z'], axis=[1,0,0], operation='new', body_name='act5_pin_tmp', name='actuator_5_pin')
add('solid.combine', target='actuator_pins', tools=['act5_pin_tmp'], operation='join', touching='one_body', name='actuator_pins_join5')
out=os.path.join(TMP,'v2_thumb_geom.json'); json.dump({'commands':cmds},open(out,'w'),indent=1)
print(len(cmds),out,'qaxis',qaxis,'qang',qang,'P5',P5)
