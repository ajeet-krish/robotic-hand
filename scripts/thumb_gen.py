import numpy as np, math, json, sys, os
TMP="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"

def Rx(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def make(euler, d, include_actuator=False):
 al,be,ga=euler
 Q=Rz(ga)@Ry(be)@Rx(al)
 tr=np.trace(Q); ang=math.acos(max(-1,min(1,(tr-1)/2))); axis=np.array([Q[2,1]-Q[1,2],Q[0,2]-Q[2,0],Q[1,0]-Q[0,1]])/(2*math.sin(ang))
 if np.linalg.det(Q)<0: raise ValueError('not right-handed')
 a=np.array([0.,math.sin(math.radians(35)),math.cos(math.radians(35))])
 C=np.array([-44.,6.,36.]); d=np.array(d,float); M0=C+d
 v0=Q@np.array([1.,0,0]); u0=Q@np.array([0.,0,1]); w0=Q@np.array([0.,1,0])
 H=C+8*a; Pbr=M0-6.5*u0; At0=M0+Q@np.array([0.,7.,-4.]); Qh=C+np.array([-8.,4.,2.])
 def unit(v):
  L=np.linalg.norm(v); return v/L
 arm_u=unit(Pbr-H); arm_L=np.linalg.norm(Pbr-H)
 conn_u=unit(At0+3*v0-Pbr); conn_L=np.linalg.norm(At0+3*v0-Pbr)
 horn_u=unit(Qh-H); horn_L=np.linalg.norm(Qh-H)
 cmds=[]
 def add(cmd, **p): cmds.append({'command':cmd,'params':p})
 # parameter updates
 add('parameters.change', name='thumb_q_axis_x', expression=f'{axis[0]:.12f}')
 add('parameters.change', name='thumb_q_axis_y', expression=f'{axis[1]:.12f}')
 add('parameters.change', name='thumb_q_axis_z', expression=f'{axis[2]:.12f}')
 add('parameters.change', name='thumb_q_angle', expression=f'{math.degrees(ang):.12f} deg')
 add('parameters.change', name='thumb_base_dx', expression=f'{d[0]} mm')
 add('parameters.change', name='thumb_base_dy', expression=f'{d[1]} mm')
 add('parameters.change', name='thumb_base_dz', expression=f'{d[2]} mm')
 add('parameters.change', name='thumb_dist_tx', expression=f'thumb_mcp_open_x + ({Q[0,1]:.12f}) * thumb_Py + ({Q[0,2]:.12f}) * thumb_Pz')
 add('parameters.change', name='thumb_dist_ty', expression=f'thumb_mcp_open_y + ({Q[1,1]:.12f}) * thumb_Py + ({Q[1,2]:.12f}) * thumb_Pz')
 add('parameters.change', name='thumb_dist_tz', expression=f'thumb_mcp_open_z + ({Q[2,1]:.12f}) * thumb_Py + ({Q[2,2]:.12f}) * thumb_Pz')
 add('parameters.change', name='thumb_v0_x', expression=f'{v0[0]:.12f}')
 add('parameters.change', name='thumb_v0_y', expression=f'{v0[1]:.12f}')
 add('parameters.change', name='thumb_v0_z', expression=f'{v0[2]:.12f}')
 add('parameters.change', name='thumb_u0_x', expression=f'{u0[0]:.12f}')
 add('parameters.change', name='thumb_u0_y', expression=f'{u0[1]:.12f}')
 add('parameters.change', name='thumb_u0_z', expression=f'{u0[2]:.12f}')
 add('parameters.change', name='thumb_w0_x', expression=f'{w0[0]:.12f}')
 add('parameters.change', name='thumb_w0_y', expression=f'{w0[1]:.12f}')
 add('parameters.change', name='thumb_w0_z', expression=f'{w0[2]:.12f}')
 # Yoke primitives at open
 def cyl(dia,h,base,axis,body=None,name=None,op='new'):
  p={'diameter':f'{dia} mm','height':f'{h} mm','base':[float(x) for x in base],'axis':[float(x) for x in (axis/np.linalg.norm(axis) if np.linalg.norm(axis)>1.001 else axis)],'operation':op,'name':name}
  if body: p['body_name']=body
  add('solid.cylinder', **p)
 # ensure axis unit where needed
 cyl(12,3,C+7.5*a,a,body='thumb_cmc_yoke',name='thumb_yoke_hub')
 cyl(8,arm_L,H,arm_u,body='ty_arm',name='thumb_yoke_arm')
 cyl(5.6,10.9,Pbr-5.45*v0,v0,body='ty_bridge',name='thumb_yoke_bridge')
 cyl(9,2.2,M0+3.25*v0,v0,body='ty_ear_p',name='thumb_yoke_ear_p')
 cyl(9,2.2,M0-5.45*v0,v0,body='ty_ear_m',name='thumb_yoke_ear_m')
 cyl(6,3.15,At0+1.5*v0,v0,body='ty_anchor',name='thumb_yoke_anchor_boss')
 cyl(5,conn_L,Pbr,conn_u,body='ty_conn',name='thumb_yoke_anchor_conn')
 cyl(5,horn_L,H,horn_u,body='ty_hornarm',name='thumb_yoke_horn_arm')
 cyl(6,2.2,Qh-1.1*v0,v0,body='ty_hornboss',name='thumb_yoke_horn_boss')
 add('solid.combine', target='thumb_cmc_yoke', tools=['ty_arm','ty_bridge','ty_ear_p','ty_ear_m','ty_anchor','ty_conn','ty_hornarm','ty_hornboss'], operation='join', name='thumb_cmc_yoke_join')
 add('solid.move', bodies=['thumb_cmc_yoke'], axis=[float(x) for x in a], angle='thumb_opp_rot', origin=[-44,6,36], name='thumb_cmc_yoke_cmc_place')
 # proximal geometry in construction frame
 add('solid.box', length='6 mm', width='9 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name='thumb_proximal', name='thumb_proximal_tongue')
 add('solid.box', length='12.6 mm', width='14 mm', height='thumb_prox_len - 10 mm', center=['-1.7 mm',0,'(thumb_prox_len + 4 mm)/2'], operation='new', body_name='tp_main', name='thumb_proximal_main')
 add('solid.box', length='9.6 mm', width='14 mm', height='7 mm', center=['-0.2 mm',0,'thumb_prox_len - 3.5 mm'], operation='new', body_name='tp_fork', name='thumb_proximal_forkblock')
 add('solid.combine', target='thumb_proximal', tools=['tp_main','tp_fork'], operation='join', name='thumb_proximal_join')
 add('solid.box', length='6.5 mm', width='16 mm', height='8 mm', center=[0,0,'thumb_prox_len - 2 mm'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_distal_slot')
 add('solid.cylinder', diameter='pin_bore_d', height='8 mm', base=['-4 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_mcp_bore')
 add('solid.cylinder', diameter='pin_bore_d', height='12.5 mm', base=['-6.5 mm',0,'thumb_prox_len'], axis=[1,0,0], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_dip_bore')
 add('solid.box', length='3 mm', width='2 mm', height='thumb_prox_len - 11 mm', center=[0,'-6.5 mm','(thumb_prox_len + 7 mm)/2'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_dorsal_channel')
 add('solid.box', length='16 mm', width='5 mm', height='thumb_prox_len - 24 mm', center=[0,0,'thumb_prox_len/2'], operation='cut', targets=['thumb_proximal'], name='thumb_proximal_side_pocket')
 # distal
 add('solid.box', length='6 mm', width='9 mm', height='12 mm', center=[0,0,'2 mm'], operation='new', body_name='thumb_distal', name='thumb_distal_tongue')
 add('solid.box', length='15 mm', width='12 mm', height='thumb_dist_len - 6 mm', center=[0,0,'(thumb_dist_len + 6 mm)/2'], operation='new', body_name='td_main', name='thumb_distal_main')
 add('solid.box', length='3.65 mm', width='5.5 mm', height='16 mm', center=['2.825 mm','-2.75 mm','-6 mm'], operation='new', body_name='td_lobe', name='thumb_distal_link1_lobe')
 add('solid.combine', target='thumb_distal', tools=['td_main','td_lobe'], operation='join', name='thumb_distal_join')
 add('solid.cylinder', diameter='pin_bore_d', height='11 mm', base=['-4 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_distal'], name='thumb_distal_dip_bore')
 add('solid.cylinder', diameter='pin_bore_d', height='6 mm', base=[0,'thumb_et_y','thumb_et_z'], axis=[1,0,0], operation='cut', targets=['thumb_distal'], name='thumb_distal_link1_bore')
 add('solid.box', length='13 mm', width='3.5 mm', height='16 mm', center=[0,'4.75 mm','thumb_dist_len - 11 mm'], operation='cut', targets=['thumb_distal'], name='thumb_distal_tactile_cradle')
 add('solid.box', length='3 mm', width='2 mm', height='thumb_dist_len - 9 mm', center=[0,'-5.5 mm','(thumb_dist_len + 3 mm)/2'], operation='cut', targets=['thumb_distal'], name='thumb_distal_dorsal_channel')
 add('solid.box', length='12.8 mm', width='4.5 mm', height='15.8 mm', center=[0,'5.25 mm','thumb_dist_len - 11 mm'], operation='new', body_name='thumb_pad', name='thumb_pad_body')
 # link1
 add('sketch.create', plane='YZ', offset='-link_bar_t/2', name='ThumbLink1Profile')
 add('sketch.slot.center_to_center', p0=[0,0], p1=[0,28.0701730403], width='link_bar_w')
 add('sketch.finish')
 add('solid.extrude', distance='link_bar_t', operation='new', body_name='thumb_link1', name='thumb_link1_body')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,0], axis=[1,0,0], operation='cut', targets=['thumb_link1'], name='thumb_link1_bore_A')
 add('solid.cylinder', diameter='pin_bore_d', height='4 mm', base=['-2 mm',0,28.0701730403], axis=[1,0,0], operation='cut', targets=['thumb_link1'], name='thumb_link1_bore_E')
 # moves
 qax=[float(x) for x in axis]; qang=f'{math.degrees(ang):.9f} deg'; aax=[float(x) for x in a]; Cc=[-44,6,36]
 add('solid.move', bodies=['thumb_proximal'], axis=[1,0,0], angle='-thumb_curl_deg', origin=[0,0,0], name='thumb_proximal_flex')
 add('solid.move', bodies=['thumb_proximal'], axis=qax, angle=qang, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name='thumb_proximal_qbase')
 add('solid.move', bodies=['thumb_proximal'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_proximal_cmc')
 add('solid.move', bodies=['thumb_distal'], axis=[1,0,0], angle='-thumb_delta', origin=[0,0,0], name='thumb_distal_flex')
 add('solid.move', bodies=['thumb_distal'], axis=qax, angle=qang, origin=[0,0,0], translate=['thumb_dist_tx','thumb_dist_ty','thumb_dist_tz'], name='thumb_distal_qbase')
 add('solid.move', bodies=['thumb_distal'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_distal_cmc')
 add('solid.move', bodies=['thumb_pad'], axis=[1,0,0], angle='-thumb_delta', origin=[0,0,0], name='thumb_pad_flex')
 add('solid.move', bodies=['thumb_pad'], axis=qax, angle=qang, origin=[0,0,0], translate=['thumb_dist_tx','thumb_dist_ty','thumb_dist_tz'], name='thumb_pad_qbase')
 add('solid.move', bodies=['thumb_pad'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_pad_cmc')
 add('solid.move', bodies=['thumb_link1'], axis=[1,0,0], angle='-thumb_L1_psi', origin=[0,0,0], translate=['thumb_link1_xoff','7 mm','-4 mm'], name='thumb_link1_construct')
 add('solid.move', bodies=['thumb_link1'], axis=qax, angle=qang, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name='thumb_link1_qbase')
 add('solid.move', bodies=['thumb_link1'], axis=aax, angle='thumb_opp_rot', origin=Cc, name='thumb_link1_cmc')
 # pins in construction frame
 add('solid.cylinder', diameter='pin_d', height='10.9 mm', base=['-5.45 mm',0,0], axis=[1,0,0], operation='new', body_name='thumb_pin_mcp', name='thumb_pin_mcp')
 add('solid.cylinder', diameter='pin_d', height='11 mm', base=['-5.5 mm','thumb_Py','thumb_Pz'], axis=[1,0,0], operation='new', body_name='thumb_pin_dip', name='thumb_pin_dip')
 add('solid.cylinder', diameter='pin_d', height='5.6 mm', base=['1.5 mm','7 mm','-4 mm'], axis=[1,0,0], operation='new', body_name='thumb_pin_A', name='thumb_pin_A')
 add('solid.cylinder', diameter='pin_d', height='6.1 mm', base=['1 mm','thumb_E_y','thumb_E_z'], axis=[1,0,0], operation='new', body_name='thumb_pin_E', name='thumb_pin_E')
 add('solid.cylinder', diameter='4.9 mm', height='19 mm', base=[-44,1.411389,29.446784], axis=aax, operation='new', body_name='thumb_pin_cmc', name='thumb_pin_cmc')
 for b in ['thumb_pin_mcp','thumb_pin_dip','thumb_pin_A','thumb_pin_E']:
  add('solid.move', bodies=[b], axis=qax, angle=qang, origin=[0,0,0], translate=['thumb_mcp_open_x','thumb_mcp_open_y','thumb_mcp_open_z'], name=b+'_qbase')
  add('solid.move', bodies=[b], axis=aax, angle='thumb_opp_rot', origin=Cc, name=b+'_cmc')
 add('solid.combine', target='thumb_pin_mcp', tools=['thumb_pin_dip','thumb_pin_A','thumb_pin_E','thumb_pin_cmc'], operation='join', touching='one_body', name='thumb_pins_join')
 add('body.rename', body='thumb_pin_mcp', name='thumb_pins')
 return cmds, dict(axis=axis, angle=math.degrees(ang), Q=Q, d=d, M0=M0, H=H, Pbr=Pbr, At0=At0, Qh=Qh, arm_L=arm_L)

if __name__=='__main__':
 euler=[float(x) for x in sys.argv[1:4]]
 d=[float(x) for x in sys.argv[4:7]]
 cmds,info=make(euler,d)
 out=os.path.join(TMP,'thumb_rebuild.json')
 json.dump({'commands':cmds},open(out,'w'),indent=1)
 print(out,len(cmds),info['axis'],info['angle'])
