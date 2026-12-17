import json, math, os
import numpy as np
def Rx(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
al,be,ga=13.0,-2.0,-36.0
Q=Rz(ga)@Ry(be)@Rx(al)
tr=np.trace(Q); ang=math.acos((tr-1)/2); axis=np.array([Q[2,1]-Q[1,2],Q[0,2]-Q[2,0],Q[1,0]-Q[0,1]])/(2*math.sin(ang))
TMP="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
cmds=[]
def add(name,expr,unit): cmds.append({"command":"parameters.add","params":{"name":name,"expression":expr,"unit":unit}})
vals=[
 ('thumb_prox_len','34 mm','mm'),('thumb_prox_width','16 mm','mm'),('thumb_prox_depth','14 mm','mm'),
 ('thumb_dist_len','26 mm','mm'),('thumb_dist_width','15 mm','mm'),('thumb_dist_depth','12 mm','mm'),
 ('thumb_et_y','-2.89613337 mm','mm'),('thumb_et_z','-11.69572352 mm','mm'),('thumb_link1_len','28.0701730403 mm','mm'),('thumb_link1_xoff','6 mm','mm'),
 ('thumb_base_dx','-10.6 mm','mm'),('thumb_base_dy','-2.6 mm','mm'),('thumb_base_dz','7.6 mm','mm'),
 ('thumb_cmc_x','-44 mm','mm'),('thumb_cmc_y','6 mm','mm'),('thumb_cmc_z','36 mm','mm'),
 ('thumb_cmc_axis_y','sin(44.8 deg)',''),('thumb_cmc_axis_z','cos(44.8 deg)',''),
 ('thumb_q_axis_x',f'{axis[0]:.12f}',''),('thumb_q_axis_y',f'{axis[1]:.12f}',''),('thumb_q_axis_z',f'{axis[2]:.12f}',''),('thumb_q_angle',f'{math.degrees(ang):.12f} deg','deg'),
 ('thumb_pad_tilt','-63 deg','deg'),('thumb_pad_yp','4.3 mm','mm'),('thumb_pad_zp','21.6 mm','mm'),
 ('thumb_rear_x','-24 mm','mm'),('thumb_rear_y','-2 mm','mm'),('thumb_rear_z','20 mm','mm'),
 ('thumb_actuator_barrel_len','18 mm','mm'),('thumb_actuator_barrel_d','11 mm','mm'),('thumb_actuator_rod_d','4.5 mm','mm'),('thumb_actuator_offset','4.5 mm','mm'),
]
for n,e,u in vals: add(n,e,u)
add('thumb_mcp_open_x','thumb_cmc_x + thumb_base_dx','mm'); add('thumb_mcp_open_y','thumb_cmc_y + thumb_base_dy','mm'); add('thumb_mcp_open_z','thumb_cmc_z + thumb_base_dz','mm')
add('thumb_opp_rot','thumb_opp_deg - 15 deg','deg')
add('thumb_Py','thumb_prox_len * sin(thumb_curl_deg)','mm'); add('thumb_Pz','thumb_prox_len * cos(thumb_curl_deg)','mm')
add('thumb_dy','7 mm - thumb_Py','mm'); add('thumb_dz','-4 mm - thumb_Pz','mm'); add('thumb_D','sqrt(thumb_dy^2 + thumb_dz^2)','mm')
add('thumb_r1','sqrt(thumb_et_y^2 + thumb_et_z^2)','mm'); add('thumb_phie','atan2(thumb_et_y, thumb_et_z)','deg')
add('thumb_chic','(thumb_D^2 + thumb_r1^2 - thumb_link1_len^2) / (2 * thumb_D * thumb_r1)',''); add('thumb_chi','acos(thumb_chic)','deg'); add('thumb_thetad','atan2(thumb_dy, thumb_dz)','deg')
add('thumb_delta','thumb_thetad + thumb_chi - thumb_phie','deg'); add('thumb_eta','thumb_delta - thumb_curl_deg','deg')
add('thumb_er_y','thumb_et_y * cos(thumb_delta) + thumb_et_z * sin(thumb_delta)','mm'); add('thumb_er_z','-thumb_et_y * sin(thumb_delta) + thumb_et_z * cos(thumb_delta)','mm')
add('thumb_E_y','thumb_Py + thumb_er_y','mm'); add('thumb_E_z','thumb_Pz + thumb_er_z','mm'); add('thumb_L1_psi','atan2(thumb_E_y - 7 mm, thumb_E_z + 4 mm)','deg')
add('thumb_dist_tx', f'thumb_mcp_open_x + ({Q[0,1]:.12f}) * thumb_Py + ({Q[0,2]:.12f}) * thumb_Pz','mm')
add('thumb_dist_ty', f'thumb_mcp_open_y + ({Q[1,1]:.12f}) * thumb_Py + ({Q[1,2]:.12f}) * thumb_Pz','mm')
add('thumb_dist_tz', f'thumb_mcp_open_z + ({Q[2,1]:.12f}) * thumb_Py + ({Q[2,2]:.12f}) * thumb_Pz','mm')
# horn point on yoke at open P5, and rotated horn coords via Rodrigues about a
beta=44.8; a=np.array([0.,math.sin(math.radians(beta)),math.cos(math.radians(beta))]); C=np.array([-44.,6.,36.])
p=np.array([0.,math.cos(math.radians(beta)),-math.sin(math.radians(beta))])
P5=C+6.25*a+4.4*np.array([1.,0,0])-4.08*p
v5=P5-C
# Rodrigues for v5 about a with variable theta=thumb_opp_rot; a has ay,az, vx=v5[0],vy=v5[1],vz=v5[2]
ay,az=a[1],a[2]; vx,vy,vz=v5
A=ay*vz-az*vy; B=az*vx; dot=ay*vy+az*vz
add('thumb_horn_x', f'thumb_cmc_x + ({vx:.12f}) * cos(thumb_opp_rot) + ({A:.12f}) * sin(thumb_opp_rot)','mm')
add('thumb_horn_y', f'thumb_cmc_y + ({vy:.12f}) * cos(thumb_opp_rot) + ({B:.12f}) * sin(thumb_opp_rot) + ({ay*dot:.12f}) * (1 - cos(thumb_opp_rot))','mm')
add('thumb_horn_z', f'thumb_cmc_z + ({vz:.12f}) * cos(thumb_opp_rot) + ({-ay*vx:.12f}) * sin(thumb_opp_rot) + ({az*dot:.12f}) * (1 - cos(thumb_opp_rot))','mm')
# actuator_5 geometry toward horn
add('thumb_act_dx','thumb_horn_x - thumb_rear_x','mm'); add('thumb_act_dy','thumb_horn_y - thumb_rear_y','mm'); add('thumb_act_dz','thumb_horn_z - thumb_rear_z','mm')
add('thumb_act_len','sqrt(thumb_act_dx^2 + thumb_act_dy^2 + thumb_act_dz^2)','mm')
add('thumb_act_ux','thumb_act_dx / thumb_act_len',''); add('thumb_act_uy','thumb_act_dy / thumb_act_len',''); add('thumb_act_uz','thumb_act_dz / thumb_act_len','')
add('thumb_act_rod_len','thumb_act_len - thumb_actuator_barrel_len - thumb_actuator_offset','mm')
add('thumb_act_barrel_end_x','thumb_rear_x + thumb_act_ux * (thumb_actuator_barrel_len + thumb_actuator_offset)','mm')
add('thumb_act_barrel_end_y','thumb_rear_y + thumb_act_uy * (thumb_actuator_barrel_len + thumb_actuator_offset)','mm')
add('thumb_act_barrel_end_z','thumb_rear_z + thumb_act_uz * (thumb_actuator_barrel_len + thumb_actuator_offset)','mm')
out=os.path.join(TMP,'v2_thumb_params.json'); json.dump({'commands':cmds},open(out,'w'),indent=1)
print(len(cmds),out,'axis',axis,'angle',math.degrees(ang),'P5',P5)
