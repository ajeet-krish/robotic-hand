import json, math, os
import numpy as np
def Rx(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
al,be,ga=7.3,20.2,-46.6
Q=Rz(ga)@Ry(be)@Rx(al)
tr=np.trace(Q); ang=math.acos((tr-1)/2); axis=np.array([Q[2,1]-Q[1,2],Q[0,2]-Q[2,0],Q[1,0]-Q[0,1]])/(2*math.sin(ang))
TMP="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
cmds=[]
def add(name, expr, unit):
 cmds.append({"command":"parameters.add","params":{"name":name,"expression":expr,"unit":unit}})
# dimensions and constants
vals=[
 ('thumb_prox_len','34 mm','mm'),('thumb_prox_width','16 mm','mm'),('thumb_prox_depth','14 mm','mm'),
 ('thumb_dist_len','26 mm','mm'),('thumb_dist_width','15 mm','mm'),('thumb_dist_depth','12 mm','mm'),
 ('thumb_et_y','-2.89613337 mm','mm'),('thumb_et_z','-11.69572352 mm','mm'),('thumb_link1_len','28.0701730403 mm','mm'),
 ('thumb_link1_xoff','6 mm','mm'),
 ('thumb_base_dx','-13.95 mm','mm'),('thumb_base_dy','13.53 mm','mm'),('thumb_base_dz','10.36 mm','mm'),
 ('thumb_cmc_x','-44 mm','mm'),('thumb_cmc_y','6 mm','mm'),('thumb_cmc_z','36 mm','mm'),
 ('thumb_cmc_axis_y','sin(35 deg)',''),('thumb_cmc_axis_z','cos(35 deg)',''),
 ('thumb_q_axis_x',f'{axis[0]:.12f}',''),('thumb_q_axis_y',f'{axis[1]:.12f}',''),('thumb_q_axis_z',f'{axis[2]:.12f}',''),
 ('thumb_q_angle',f'{math.degrees(ang):.12f} deg','deg'),
]
for n,e,u in vals: add(n,e,u)
# base open MCP location C + d
add('thumb_mcp_open_x','thumb_cmc_x + thumb_base_dx','mm')
add('thumb_mcp_open_y','thumb_cmc_y + thumb_base_dy','mm')
add('thumb_mcp_open_z','thumb_cmc_z + thumb_base_dz','mm')
# CMC rotation from open
add('thumb_opp_rot','thumb_opp_deg - 15 deg','deg')
# thumb 4bar kinematics in construction frame
add('thumb_Py','thumb_prox_len * sin(thumb_curl_deg)','mm')
add('thumb_Pz','thumb_prox_len * cos(thumb_curl_deg)','mm')
add('thumb_dy','7 mm - thumb_Py','mm')
add('thumb_dz','-4 mm - thumb_Pz','mm')
add('thumb_D','sqrt(thumb_dy^2 + thumb_dz^2)','mm')
add('thumb_r1','sqrt(thumb_et_y^2 + thumb_et_z^2)','mm')
add('thumb_phie','atan2(thumb_et_y, thumb_et_z)','deg')
add('thumb_chic','(thumb_D^2 + thumb_r1^2 - thumb_link1_len^2) / (2 * thumb_D * thumb_r1)','')
add('thumb_chi','acos(thumb_chic)','deg')
add('thumb_thetad','atan2(thumb_dy, thumb_dz)','deg')
add('thumb_delta','thumb_thetad + thumb_chi - thumb_phie','deg')
add('thumb_eta','thumb_delta - thumb_curl_deg','deg')
add('thumb_er_y','thumb_et_y * cos(thumb_delta) + thumb_et_z * sin(thumb_delta)','mm')
add('thumb_er_z','-thumb_et_y * sin(thumb_delta) + thumb_et_z * cos(thumb_delta)','mm')
add('thumb_E_y','thumb_Py + thumb_er_y','mm')
add('thumb_E_z','thumb_Pz + thumb_er_z','mm')
add('thumb_L1_psi','atan2(thumb_E_y - 7 mm, thumb_E_z + 4 mm)','deg')
# Q0 columns for distal translation
# Q[:,1] * Py + Q[:,2] * Pz + C+d
add('thumb_dist_tx', f'thumb_mcp_open_x + ({Q[0,1]:.12f}) * thumb_Py + ({Q[0,2]:.12f}) * thumb_Pz','mm')
add('thumb_dist_ty', f'thumb_mcp_open_y + ({Q[1,1]:.12f}) * thumb_Py + ({Q[1,2]:.12f}) * thumb_Pz','mm')
add('thumb_dist_tz', f'thumb_mcp_open_z + ({Q[2,1]:.12f}) * thumb_Py + ({Q[2,2]:.12f}) * thumb_Pz','mm')
# useful constants for yoke construction in world at open
add('thumb_v0_x',f'{Q[0,0]:.12f}',''),add('thumb_v0_y',f'{Q[1,0]:.12f}',''),add('thumb_v0_z',f'{Q[2,0]:.12f}','')
add('thumb_u0_x',f'{Q[0,2]:.12f}',''),add('thumb_u0_y',f'{Q[1,2]:.12f}',''),add('thumb_u0_z',f'{Q[2,2]:.12f}','')
add('thumb_w0_x',f'{Q[0,1]:.12f}',''),add('thumb_w0_y',f'{Q[1,1]:.12f}',''),add('thumb_w0_z',f'{Q[2,1]:.12f}','')
out=os.path.join(TMP,'thumb_params.json')
json.dump({'commands':cmds},open(out,'w'),indent=1)
print(len(cmds),out,'axis',axis,'angle',math.degrees(ang),'Q=',Q)
