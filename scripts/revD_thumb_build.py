#!/usr/bin/env python3
"""Generate the Rev D thumb CMC opposition remap and thumb joint upgrade batch.

Remaps thumb_opp_deg so that opposition increases through 95 to 105 deg
(80 deg open pose unchanged), rounds the thumb IP condyle to R6.0 with an
R5.5 distal tongue, clears the wide distal main beyond the IP fork, re-cuts
the IP bore, and adds the 1.5 mm top proximal bevel to the thumb pad.
"""

import argparse
import json
import math
import os

cmds = []


def add(cmd, **p):
    cmds.append({"command": cmd, "params": p})


def move_tool(body, chain):
    for i, (axis, angle, origin, trans) in enumerate(chain):
        add("solid.move", name=f"RevD_{body}_mv{i}", bodies=[body], origin=origin, axis=axis, angle=angle, translate=trans)


# Opposition remap: open pose at 80 deg is unchanged, higher angles oppose further.
add("parameters.add", name="thumb_opp_map", expression="thumb_opp_offset - 80 deg + 1.75 * (thumb_opp_deg - 80 deg)", unit="deg", comment="Rev D opposition angle: 80 deg open unchanged, 95 to 105 deg wraps across the fist")
_opp_features = [
    "CmcYokeOppose", "ThumbPinMCPOppose", "ThumbV4ProxOppose",
    "ThumbV4DistOppose", "ThumbV4PadOppose", "ThumbV4Link1Oppose",
    "ThumbV4PinIPOppose", "ThumbV4PinAnchorOppose", "ThumbV4PinEarOppose",
]
for _name in _opp_features:
    add("timeline.edit", feature=_name, set={"angle": "thumb_opp_map"})

PROX_CHAIN=[
 ([1,0,0],'thumb_hinge_offset - thumb_curl_deg',[0,0,0],[0,0,'thumb_qz']),
 ([1,0,0],'-90 deg',[0,0,0],[-44,14,27.029711272137785]),
 ([0,1,0],'thumb_opp_map',[-44,14,27.029711272137785],[0,0,0]),
]
DIST_CHAIN=[
 ([1,0,0],'thumb_hinge_offset - thumb_v4_theta',[0,0,0],[0,'thumb_dip_y','thumb_dip_z + thumb_qz']),
 ([1,0,0],'-90 deg',[0,0,0],[-44,14,27.029711272137785]),
 ([0,1,0],'thumb_opp_map',[-44,14,27.029711272137785],[0,0,0]),
]
PAD_CHAIN=[
 ([0,0,1],'thumb_v4_pad_cant',[0,0,0],[0,0,0]),
 ([1,0,0],'thumb_hinge_offset - thumb_v4_theta',[0,0,0],[0,'thumb_dip_y','thumb_dip_z + thumb_qz']),
 ([1,0,0],'-90 deg',[0,0,0],[-44,14,27.029711272137785]),
 ([0,1,0],'thumb_opp_map',[-44,14,27.029711272137785],[0,0,0]),
]
# 1. Proximal fork condyle radius 6.0 cheeks (two side lobes X -7.5..-3.75 and 3.75..7.5)
for i,(x0,tag) in enumerate([(-7.5,'l'),(3.75,'r')]):
    b=f'RevD_thumb_ip_boss_{tag}'
    add('solid.cylinder', name=b+'_make', body_name=b, radius='6.0 mm', height='3.75 mm', base=[f'{x0} mm',0,'34 mm'], axis=[1,0,0], operation='new')
    move_tool(b, PROX_CHAIN)
    add('solid.combine', name=f'RevD_thumb_ip_boss_{tag}_join', target='thumb_proximal', tools=[b], operation='join', keep_tools=False)

# 1b. Re-cut thumb proximal IP pin bore through new condyle bosses
btool='RevD_thumb_ip_bore_tool'
add('solid.cylinder', name=btool+'_make', body_name=btool, radius='(pin_bore_d) / 2', height='16 mm', base=['-8 mm',0,'34 mm'], axis=[1,0,0], operation='new')
move_tool(btool, PROX_CHAIN)
add('solid.combine', name='RevD_thumb_ip_bore_cut', target='thumb_proximal', tools=[btool], operation='cut', keep_tools=False)

# 2. Distal IP tongue trim to R5.5 with neck
tool='RevD_thumb_dist_ip_tool'
add('solid.box', name=tool+'_trimbox', body_name=tool, length='30 mm', width='30 mm', height='11 mm', center=[0,0,'-0.5 mm'], operation='new')
R=5.5; w=3.0
keeps=[]
b=tool+'_k0'
add('solid.cylinder', name=b+'_f', body_name=b, radius=f'{R} mm', height='34 mm', base=['-17 mm',0,0], axis=[1,0,0], operation='new'); keeps.append(b)
b=tool+'_k1'
add('solid.box', name=b+'_f', body_name=b, length='34 mm', width=f'{2*w} mm', height='5 mm', center=[0,0,'2.5 mm'], operation='new'); keeps.append(b)
add('solid.combine', name=tool+'_joinkeep', target=keeps[0], tools=keeps[1:], operation='join', keep_tools=False)
add('solid.combine', name=tool+'_sub', target=tool, tools=[keeps[0]], operation='cut', keep_tools=False)
move_tool(tool, DIST_CHAIN)
add('solid.combine', name='RevD_thumb_dist_ip_cut', target='thumb_distal', tools=[tool], operation='cut', keep_tools=False)

# 2b. Delay wide distal main start beyond fork radius: narrow X outside tongue for z 4.5..6.7
for side,tag in ((1,'p'),(-1,'n')):
    b=tool+f'_side_{tag}'
    cx=side*(3.55+5.0)
    add('solid.box', name=b+'_f', body_name=b, length='10 mm', width='40 mm', height='2.2 mm', center=[f'{cx:.4f} mm',0,'5.6 mm'], operation='new')
    move_tool(b, DIST_CHAIN)
    add('solid.combine', name=f'RevD_thumb_dist_main_trim_{tag}', target='thumb_distal', tools=[b], operation='cut', keep_tools=False)

# 3. Thumb pad fillet on top proximal edge; compute world pick at default pose
p={
 'curl':math.radians(5.0),'opp':math.radians(80.0),
 'hinge':1.5782314678386054,'oppoff':1.438669984068318,
 'theta':0.15271630954950383,
 'dip_y':-33.89171584827463,'dip_z':2.711382831658161,'qz':25.752425323211,
 'cant':0.0,
}
def Rx(v,a):
 c,s=math.cos(a),math.sin(a); return [v[0], v[1]*c-v[2]*s, v[1]*s+v[2]*c]
def Ry(v,a):
 c,s=math.cos(a),math.sin(a); return [v[0]*c+v[2]*s, v[1], -v[0]*s+v[2]*c]
def Rz(v,a):
 c,s=math.cos(a),math.sin(a); return [v[0]*c-v[1]*s, v[0]*s+v[1]*c, v[2]]
def addv(a,b): return [a[i]+b[i] for i in range(3)]
v=[0.225,7.55,9.9]
v=Rz(v,p['cant'])
v=Rx(v,p['hinge']-p['theta']); v=addv(v,[0,p['dip_y'],p['dip_z']+p['qz']])
v=Rx(v,math.radians(-90)); v=addv(v,[-44,14,27.029711272137785])
o=[-44,14,27.029711272137785]; v2=[v[0]-o[0],v[1]-o[1],v[2]-o[2]]; v2=Ry(v2,p['oppoff']-p['opp']); v=addv(v2,o)
add('solid.fillet', name='RevD_thumb_pad_prox_bevel', body='thumb_pad', edges=[v], radius='1.5 mm')
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_thumb_commands.json")
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
