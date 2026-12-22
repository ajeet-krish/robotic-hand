#!/usr/bin/env python3
"""Generate the Rev D finger geometry upgrade batch.

Adds rounded concentric condyles at MCP, PIP, and DIP, 47 deg PIP palmar
relief bevels (6.2 mm setback; pinky scaled 0.78x), 40 deg DIP palmar relief
bevels (5.0 mm setback), trimmed distal link2 lobes inside the clevis slot,
distally shifted and trimmed tactile pads with 1.5 mm proximal bevel, and
suppresses the old dynamic finger self-clearance cuts.
"""

import argparse
import json
import math
import os

cmds = []
uid = 0
def add(cmd,**p): cmds.append({'command':cmd,'params':p})
def uname(prefix):
    global uid; uid+=1; return f'RevD_{prefix}_{uid}'
SCALE={'index':0.94,'middle':1.0,'ring':0.95,'pinky':0.78}
SIGN={'index':-1,'middle':-1,'ring':1,'pinky':1}
LINK1={
'index':((-2.457305,-6.75139),39.601837),
'middle':((-2.45982,-6.7583),42.149889),
'ring':((-2.457746,-6.752601),40.025697),
'pinky':((-2.448746,-6.727875),32.876755),
}
ED_BASE=(-3.079,-4.927)
def rot_world(y,z,ang):
    a=math.radians(ang); return y*math.cos(a)+z*math.sin(a), -y*math.sin(a)+z*math.cos(a)
for fn in ['index','middle','ring','pinky']:
    s=SCALE[fn]; sgn=SIGN[fn]
    Lp=44*s; Lm=28*s; Ld=24*s; mz={'index':92.0,'middle':96.0,'ring':93.0,'pinky':86.0}[fn]
    x={'index':-29.25,'middle':-9.75,'ring':9.75,'pinky':29.25}[fn]
    em,L1=LINK1[fn]; edy,edz=ED_BASE[0]*s, ED_BASE[1]*s
    R=6.0*s; w=0.45*R
    TR={'proximal': dict(angle=f'-{fn}_curl_deg', trans=[f'{fn}_x','0 mm',f'{fn}_mcp_z']),
        'middle': dict(angle=f'-{fn}_gamma', trans=[f'{fn}_x',f'{fn}_PIP_y',f'{fn}_PIP_z']),
        'distal': dict(angle=f'-{fn}_delta', trans=[f'{fn}_x',f'{fn}_DIP_y',f'{fn}_DIP_z'])}
    def place_cut(target, ph, tool, tag):
        add('solid.move', name=uname(tag+'_place'), bodies=[tool], origin=[0,0,0], axis=[1,0,0], angle=TR[ph]['angle'], translate=TR[ph]['trans'])
        add('solid.combine', name=uname(tag+'_cut'), target=target, tools=[tool], operation='cut', keep_tools=False)
    def knuckle(target, ph, tag, hinge_z, trim_z0, trim_z1, neck_z0, neck_z1, ears=()):
        nm=uname(f'{fn}_{tag}'); tool=nm+'_tool'
        zc=(trim_z0+trim_z1)/2; dz=trim_z1-trim_z0; dx=30.0; dy=40.0
        add('solid.box', name=nm+'_trimbox', body_name=tool, length=f'{dx} mm', width=f'{dy} mm', height=f'{dz:.6f} mm', center=[0,0,f'{zc:.6f} mm'], operation='new')
        keeps=[]; idx=0
        def keep(create):
            nonlocal idx
            b=nm+f'_k{idx}'; idx+=1; keeps.append(b); create(b)
        keep(lambda b: add('solid.cylinder', name=b+'_f', body_name=b, radius=f'{R:.6f} mm', height=f'{dx+4} mm', base=[f'{-dx/2-2} mm',0,f'{hinge_z:.6f} mm'], axis=[1,0,0], operation='new'))
        keep(lambda b: add('solid.box', name=b+'_f', body_name=b, length=f'{dx+4} mm', width=f'{2*w:.6f} mm', height=f'{neck_z1-neck_z0:.6f} mm', center=[0,0,f'{(neck_z0+neck_z1)/2:.6f} mm'], operation='new'))
        for ey,ez,er in ears:
            keep(lambda b,ey=ey,ez=ez,er=er: add('solid.cylinder', name=b+'_f', body_name=b, radius=f'{er:.6f} mm', height=f'{dx+4} mm', base=[f'{-dx/2-2} mm',f'{ey:.6f} mm',f'{ez:.6f} mm'], axis=[1,0,0], operation='new'))
        add('solid.combine', name=uname(f'{fn}_{tag}_joinkeep'), target=keeps[0], tools=keeps[1:], operation='join', keep_tools=False)
        add('solid.combine', name=uname(f'{fn}_{tag}_sub'), target=tool, tools=[keeps[0]], operation='cut', keep_tools=False)
        place_cut(target, ph, tool, f'{fn}_{tag}')
    def bevel(target, ph, tag, poly_yz, xspan=30.0):
        nm=uname(f'{fn}_{tag}'); tool=nm
        add('sketch.create', plane='YZ', offset=f'{-xspan/2} mm', name=nm+'_sk')
        add('sketch.line', sketch=nm+'_sk', points=[[f'{y:.6f} mm',f'{z:.6f} mm'] for y,z in poly_yz], closed=True)
        add('sketch.finish')
        add('solid.extrude', name=nm+'_body', sketch=nm+'_sk', distance=f'{xspan} mm', operation='new', body_name=tool)
        place_cut(target, ph, tool, f'{fn}_{tag}')
    # knuckles
    knuckle(f'{fn}_proximal','proximal','mcp',0.0,-8.0,5.0,0.0,5.0)
    knuckle(f'{fn}_proximal','proximal','pip',Lp,Lp-6.0,Lp+8.0,Lp-6.0,Lp)
    knuckle(f'{fn}_middle','middle','pip',0.0,-14.0,7.0,0.0,7.0, ears=[(em[1],em[0],3.4)])
    knuckle(f'{fn}_middle','middle','dip',Lm,Lm-6.0,Lm+8.0,Lm-6.0,Lm)
    knuckle(f'{fn}_distal','distal','dip',0.0,-10.0,1.5,0.0,1.5, ears=[(edz,edy,3.0)])
    # DIP bevels 50 deg from axis, setback 4.5
    slope=math.tan(math.radians(50)); S=5.0
    y0m=5.75-S*slope
    poly=[(y0m+slope*(-2.0), Lm+2.0), (y0m+slope*S, Lm-S), (20.0, Lm-S), (20.0, Lm+2.0)]
    bevel(f'{fn}_middle','middle','dip_mid_bevel',poly)
    y0d=5.5-S*slope
    poly=[(y0d, 0.0), (y0d+slope*S, S), (20.0, S), (20.0, 0.0)]
    bevel(f'{fn}_distal','distal','dip_dist_bevel',poly)
    # PIP bevels 47 deg from axis; setback 6.2 (pinky 0.78*)
    sp=math.tan(math.radians(47)); Sp=6.2*(0.78 if fn=='pinky' else 1.0)
    y0=-0.15
    poly=[(y0+sp*(-3.0), Lp+3.0), (y0+sp*Sp, Lp-Sp), (20.0, Lp-Sp), (20.0, Lp+3.0)]
    bevel(f'{fn}_proximal','proximal','pip_prox_bevel',poly)
    poly=[(y0, 0.0), (y0+sp*4.5, 4.5), (20.0, 4.5), (20.0, 0.0)]
    bevel(f'{fn}_middle','middle','pip_mid_bevel',poly)
    z0=7.0; z1=9.0; yb0=3.35; yb1=5.75
    poly=[(yb0,z0),(yb1,z1),(20.0,z1),(20.0,z0)]
    bevel(f'{fn}_middle','middle','pip_mid_main_bevel',poly)
    # distal link2 lobe trim to slot width
    lobe_tool=uname(f'{fn}_lobe_trim_tool')
    cx=(-sgn)*(3.1+5.0)
    add('solid.box', name=lobe_tool+'_f', body_name=lobe_tool, length='10 mm', width='12 mm', height='13.4 mm', center=[f'{cx:.6f} mm','-2 mm','-5.3 mm'], operation='new')
    place_cut(f'{fn}_distal', 'distal', lobe_tool, f'{fn}_lobe_trim')
    # pads: shift distally and trim length proportional
    Hpad=12.2*(s/0.94)
    pad_center_z_off = 3.1 + Hpad/2.0
    pock_center_z_off = 3.0 + (Hpad+0.2)/2.0
    add('timeline.edit', feature=f'{fn}_pad_body', set={'height': f'{Hpad:.6f} mm', 'corner': [0, '4.75 mm', f'{fn}_Ld - {pad_center_z_off:.6f} mm']})
    add('timeline.edit', feature=f'{fn}_distal_tactile_cradle', set={'height': f'{Hpad+0.2:.6f} mm', 'corner': [0, '4.25 mm', f'{fn}_Ld - {pock_center_z_off:.6f} mm']})
    # pad top proximal edge fillet, pick at default pose 1 (curl 5: gamma 10, delta 15)
    curl=5.0; gam=10.0; delta=15.0
    PIPy=Lp*math.sin(math.radians(curl)); PIPz=mz+Lp*math.cos(math.radians(curl))
    DIPy=PIPy+Lm*math.sin(math.radians(gam)); DIPz=PIPz+Lm*math.cos(math.radians(gam))
    z_start=Ld-3.1-Hpad
    yl=7.0
    wy=yl*math.cos(math.radians(delta))+z_start*math.sin(math.radians(delta))
    wz=-yl*math.sin(math.radians(delta))+z_start*math.cos(math.radians(delta))
    edge=[x, DIPy+wy, DIPz+wz]
    add('solid.fillet', name=uname(f'{fn}_pad_bevel_fillet'), body=f'{fn}_pad', edges=[edge], radius='1.5 mm')
    # suppress dynamic self clearance cuts
    add('timeline.suppress', features=[f'{fn}_prox_mid_clear',f'{fn}_dist_mid_clear',f'{fn}_pad_mid_clearance'], suppressed=True)

# Keep the link1 clearance cut from severing the widened 7.0 mm fork cheek (0.05 mm offset leaves a 0.20 mm web).
for _fn in ['index', 'middle', 'ring', 'pinky']:
    add('timeline.edit', feature=f'{_fn}_prox_link1_clear', set={'offset': '0.05 mm'})
# Match the pinky link2 E clearance cylinder to the 0.10 mm clearance used on index and ring (no split fragment at DIP).
add('timeline.edit', feature='pinky_mid_link2E_clear', set={'radius': '(pin_bore_d + 0.2 mm) / 2'})
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_finger_commands.json")
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
