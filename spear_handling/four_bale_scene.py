#!/usr/bin/env python3
"""Generate and preview the reference-image four-bale layout (not an autonomous mission)."""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

from generate import ROOT, generate
from geometry import bale_attitude, rotate
from validate import Telemetry

DEFAULT_LAYOUT = Path(__file__).with_name('four_bale_layout.json')


def material_config():
    cfg = json.loads(Path(__file__).with_name('config.json').read_text())
    cfg['friction'].update(bale_ground=.25, bale_spear=.10, bale_bale=.20)
    cfg['interaction']['cutting_force'] = 165.
    cfg['test']['insertion_fraction'] = .60/cfg['bale']['width']
    return cfg


def validate_layout(layout, cfg):
    bales = layout['bales']
    if len(bales) != 4 or {b['name'] for b in bales} != {f'bale_{i}' for i in range(1,5)}:
        raise ValueError('Exactly four uniquely named bales (bale_1..bale_4) required')
    for b in bales:
        if len(b['position']) != 2 or not all(math.isfinite(x) for x in [*b['position'],b['yaw']]):
            raise ValueError('Invalid bale pose')
        # Fixed scene uses +Y ingress through the long face, not the narrow end.
        if abs(math.atan2(math.sin(b['yaw']-math.pi/2),math.cos(b['yaw']-math.pi/2))) > 1e-6:
            raise ValueError('Bales must face +Y for the reference long-side approach')
    if sorted(n for pair in layout['planned_pairs'] for n in pair) != sorted(b['name'] for b in bales):
        raise ValueError('Each bale must appear in exactly one planned pair')
    width,height = layout['field_size']
    if min(width,height) <= 0 or not all(math.isfinite(v) for v in [width,height,*layout['tractor']]):
        raise ValueError('Invalid field or tractor pose')
    for b in bales:
        x,y=b['position']
        if abs(x)+cfg['bale']['length']/2 >= width/2 or abs(y)+cfg['bale']['width']/2 >= height/2:
            raise ValueError('Bale outside field')
    for i,a in enumerate(bales):
        for b in bales[i+1:]:
            if abs(a['position'][0]-b['position'][0]) < cfg['bale']['length'] and abs(a['position'][1]-b['position'][1]) < cfg['bale']['width']:
                raise ValueError('Bales overlap')


def marker(world, name, x, y, sx, sy, color, z=.004):
    # Visual only: never a platform that supports or restrains the bales.
    world.append(ET.fromstring(f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>'
        f'<link name="marker"><visual name="paint"><geometry><box><size>{sx} {sy} .003</size></box></geometry>'
        f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual></link></model>'))


def generate_scene(cfg, layout, output, sensors=True):
    validate_layout(layout,cfg)
    generate(cfg,output,sensors=sensors)
    tree=ET.parse(output)
    world=tree.getroot().find('world')
    template=copy.deepcopy(world.find("model[@name='bale_1']"))
    for model in list(world.findall('model')):
        if model.get('name','').startswith('bale_'):
            world.remove(model)
    for item in layout['bales']:
        model=copy.deepcopy(template)
        model.set('name',item['name'])
        x,y=item['position']
        model.find('pose').text=f"{x} {y} {cfg['bale']['height']/2+.002} 0 0 {item['yaw']}"
        world.append(model)
    tractor=world.find("model[@name='simple_tractor']")
    values=list(map(float,tractor.findtext('pose','0 0 0 0 0 0').split()))
    values[0],values[1],values[5]=layout['tractor']
    pose=tractor.find('pose')
    if pose is None:
        pose=ET.SubElement(tractor,'pose')
    pose.text=' '.join(map(str,values))
    for node in world.findall("model[@name='ground']/link/collision/geometry/box/size")+world.findall("model[@name='ground']/link/visual/geometry/box/size"):
        thickness = node.text.split()[2]
        node.text=' '.join(map(str,[*layout['field_size'],thickness]))
    area=layout['target_area']
    marker(world,'target_area',*area['center'],*area['size'],'0.55 0.6 0.85 1')
    for i,(x,y) in enumerate(area['slots'],1):
        marker(world,f'target_slot_{i}',x,y,cfg['bale']['length'],cfg['bale']['width'],'0.30 0.45 0.75 1',.008)
    ET.indent(tree)
    tree.write(output,encoding='unicode')


def plot_layout(cfg,layout,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(figsize=(11,9),layout='constrained')
    for b in layout['bales']:
        x,y=b['position']; length=cfg['bale']['length']; depth=cfg['bale']['width']
        ax.add_patch(Rectangle((x-length/2,y-depth/2),length,depth,facecolor='#eac56b',edgecolor='#8a682b'))
        ax.text(x,y,b['label'],ha='center',va='center',weight='bold')
        ax.annotate('',xy=(x,y-depth/2-.1),xytext=(x,y-3),arrowprops=dict(arrowstyle='->',color='#977029'))
    x,y,yaw=layout['tractor']
    ax.add_patch(Rectangle((x-1.1,y-2),2.2,4,facecolor='#2a7753'))
    ax.annotate('',xy=(x,y+4),xytext=(x,y+2),arrowprops=dict(arrowstyle='->',color='#245940'))
    ax.text(x,y-3,'Tractor start',ha='center')
    area=layout['target_area']; x,y=area['center']; sx,sy=area['size']
    ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor='#e6ebff',edgecolor='#657ac0',ls='--'))
    for i,(x,y) in enumerate(area['slots'],1):
        length,depth=cfg['bale']['length'],cfg['bale']['width']
        ax.add_patch(Rectangle((x-length/2,y-depth/2),length,depth,facecolor='#a7b8e7',edgecolor='#657ac0'))
        ax.text(x,y,f'Pair {i}',ha='center',va='center',fontsize=8)
    ax.set(xlim=(-20,27),ylim=(-21,18),xlabel='World X (m), right in reference',ylabel='World Y (m), up in reference',title='Four-bale layout: long-face approaches from below\nSchematic reference scaled to leave turning space')
    ax.set_aspect('equal'); ax.grid(alpha=.2)
    fig.savefig(output,dpi=150); plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--layout',type=Path,default=DEFAULT_LAYOUT)
    parser.add_argument('--generate-only',action='store_true')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--sensor-rig',choices=['original','candidates'],default='original',help='Optional candidate RGB-D views; does not enable autonomous perception')
    parser.add_argument('--duration',type=float,default=0.,help='Simulation seconds before automatic exit; 0 retains GUI')
    args=parser.parse_args()
    if not math.isfinite(args.duration) or args.duration<0:
        parser.error('duration must be finite and nonnegative')
    cfg=material_config(); layout=json.loads(args.layout.read_text())
    validate_layout(layout,cfg)
    run=ROOT/'runs'/('four_bale_scene_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    run.mkdir(parents=True)
    generate_scene(cfg,layout,run/'world.sdf',sensors=not args.headless or args.sensor_rig=='candidates')
    if args.sensor_rig=='candidates':
        from sensor_rig import install_rig
        cameras=install_rig(run/'world.sdf',run/'cameras.json')
    (run/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    (run/'layout.json').write_text(json.dumps(layout,indent=2)+'\n')
    plot_layout(cfg,layout,run/'top_view.png')
    gui=(ROOT/'worlds/autonomy_gui.config').read_text().replace('6 -14 15 0 0.78 1.57','4 0 55 0 1.57079632679 1.57079632679').replace('Autonomous bale approach','Four staggered bales - scene preview')
    if args.sensor_rig=='candidates':
        from sensor_rig import add_image_panels
        gui=add_image_panels(gui,cameras)
    (run/'gui.config').write_text(gui)
    sources=[Path(__file__),DEFAULT_LAYOUT,Path(__file__).with_name('generate.py'),ROOT/'worlds/simple_tractor.sdf']
    if args.sensor_rig=='candidates': sources.append(Path(__file__).with_name('sensor_rig.py'))
    (run/'source_sha256.json').write_text(json.dumps({str(p.resolve().relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},indent=2))
    reference=Path('/mnt/c/Users/Howard/Downloads/bale_distribution_top_view.png')
    if reference.is_file(): shutil.copyfile(reference,run/'reference.png')
    print('SCENE: '+str(run),flush=True)
    if args.generate_only: return 0
    partition='four_bale_'+uuid.uuid4().hex
    os.environ['GZ_PARTITION']=partition
    (run/'partition.txt').write_text(partition+'\n')
    print('Manual control in another terminal:\nGZ_PARTITION='+partition+' '+str(ROOT/'.venv/bin/python')+' '+str(ROOT/'scripts/teleop_loader.py')+' --spear',flush=True)
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    node=Node(); telemetry=Telemetry()
    node.subscribe(Pose_V,'/spear/world_poses',telemetry.pose)
    cmd=['gz','sim','-v','3','-r','--physics-engine','gz-physics-dartsim-plugin',str(run/'world.sdf')]
    if args.headless:
        cmd.insert(2,'-s')
        if args.sensor_rig=='candidates': cmd.insert(2,'--headless-rendering')
    else: cmd[2:2]=['--gui-config',str(run/'gui.config')]
    report=dict(scene_loaded=False,layout_verified=False,autonomous_mission_executed=False,partition=partition,run=str(run))
    server=None
    try:
        with (run/'server.log').open('w') as log:
            server=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+60
        duration=args.duration or (5. if args.headless else 0.)
        while True:
            _,poses,stamp,received=telemetry.snapshot()
            if server.poll() is not None:
                if not report['scene_loaded']: raise RuntimeError('Gazebo exited before telemetry arrived')
                break
            if not report['scene_loaded'] and time.monotonic()>deadline: raise RuntimeError('Scene startup timed out')
            if stamp is not None and all(b['name'] in poses for b in layout['bales']) and stamp>=2 and not report['scene_loaded']:
                report['scene_loaded']=True
                checks={}
                for b in layout['bales']:
                    pose=poses[b['name']]; attitude=bale_attitude(cfg,pose); axis=rotate(pose[3:],[1,0,0])
                    checks[b['name']]=dict(position_error_m=math.hypot(pose[0]-b['position'][0],pose[1]-b['position'][1]),
                        bottom_height_m=attitude['bottom_height_m'],tilt_deg=attitude['tilt_deg'],long_face_normal_world=axis)
                report['bales']=checks
                report['layout_verified']=all(v['position_error_m']<.02 and abs(v['bottom_height_m'])<.01 and v['tilt_deg']<1 and v['long_face_normal_world'][1]>.999 for v in checks.values())
                report['initial_poses']=poses
                tractor=poses['simple_tractor']
                report['tractor_start_error_m']=math.hypot(tractor[0]-layout['tractor'][0],tractor[1]-layout['tractor'][1])
                report['layout_verified'] = report['layout_verified'] and report['tractor_start_error_m']<.02 and abs(tractor[2])<.02
                (run/'report.json').write_text(json.dumps(report,indent=2)+'\n')
                print('LAYOUT VERIFIED: '+str(report['layout_verified'])+'; four bales, long-side approach +Y. Preview has no autonomous movement.',flush=True)
            if duration and stamp is not None and stamp>=duration and report['scene_loaded']: break
            time.sleep(.05)
    except KeyboardInterrupt:
        report['closed_by_user']=True
    except Exception as exc:
        report['error']=str(exc); print('ERROR: '+str(exc),flush=True)
    finally:
        if server is not None and server.poll() is None:
            os.killpg(server.pid,signal.SIGINT)
            try: server.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid,signal.SIGKILL); server.wait()
        report['server_returncode']=server.returncode if server else None
        (run/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('REPORT: '+str(run/'report.json'),flush=True)
    return 0 if report['layout_verified'] and 'error' not in report else 1


if __name__=='__main__':
    raise SystemExit(main())
