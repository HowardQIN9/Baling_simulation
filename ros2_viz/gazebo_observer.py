#!/usr/bin/env python3
"""Read-only Gazebo sidecar. Never publishes controls or changes the scene.

SceneBroadcaster link poses are relative to their model; model poses are relative
to the world. Entity IDs, not ambiguous unscoped link names, join the streams.
"""
import argparse
import json
import os
import signal
import threading
import time
from pathlib import Path

from gz.transport13 import Node
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.image_pb2 import Image
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.stringmsg_pb2 import StringMsg
from core import pose_tuple, compose, relative, finite_pose


def set_frame(header, frame):
    # Preserve simulation stamp and all metadata other than frame_id.
    for item in header.data:
        if item.key == 'frame_id':
            del item.value[:]
            item.value.append(frame)
            return
    item = header.data.add(key='frame_id')
    item.value.append(frame)


def geometry(visual):
    g = visual.geometry
    if g.HasField('box'):
        size = [g.box.size.x, g.box.size.y, g.box.size.z]
        kind = 'box'
    elif g.HasField('cylinder'):
        size = [2*g.cylinder.radius, 2*g.cylinder.radius, g.cylinder.length]
        kind = 'cylinder'
    elif g.HasField('sphere'):
        size = [2*g.sphere.radius]*3
        kind = 'sphere'
    else:
        return None
    return dict(kind=kind, size=size, pose=pose_tuple(visual.pose))


class Observer:
    def __init__(self, world, output, rgb_topic=None, depth_topic=None):
        self.node = Node()
        self.world = world
        self.lock = threading.Lock()
        self.latest = None
        self.callbacks = []
        ok, scene = self.node.request(f'/world/{world}/scene/info', Empty(), Empty, Scene, 5000)
        if not ok:
            raise RuntimeError('No scene service. Start Gazebo and set the matching GZ_PARTITION.')
        tractor = next((m for m in scene.model if m.name == 'simple_tractor'), None)
        if tractor is None:
            raise RuntimeError('This adapter requires the existing simple_tractor model.')
        self.tractor = tractor
        self.links = {l.name: l for l in tractor.link}
        for required in ('chassis', 'loader_boom', 'attachment_carrier'):
            if required not in self.links:
                raise RuntimeError(f'Missing measured tractor link: {required}')
        self.bales = [m for m in scene.model if m.name.startswith('bale_')]
        if not self.bales:
            raise RuntimeError('No bale models found.')
        self.frames = {name: ('tractor/base_link' if name == 'chassis' else 'tractor/'+name)
                       for name in self.links}
        self.required_ids = {tractor.id, *[l.id for l in self.links.values()],
                             *[m.id for m in self.bales], *[l.id for m in self.bales for l in m.link]}
        manifest = dict(source='gazebo_ground_truth', world=world, partition=os.environ.get('GZ_PARTITION'),
                        tractor_frames=list(self.frames.values()), visuals=[], bales=[], cameras=[])
        self.visual_entities={}
        for name, link in self.links.items():
            for visual in link.visual:
                g = geometry(visual)
                if g:
                    frame=self.frames[name]
                    if visual.name.startswith('loader_cylinder_'):
                        # Cylinders are visual entities whose local poses follow
                        # two physical pins. Keep their measured poses private;
                        # the ROS node renders them without hundreds of TF axes.
                        frame='visual/'+str(visual.id)
                        self.visual_entities[visual.id]=(self.frames[name],frame)
                        g['pose']=(0.,0.,0.,0.,0.,0.,1.)
                    manifest['visuals'].append(dict(frame=frame, name=visual.name, **g))
        self.required_ids.update(self.visual_entities)
        if self.visual_entities:
            calibration=Path(__file__).resolve().parents[1]/'loader_model/field_measurements.json'
            reference=json.loads(calibration.read_text())['reference']['pose_in_chassis']
            manifest['fixed_frames']=[dict(parent='tractor/base_link',child='tractor/vehicle_reference',
                                           pose=[*reference[:3],0.,0.,0.,1.])]
        for model in self.bales:
            boxes = [(l, v, geometry(v)) for l in model.link for v in l.visual if v.geometry.HasField('box')]
            if not boxes:
                raise RuntimeError(f'No actual box geometry found for {model.name}')
            link, visual, g = max(boxes, key=lambda item: item[2]['size'][0]*item[2]['size'][1]*item[2]['size'][2])
            self_link = compose(pose_tuple(link.pose), g['pose'])
            manifest['bales'].append(dict(name=model.name, size=g['size'], box_pose=self_link))
        sensors = [(name, s) for name, link in self.links.items() for s in link.sensor]
        # Harmonic's SceneBroadcaster omits Sensor.topic in its scene reply.
        # Discover the two existing project layouts on Transport instead. Refuse
        # absent/ambiguous sources; callers can explicitly select a live topic.
        choices = {'rgb':rgb_topic, 'depth':depth_topic}
        deadline = time.monotonic()+10
        while True:
            available = set(self.node.topic_list())
            selected = {}
            for kind in choices:
                candidates = ([choices[kind]] if choices[kind] else
                              ['/tractor/camera/'+kind, '/tractor/camera/front/'+kind])
                present = [t for t in candidates if t in available]
                if len(present)>1:
                    raise RuntimeError(f'Ambiguous {kind} sources {present}; use --{kind}-topic.')
                if present:
                    selected[kind]=present[0]
            if len(selected)==2:
                break
            if time.monotonic()>deadline:
                raise RuntimeError(f'RGB/depth topics missing; discovered topics: {sorted(available)}')
            time.sleep(.2)
        for kind, sensor_name in [('rgb', 'front_rgb'), ('depth', 'front_depth')]:
            found = next(((name, s) for name, s in sensors if s.name == sensor_name), None)
            if found is None:
                raise RuntimeError(f'{sensor_name} missing; launch the existing spear scene with sensors enabled.')
            name, sensor = found
            manifest['cameras'].append(dict(kind=kind, parent=self.frames[name],
                link='tractor/'+kind+'_camera_link', optical='tractor/'+kind+'_camera_optical_frame',
                pose=pose_tuple(sensor.pose), source_topic=selected[kind]))
        self.manifest = manifest
        output.mkdir(parents=True, exist_ok=True)
        (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        self.manifest_pub = self.node.advertise('/bale_viz/gz/manifest', StringMsg)
        self.pose_pub = self.node.advertise('/bale_viz/gz/transforms', Pose_V)
        self.nav_pub = self.node.advertise('/bale_viz/gz/navigation', StringMsg)
        self.navigation = {}
        self.subscribe(Scene, f'/world/{world}/scene/info', self.receive_navigation)
        self.receive_navigation(scene)
        self.subscribe(Pose_V, f'/world/{world}/pose/info', self.receive_poses)
        for kind in ('rgb', 'depth'):
            camera = next(c for c in manifest['cameras'] if c['kind']==kind)
            self.reframe(Image, camera['source_topic'], '/bale_viz/gz/'+kind,
                         'tractor/'+kind+'_camera_optical_frame')
        # Both cameras publish on a shared camera_info topic in this project.
        # Route actual calibration packets by their original sensor frame ID;
        # SceneBroadcaster does not serialize depth-camera intrinsics here.
        rgb = next(c for c in manifest['cameras'] if c['kind']=='rgb')
        depth = next(c for c in manifest['cameras'] if c['kind']=='depth')
        self.info_pubs={kind:self.node.advertise('/bale_viz/gz/'+suffix,CameraInfo)
                        for kind,suffix in [('rgb','camera_info'),('depth','depth_camera_info')]}
        info_topics={c['source_topic'].rsplit('/',1)[0]+'/camera_info' for c in manifest['cameras']}
        for topic in info_topics:
            self.subscribe(CameraInfo,topic,self.receive_calibration)
        # Gazebo depth cloud XYZ uses camera body axes (+X forward), not optical.
        self.reframe(PointCloudPacked, depth['source_topic']+'/points', '/bale_viz/gz/points',
                     'tractor/depth_camera_link')

    def subscribe(self, msg_type, topic, callback):
        self.callbacks.append(callback)
        if not self.node.subscribe(msg_type, topic, callback):
            raise RuntimeError(f'Cannot subscribe to {topic}')

    def reframe(self, msg_type, source, target, frame):
        pub = self.node.advertise(target, msg_type)
        def receive(msg):
            copied = msg_type()
            copied.CopyFrom(msg)
            set_frame(copied.header, frame)
            pub.publish(copied)
        self.subscribe(msg_type, source, receive)

    def receive_calibration(self, msg):
        sensor = next((d.value[0].replace('::','/').split('/')[-1]
                       for d in msg.header.data if d.key=='frame_id' and d.value),None)
        kind={'front_rgb':'rgb','front_depth':'depth'}.get(sensor)
        if kind:
            copied=CameraInfo()
            copied.CopyFrom(msg)
            set_frame(copied.header,'tractor/'+kind+'_camera_optical_frame')
            self.info_pubs[kind].publish(copied)

    def receive_poses(self, msg):
        # Use one coherent measured packet; never fill missing poses with defaults.
        poses = {p.id: pose_tuple(p) for p in msg.pose if p.id in self.required_ids}
        if not self.required_ids.issubset(poses) or not all(finite_pose(p) for p in poses.values()):
            return
        out = Pose_V()
        out.header.CopyFrom(msg.header)
        def add(parent, child, pose):
            p = out.pose.add(name=child)
            p.header.stamp.CopyFrom(msg.header.stamp)
            set_frame(p.header, parent)
            d = p.header.data.add(key='child_frame_id')
            d.value.append(child)
            p.position.x, p.position.y, p.position.z = pose[:3]
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = pose[3:]
        chassis = poses[self.links['chassis'].id]
        add('world', 'tractor/base_link', compose(poses[self.tractor.id], chassis))
        for name, link in self.links.items():
            if name == 'chassis':
                continue
            parent_name = 'loader_boom' if name == 'attachment_carrier' else 'chassis'
            add(self.frames[parent_name], self.frames[name],
                relative(poses[self.links[parent_name].id], poses[link.id]))
        for model in self.bales:
            add('world', model.name, poses[model.id])
        for entity,(parent,child) in getattr(self,'visual_entities',{}).items():
            add(parent,child,poses[entity])
        with self.lock:
            self.latest = out

    def receive_navigation(self, scene):
        # Reuse LivePath's actual visual-only models, if an autonomy runner is
        # active. Its segment boxes have a documented 0.01 m end overlap.
        for model in scene.model:
            category = ('path' if model.name.startswith('autonomy_plan_') else
                        'target' if model.name.startswith('autonomy_goal_') else None)
            if category is None:
                continue
            segments = []
            for link in model.link:
                for v in link.visual:
                    if not v.geometry.HasField('box'):
                        continue
                    pose = compose(compose(pose_tuple(model.pose), pose_tuple(link.pose)), pose_tuple(v.pose))
                    half = max(0., v.geometry.box.size.x-.01)/2
                    segments.append((compose(pose,(-half,0.,0.,0.,0.,0.,1.)),
                                     compose(pose,(half,0.,0.,0.,0.,0.,1.))))
            if not segments:
                continue
            with self.lock:
                if category == 'path':
                    self.navigation['path'] = [segments[0][0][:3]] + [s[1][:3] for s in segments]
                else:
                    self.navigation['target'] = segments[-1][0]

    def publish(self):
        # Bounded 30 Hz observation only. No time advances without a new packet.
        with self.lock:
            msg, self.latest = self.latest, None
        if msg is not None:
            self.pose_pub.publish(msg)

    def publish_metadata(self):
        self.manifest_pub.publish(StringMsg(data=json.dumps(self.manifest)))
        with self.lock:
            navigation = dict(self.navigation)
        if navigation:
            self.nav_pub.publish(StringMsg(data=json.dumps(navigation)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world', default='tractor_world')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--rgb-topic')
    p.add_argument('--depth-topic')
    args = p.parse_args()
    observer = Observer(args.world, args.output, args.rgb_topic, args.depth_topic)
    stopping = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.set())
    print('Read-only ground-truth observer ready', flush=True)
    last_manifest = 0.
    while not stopping.wait(1/30):
        observer.publish()
        if time.monotonic()-last_manifest > 1:
            observer.publish_metadata()
            last_manifest = time.monotonic()


if __name__ == '__main__':
    main()
