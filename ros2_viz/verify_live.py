#!/usr/bin/env python3
"""Compare live ROS visualization against independently subscribed Gazebo truth.

Read-only. With --require-motion / --require-bale-lift, operate the existing
teleop during this check (or run alongside the existing handling validator).
"""
import argparse
import json
import math
from pathlib import Path
import struct
import threading
import time

import rclpy
from rclpy.node import Node as RosNode
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import MarkerArray
from tf2_msgs.msg import TFMessage
from gz.transport13 import Node as GzNode
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.pose_v_pb2 import Pose_V
from core import compose, pose_tuple


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--duration', type=float, default=20)
    p.add_argument('--world', default='tractor_world')
    p.add_argument('--require-motion', action='store_true')
    p.add_argument('--require-bale-lift', action='store_true')
    p.add_argument('--output', type=Path, default=Path('runs/ros2_viz_verification.json'))
    args = p.parse_args()
    rclpy.init()
    node = RosNode('bale_viz_live_verifier', parameter_overrides=[])
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    native = GzNode()
    ok, scene = native.request(f'/world/{args.world}/scene/info', Empty(), Empty, Scene, 5000)
    if not ok:
        raise SystemExit('No Gazebo scene service')
    tractor = next(m for m in scene.model if m.name == 'simple_tractor')
    chassis = next(l for l in tractor.link if l.name == 'chassis')
    boom = next(l for l in tractor.link if l.name == 'loader_boom')
    carrier = next(l for l in tractor.link if l.name == 'attachment_carrier')
    bales = [m for m in scene.model if m.name.startswith('bale_')]
    expected = {}
    measured = {}
    lock = threading.Lock()
    def ns(stamp):
        return stamp.sec*1000000000 + (stamp.nanosec if hasattr(stamp,'nanosec') else stamp.nsec)
    def truth(msg):
        poses = {p.id: pose_tuple(p) for p in msg.pose}
        ids = [tractor.id,chassis.id,boom.id,carrier.id]+[m.id for m in bales]
        if not all(i in poses for i in ids):
            return
        data = {'tractor/base_link':compose(poses[tractor.id],poses[chassis.id]),
                'tractor/loader_boom':compose(poses[tractor.id],poses[boom.id]),
                'tractor/attachment_carrier':compose(poses[tractor.id],poses[carrier.id])}
        data.update({m.name:poses[m.id] for m in bales})
        with lock:
            expected[ns(msg.header.stamp)] = data
            if len(expected)>5000:
                del expected[next(iter(expected))]
    native.subscribe(Pose_V, f'/world/{args.world}/pose/info', truth)
    subscriptions = []
    counts, sensor_metadata, spans = {}, {}, {}
    images, clouds, infos = {}, {}, {}
    stamp_ranges = {}
    def receive_pose(frame):
        def callback(msg):
            counts[frame] = counts.get(frame,0)+1
            key = ns(msg.header.stamp)
            measured[(key,frame)] = pose_tuple(msg.pose)
            if len(measured)>15000:
                del measured[next(iter(measured))]
            spans.setdefault(frame,[]).append(pose_tuple(msg.pose))
        return callback
    for frame in ['tractor/base_link','tractor/loader_boom','tractor/attachment_carrier']+[m.name for m in bales]:
        subscriptions.append(node.create_subscription(PoseStamped, '/ground_truth/'+frame+'/pose', receive_pose(frame), 20))
    def sensor(name):
        def callback(msg):
            counts[name] = counts.get(name,0)+1
            key = ns(msg.header.stamp)
            stamp_ranges.setdefault(name, [key,key])[1] = key
            sensor_metadata[name] = dict(width=msg.width,height=msg.height,frame=msg.header.frame_id)
            if isinstance(msg, Image):
                sensor_metadata[name].update(encoding=msg.encoding, bytes=len(msg.data))
                if name=='depth' and msg.encoding=='32FC1':
                    fmt='>f' if msg.is_bigendian else '<f'
                    images[(key,name)]=[(u,v,struct.unpack_from(fmt,msg.data,v*msg.step+u*4)[0])
                        for u,v in [(320,240),(200,200),(440,300)] if u<msg.width and v<msg.height]
                    if len(images)>1000:del images[next(iter(images))]
            elif isinstance(msg, PointCloud2):
                fields={f.name:f.offset for f in msg.fields}
                if all(k in fields for k in ('x','y','z')):
                    fmt='>f' if msg.is_bigendian else '<f'
                    clouds[key]={(u,v):[struct.unpack_from(fmt,msg.data,v*msg.row_step+u*msg.point_step+fields[k])[0]
                                       for k in ('x','y','z')]
                        for u,v in [(320,240),(200,200),(440,300)] if u<msg.width and v<msg.height}
                    if len(clouds)>1000:del clouds[next(iter(clouds))]
            else:
                infos[name]=msg
        return callback
    for kind,topic,typ in [
        ('rgb','/tractor/camera/rgb/image_raw',Image),
        ('depth','/tractor/camera/depth/image_raw',Image),
        ('rgb_info','/tractor/camera/rgb/camera_info',CameraInfo),
        ('depth_info','/tractor/camera/depth/camera_info',CameraInfo),
        ('cloud','/tractor/camera/depth/points',PointCloud2)]:
        subscriptions.append(node.create_subscription(typ,topic,sensor(kind),qos_profile_sensor_data))
    marker_boxes = {}
    def markers(msg):
        counts['markers'] = counts.get('markers',0)+1
        for m in msg.markers:
            if m.ns=='bale_boxes_ground_truth':
                marker_boxes[m.header.frame_id] = [max(getattr(p,a) for p in m.points)-min(getattr(p,a) for p in m.points) for a in ('x','y','z')]
    subscriptions.append(node.create_subscription(MarkerArray,'/ground_truth/markers',markers,5))
    tf_children = set()
    duplicate_packets = []
    def transforms(msg):
        children = [t.child_frame_id for t in msg.transforms]
        if len(children)!=len(set(children)):
            duplicate_packets.append(children)
        tf_children.update(children)
    subscriptions.append(node.create_subscription(TFMessage,'/tf',transforms,10))
    clock_times = []
    subscriptions.append(node.create_subscription(Clock,'/clock',lambda m:clock_times.append(ns(m.clock)),10))
    deadline = time.monotonic()+args.duration
    while time.monotonic()<deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    matches, max_position_error, max_angle_error = {},0.,0.
    with lock:
        for (stamp,frame), value in measured.items():
            truth_value=expected.get(stamp,{}).get(frame)
            if truth_value is None:
                continue
            matches[frame]=matches.get(frame,0)+1
            max_position_error=max(max_position_error,math.dist(value[:3],truth_value[:3]))
            dot=min(1.,abs(sum(a*b for a,b in zip(value[3:],truth_value[3:]))))
            max_angle_error=max(max_angle_error,2*math.acos(dot))
    movement = {}
    for frame, poses in spans.items():
        movement[frame] = dict(position_span_m=max(math.dist(x[:3],poses[0][:3]) for x in poses),
            height_rise_m=max(x[2] for x in poses)-poses[0][2],
            orientation_span_rad=max(2*math.acos(min(1.,abs(sum(a*b for a,b in zip(x[3:],poses[0][3:]))))) for x in poses))
    tf_ok = {frame:buffer.can_transform('world',frame,Time()) for frame in
             list(spans)+['tractor/rgb_camera_optical_frame','tractor/depth_camera_optical_frame']}
    # Compare actual depth pixels with the actual cloud, verifying its axis
    # convention. Gazebo uses +X forward for cloud XYZ and axial depth in meters.
    cloud_errors = []
    info=infos.get('depth_info')
    if info:
        for stamp, cloud in clouds.items():
            depth=images.get((stamp,'depth'))
            if depth is None:
                continue
            for u,v,d in depth:
                if (u,v) not in cloud:continue
                xyz=cloud[(u,v)]
                if math.isfinite(d) and all(math.isfinite(x) for x in xyz):
                    expected_xyz=(d,-(u-info.k[2])*d/info.k[0],-(v-info.k[5])*d/info.k[4])
                    cloud_errors.append(math.dist(xyz,expected_xyz))
    authorities={topic:len(node.get_publishers_info_by_topic(topic)) for topic in ('/tf','/tf_static','/clock')}
    dimensions={}
    for m in bales:
        boxes=[v.geometry.box.size for l in m.link for v in l.visual if v.geometry.HasField('box')]
        b=max(boxes,key=lambda b:b.x*b.y*b.z)
        dimensions[m.name]=[b.x,b.y,b.z]
    checks = dict(poses_match=all(matches.get(f,0)>=5 for f in spans) and len(matches)==3+len(bales)
                  and max_position_error<1e-5 and max_angle_error<1e-5,
        sensors_live=all(counts.get(n,0)>=3 and stamp_ranges[n][1]>stamp_ranges[n][0] for n in ('rgb','depth','rgb_info','depth_info','cloud')),
        tf_connected=all(tf_ok.values()), single_authorities=all(n==1 for n in authorities.values()) and not duplicate_packets,
        boxes_match=dimensions==marker_boxes,
        simulation_time=len(clock_times)>3 and clock_times[-1]>clock_times[0],
        cloud_axes=bool(cloud_errors) and max(cloud_errors)<.03)
    if args.require_motion:
        checks['tractor_moved']=movement.get('tractor/base_link',{}).get('position_span_m',0)>.1
        checks['loader_moved']=movement.get('tractor/loader_boom',{}).get('orientation_span_rad',0)>.02
    if args.require_bale_lift:
        checks['bale_lifted']=any(movement.get(m.name,{}).get('height_rise_m',0)>.15 for m in bales)
    report=dict(passed=all(checks.values()),checks=checks,counts=counts,exact_timestamp_matches=matches,
                max_position_error_m=max_position_error,max_orientation_error_rad=max_angle_error,
                movement=movement,tf_connected=tf_ok,authorities=authorities,sensors=sensor_metadata,
                actual_bale_dimensions=dimensions,marker_dimensions=marker_boxes,
                cloud_axis_max_error_m=max(cloud_errors) if cloud_errors else None,
                duration_wall_s=args.duration,read_only=True)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if report['passed'] else 1)


if __name__=='__main__':
    main()
