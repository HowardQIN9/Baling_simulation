#!/usr/bin/env python3
"""RViz ground-truth visualization; contains no perception or control logic."""
import json
import math
from copy import deepcopy

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Point
from nav_msgs.msg import Path
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from core import IDENTITY, compose, box_edges


def assign_pose(p, values):
    p.position.x, p.position.y, p.position.z = map(float, values[:3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, values[3:])


def transform_tuple(t):
    return (t.translation.x, t.translation.y, t.translation.z,
            t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)


class GroundTruthVisualization(Node):
    def __init__(self):
        super().__init__('bale_ground_truth_visualization')
        self.declare_parameter('use_sim_time', True) if not self.has_parameter('use_sim_time') else None
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.manifest = None
        self.manifest_text = None
        self.last_stamp = -1
        self.last_markers = -1
        self.last_trail = None
        self.trail = Path()
        self.trail.header.frame_id = 'world'
        self.markers = self.create_publisher(MarkerArray, '/ground_truth/markers', 5)
        self.trajectory = self.create_publisher(Path, '/ground_truth/tractor/trajectory', 5)
        self.poses = {}
        self.create_subscription(String, '/ground_truth/manifest', self.configure, 5)
        self.create_subscription(TFMessage, '/ground_truth/transforms', self.update, 5)
        # Optional planning inputs are supplied by a real planner in world frame.
        # No default target/path is fabricated for manual operation.
        self.path_pub = self.create_publisher(Path, '/ground_truth/planned_path', 5)
        self.target_pub = self.create_publisher(PoseStamped, '/ground_truth/target', 5)
        self.target = None
        self.create_subscription(Path, '/visualization_input/planned_path', self.path_input, 5)
        self.create_subscription(PoseStamped, '/visualization_input/target', self.target_input, 5)
        self.create_subscription(String, '/ground_truth/gazebo_navigation', self.gazebo_navigation, 5)
        self.get_logger().info('Ground-truth visualization waiting for measured Gazebo data (not perception).')

    def configure(self, msg):
        if msg.data == self.manifest_text:
            return
        manifest = json.loads(msg.data)
        if manifest.get('source') != 'gazebo_ground_truth':
            self.get_logger().error('Rejected manifest without ground-truth source label')
            return
        self.manifest, self.manifest_text = manifest, msg.data
        transforms = []
        for frame in manifest.get('fixed_frames',[]):
            t=TransformStamped()
            t.header.frame_id,t.child_frame_id=frame['parent'],frame['child']
            t.header.stamp=self.get_clock().now().to_msg()
            values=frame['pose']
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,values[:3])
            t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,values[3:])
            transforms.append(t)
        for c in manifest['cameras']:
            # Gazebo body +X forward,+Y left,+Z up -> ROS optical +Z forward,
            # +X right,+Y down. Rotation columns are (0,-1,0),(0,0,-1),(1,0,0).
            for parent, child, values in [(c['parent'], c['link'], c['pose']),
                    (c['link'], c['optical'], (0., 0., 0., -.5, .5, -.5, .5))]:
                t = TransformStamped()
                t.header.frame_id, t.child_frame_id = parent, child
                t.header.stamp = self.get_clock().now().to_msg()
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, values[:3])
                t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, values[3:])
                transforms.append(t)
        self.static_tf.sendTransform(transforms)
        for frame in ['tractor/base_link', 'tractor/loader_boom', 'tractor/attachment_carrier'] + [b['name'] for b in manifest['bales']]:
            if frame not in self.poses:
                self.poses[frame] = self.create_publisher(PoseStamped, '/ground_truth/'+frame+'/pose', 5)
        self.get_logger().info('Loaded live scene geometry and fixed camera mounts.')

    def path_input(self, msg):
        if msg.header.frame_id != 'world' or any(p.header.frame_id not in ('', 'world') for p in msg.poses):
            self.get_logger().warning('Planned path must use world frame')
            return
        self.path_pub.publish(msg)

    def target_input(self, msg):
        if msg.header.frame_id != 'world':
            self.get_logger().warning('Target must use world frame')
            return
        self.target = msg
        self.target_pub.publish(msg)

    def gazebo_navigation(self, msg):
        data = json.loads(msg.data)
        stamp = self.get_clock().now().to_msg()
        if 'path' in data:
            path = Path()
            path.header.frame_id, path.header.stamp = 'world', stamp
            for xyz in data['path']:
                pose = PoseStamped()
                pose.header = deepcopy(path.header)
                assign_pose(pose.pose, (*xyz, 0., 0., 0., 1.))
                path.poses.append(pose)
            self.path_input(path)
        if 'target' in data:
            target = PoseStamped()
            target.header.frame_id, target.header.stamp = 'world', stamp
            assign_pose(target.pose, data['target'])
            self.target_input(target)

    def marker(self, namespace, index, frame, stamp, kind, values=IDENTITY, color=(1.,1.,1.,1.), scale=(1.,1.,1.)):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, stamp
        m.ns, m.id, m.type, m.action = namespace, index, kind, Marker.ADD
        assign_pose(m.pose, values)
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, color)
        m.scale.x, m.scale.y, m.scale.z = map(float, scale)
        m.frame_locked = True
        m.lifetime.sec = 1
        return m

    def update(self, msg):
        if not self.manifest or not msg.transforms:
            return
        stamp = msg.transforms[0].header.stamp
        now = stamp.sec + stamp.nanosec*1e-9
        frames = {'world': IDENTITY}
        pending = list(msg.transforms)
        # Resolve the complete tree before publishing anything. Reject cycles,
        # duplicate child frames or disconnected packets rather than guessing.
        if len({t.child_frame_id for t in pending}) != len(pending):
            self.get_logger().error('Duplicate transform children in input')
            return
        while pending:
            ready = [t for t in pending if t.header.frame_id in frames]
            if not ready:
                self.get_logger().error('Disconnected ground-truth transform packet')
                return
            for t in ready:
                frames[t.child_frame_id] = compose(frames[t.header.frame_id], transform_tuple(t.transform))
                pending.remove(t)
        if now < self.last_stamp:
            self.trail.poses.clear()
            self.last_trail = None
            self.last_markers = -1
        self.last_stamp = now
        self.tf.sendTransform([t for t in msg.transforms if not t.child_frame_id.startswith('visual/')])
        for frame, pub in self.poses.items():
            if frame in frames:
                pose = PoseStamped()
                pose.header.frame_id, pose.header.stamp = 'world', stamp
                assign_pose(pose.pose, frames[frame])
                pub.publish(pose)
        base = frames.get('tractor/base_link')
        if base is not None:
            if self.last_trail is None or math.dist(base[:3], self.last_trail[:3]) > .05 or abs(sum(a*b for a,b in zip(base[3:],self.last_trail[3:]))) < math.cos(.025):
                p = PoseStamped()
                p.header.frame_id, p.header.stamp = 'world', stamp
                assign_pose(p.pose, base)
                self.trail.poses.append(p)
                self.trail.poses = self.trail.poses[-5000:]
                self.last_trail = base
            self.trail.header.stamp = stamp
            self.trajectory.publish(self.trail)
        if now-self.last_markers < .1:
            return
        self.last_markers = now
        markers = []
        types = {'box': Marker.CUBE, 'cylinder': Marker.CYLINDER, 'sphere': Marker.SPHERE}
        for index, visual in enumerate(self.manifest['visuals']):
            color = (.15,.6,.9,.85)
            if visual['frame'] in ('tractor/loader_boom', 'tractor/attachment_carrier'):
                color = (.9,.25,.12,.95)
            frame,pose=visual['frame'],visual['pose']
            if frame.startswith('visual/'):
                if frame not in frames:continue
                pose,frame=frames[frame],'world'
                color=(.65,.15,.12,1.) if visual['name'].endswith('_barrel') else (.65,.68,.72,1.)
            markers.append(self.marker('tractor_geometry', index, frame, stamp,
                types[visual['kind']], pose, color, visual['size']))
        markers.append(self.marker('tractor_heading', 0, 'tractor/base_link', stamp, Marker.ARROW,
                                  values=(0.,0.,.5,0.,0.,0.,1.), scale=(2.,.12,.12), color=(0.,1.,1.,1.)))
        for index, bale in enumerate(self.manifest['bales']):
            color = (1.,.75,.05,1.) if index%2 == 0 else (.9,.35,.85,1.)
            frame, size, pose = bale['name'], bale['size'], bale['box_pose']
            m = self.marker('bale_boxes_ground_truth', index, frame, stamp, Marker.LINE_LIST,
                            pose, color, (.035,0.,0.))
            m.points = [Point(x=float(x),y=float(y),z=float(z)) for x,y,z in box_edges(size)]
            markers.append(m)
            m = self.marker('bale_ids_ground_truth', index, frame, stamp, Marker.TEXT_VIEW_FACING,
                compose(pose,(0.,0.,size[2]/2+.25,0.,0.,0.,1.)), color, (0.,0.,.3))
            m.text = bale['name']+' (ground truth)'
            markers.append(m)
            markers.append(self.marker('bale_orientation', index, frame, stamp, Marker.ARROW,
                pose, color, (.8,.08,.08)))
        if self.target:
            p = self.target.pose
            markers.append(self.marker('navigation_target',0,'world',stamp,Marker.ARROW,
                (p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w),
                (1.,.1,.1,1.),(1.,.15,.15)))
        self.markers.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = GroundTruthVisualization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
