"""Read-only inspection; requires system Python's Gazebo bindings."""
import argparse
import json
import time
from gz.transport13 import Node
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', default='tractor_world')
    args = parser.parse_args()
    node = Node()
    ok, scene = node.request(f'/world/{args.world}/scene/info', Empty(), Empty, Scene, 5000)
    if not ok:
        raise SystemExit('Scene service unavailable; check Gazebo and GZ_PARTITION.')
    print('MODELS', [(m.name, m.id, [(l.name, l.id) for l in m.link]) for m in scene.model], flush=True)
    seen = set()
    def poses(msg):
        if 'poses' not in seen:
            seen.add('poses')
            print('POSES', str(msg)[:11000], flush=True)
    def info(msg):
        if 'info' not in seen:
            seen.add('info')
            print('INFO', msg, flush=True)
    callbacks = [poses, info]
    node.subscribe(Pose_V, f'/world/{args.world}/pose/info', poses)
    node.subscribe(CameraInfo, '/tractor/camera/camera_info', info)
    def image(msg):
        if 'image' not in seen:
            seen.add('image')
            print('IMAGE_HEADER', msg.header, flush=True)
    callbacks.append(image)
    node.subscribe(Image, '/tractor/camera/rgb', image)
    time.sleep(5)
    print(json.dumps(dict(received=sorted(seen))))


if __name__ == '__main__':
    main()
