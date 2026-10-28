"""Check identity preservation and hierarchy without launching any simulation."""
from pathlib import Path
import sys
import threading
import unittest
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.image_pb2 import Image
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.camera_info_pb2 import CameraInfo
from gazebo_observer import Observer, set_frame
from core import pose_tuple, compose, IDENTITY


class ObserverTests(unittest.TestCase):
    def fixture(self):
        observer=Observer.__new__(Observer)
        observer.lock=threading.Lock()
        observer.latest=None
        observer.tractor=SimpleNamespace(id=1)
        observer.links={name:SimpleNamespace(id=i) for name,i in [('chassis',2),('loader_boom',3),('attachment_carrier',4)]}
        observer.frames={'chassis':'tractor/base_link','loader_boom':'tractor/loader_boom','attachment_carrier':'tractor/attachment_carrier'}
        observer.bales=[SimpleNamespace(id=5,name='bale_1'),SimpleNamespace(id=6,name='bale_2')]
        observer.required_ids={1,2,3,4,5,6}
        packet=Pose_V()
        packet.header.stamp.sec=12
        for i,name,x,y,z in [(1,'simple_tractor',3,4,0),(2,'chassis',0,0,1.05),
                             (3,'loader_boom',.4,0,1.55),(4,'attachment_carrier',2.8,0,.5),
                             (5,'bale_1',8,2,.46),(6,'bale_2',10,-2,.46)]:
            p=packet.pose.add(id=i,name=name)
            p.position.x,p.position.y,p.position.z=x,y,z
            p.orientation.w=1.
        # Deliberately ambiguous duplicate link names cannot overwrite models.
        for i in (50,60):
            p=packet.pose.add(id=i,name='bale_link')
            p.orientation.w=1.
        return observer,packet

    def test_dynamic_tree_and_bale_ids(self):
        observer,packet=self.fixture()
        observer.receive_poses(packet)
        frames={p.name:p for p in observer.latest.pose}
        self.assertEqual(pose_tuple(frames['tractor/base_link'])[:3],(3.,4.,1.05))
        self.assertEqual(pose_tuple(frames['bale_1'])[:3],(8.,2.,.46))
        self.assertEqual(pose_tuple(frames['bale_2'])[:3],(10.,-2.,.46))
        parent={d.key:d.value[0] for d in frames['tractor/attachment_carrier'].header.data}
        self.assertEqual(parent['frame_id'],'tractor/loader_boom')
        self.assertEqual(frames['bale_1'].header.stamp.sec,12)
        carrier=compose(compose(pose_tuple(frames['tractor/base_link']),pose_tuple(frames['tractor/loader_boom'])),pose_tuple(frames['tractor/attachment_carrier']))
        for actual,expected in zip(carrier[:3],(5.8,4.,.5)):
            self.assertAlmostEqual(actual,expected)

    def test_missing_measurement_never_fabricated(self):
        observer,packet=self.fixture()
        del packet.pose[3]
        observer.receive_poses(packet)
        self.assertIsNone(observer.latest)

    def test_moving_visual_pose_is_preserved_without_changing_link_frames(self):
        observer,packet=self.fixture()
        observer.visual_entities={70:('tractor/loader_boom','visual/70')}
        observer.required_ids.add(70)
        p=packet.pose.add(id=70,name='loader_cylinder_test_barrel')
        p.position.x=.3;p.position.z=.2;p.orientation.w=1.
        observer.receive_poses(packet)
        measured=next(p for p in observer.latest.pose if p.name=='visual/70')
        self.assertEqual(pose_tuple(measured)[:3],(.3,0.,.2))
        self.assertEqual(measured.header.data[0].value[0],'tractor/loader_boom')

    def test_sensor_frame_preserves_data_and_time(self):
        image=Image(data=b'abcd',width=2,height=2)
        image.header.stamp.sec=13
        image.header.data.add(key='frame_id').value.append('old')
        set_frame(image.header,'tractor/rgb_camera_optical_frame')
        self.assertEqual(image.data,b'abcd')
        self.assertEqual(image.header.stamp.sec,13)
        self.assertEqual(image.header.data[0].value[0],'tractor/rgb_camera_optical_frame')

    def test_existing_navigation_visual_geometry(self):
        observer,_=self.fixture()
        observer.navigation={}
        scene=Scene()
        for name in ('autonomy_plan_3','autonomy_goal_3'):
            model=scene.model.add(name=name)
            model.pose.orientation.w=1.
            link=model.link.add(name='path')
            link.pose.orientation.w=1.
            v=link.visual.add(name='segment_0')
            v.pose.position.x=3.
            v.pose.position.y=4.
            v.pose.orientation.w=1.
            v.geometry.box.size.x=2.01
        observer.receive_navigation(scene)
        self.assertEqual(observer.navigation['path'],[(2.,4.,0.),(4.,4.,0.)])
        self.assertEqual(observer.navigation['target'][:3],(2.,4.,0.))

    def test_calibration_routes_original_sensor_identity(self):
        observer,_=self.fixture()
        received={'rgb':[],'depth':[]}
        class Publisher:
            def __init__(self,kind):self.kind=kind
            def publish(self,msg):received[self.kind].append(msg)
        observer.info_pubs={kind:Publisher(kind) for kind in received}
        for kind in ('rgb','depth'):
            msg=CameraInfo(width=640,height=480)
            msg.header.stamp.sec=14
            msg.header.data.add(key='frame_id').value.append('simple_tractor::chassis::front_'+kind)
            observer.receive_calibration(msg)
        for kind in received:
            self.assertEqual(len(received[kind]),1)
            self.assertEqual(received[kind][0].header.data[0].value[0],'tractor/'+kind+'_camera_optical_frame')
            self.assertEqual(received[kind][0].header.stamp.sec,14)


if __name__=='__main__':
    unittest.main()
