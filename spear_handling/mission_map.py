"""Live 2-D task map; known coordinates plus simulator handling/vehicle feedback."""
import math
from pathlib import Path
import cv2
import numpy as np
from bale_autonomy.planning import rectangle


class MissionMap:
    def __init__(self,node,run,layout):
        from gz.msgs10.image_pb2 import Image
        self.Image=Image;self.pub=node.advertise('/tractor/mission/map/rgb',Image)
        self.run=Path(run);self.layout=layout;self.path=[];self.trail=[];self.last=-1.

    def update(self,now,poses,phase):
        if now-self.last<.5:return
        self.last=now;self.trail.append(poses['simple_tractor'][:2])
        image=np.full((800,800,3),247,np.uint8)
        def px(p):return tuple(np.rint([400+12*p[0],400-12*p[1]]).astype(int))
        for n in range(-30,31,5):
            cv2.line(image,px([n,-30]),px([n,30]),(225,225,225),1)
            cv2.line(image,px([-30,n]),px([30,n]),(225,225,225),1)
        for a,b in zip(self.path,self.path[1:]):
            cv2.line(image,px(a),px(b),(210,140,20) if b[3]>0 else (30,140,235),2)
        if len(self.trail)>1:cv2.polylines(image,[np.array([px(p) for p in self.trail])],False,(115,115,115),1)
        for xy in self.layout['target_area']['slots']:
            cv2.polylines(image,[np.array([px(p) for p in rectangle(*xy,math.pi/2,.6096,-.6096,1.2192)])],True,(70,160,70),2)
        for name,p in poses.items():
            if not name.startswith('bale_') and name!='simple_tractor':continue
            w,x,y,z=p[3:];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            tractor=name=='simple_tractor'
            shape=rectangle(*p[:2],yaw,2.3 if tractor else .6096,-2.3 if tractor else -.6096,1.55 if tractor else 1.2192)
            cv2.polylines(image,[np.array([px(v) for v in shape])],True,(40,40,200) if tractor else (40,145,185),2)
            if tractor:cv2.arrowedLine(image,px(p),px([p[0]+3*math.cos(yaw),p[1]+3*math.sin(yaw)]),(40,40,200),2)
            else:cv2.putText(image,name.replace('bale_','B'),px([p[0]+1.4,p[1]]),cv2.FONT_HERSHEY_SIMPLEX,.4,(30,30,30),1)
        cv2.putText(image,phase,(12,24),cv2.FONT_HERSHEY_SIMPLEX,.6,(20,20,20),1)
        cv2.putText(image,'Plan: BLUE forward / ORANGE reverse | GRAY actual',(12,760),cv2.FONT_HERSHEY_SIMPLEX,.5,(30,30,30),1)
        cv2.putText(image,'Known bale coordinates + simulator pose; no SLAM',(12,783),cv2.FONT_HERSHEY_SIMPLEX,.5,(30,30,30),1)
        cv2.imwrite(str(self.run/'map_latest.png'),image)
        rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGB)
        from gz.msgs10.image_pb2 import RGB_INT8
        msg=self.Image(width=800,height=800,step=2400,pixel_format_type=RGB_INT8,data=rgb.tobytes())
        msg.header.stamp.sec=int(now);msg.header.stamp.nsec=int((now-int(now))*1e9);self.pub.publish(msg)
