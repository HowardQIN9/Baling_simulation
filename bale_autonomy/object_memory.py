"""Persistent RGB-D object observations. No simulator identities/positions enter here."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .perception import wrap_axis


class BaleMemory:
    def __init__(self, gate_m=.85, revisit_gap_s=5.):
        self.gate_m=gate_m; self.revisit_gap_s=revisit_gap_s
        self.tracks={}; self.next_id=1; self.events=[]

    def update(self,detections,stamp,camera,pass_name):
        valid=[(i,d) for i,d in enumerate(detections) if d['position_std_m']<=.18 and
               np.isfinite(d['position_world']).all() and math.isfinite(d['yaw_world'])]
        ids=list(self.tracks); assignments={}; used=set()
        if ids and valid:
            costs=np.full((len(ids),len(valid)),1e6)
            for i,key in enumerate(ids):
                track=self.tracks[key]
                for j,(_,d) in enumerate(valid):
                    gap=math.dist(track['position_world'][:2],d['position_world'][:2])
                    angle=abs(wrap_axis(track['yaw_world']-d['yaw_world']))
                    if gap<self.gate_m and angle<math.radians(35): costs[i,j]=gap+.15*angle
            rows,cols=linear_sum_assignment(costs)
            for i,j in zip(rows,cols):
                if costs[i,j]<1e5: assignments[valid[j][0]]=ids[i];used.add(j)
        for j,(index,d) in enumerate(valid):
            if j not in used:
                key=f'M{self.next_id:02d}';self.next_id+=1
                self.tracks[key]=dict(id=key,position_world=list(d['position_world']),yaw_world=d['yaw_world'],
                    position_std_m=d['position_std_m'],first_seen=stamp,last_seen=stamp,
                    observations=0,evidence_times=[],cameras=[],passes=[],confirmed=False,
                    reobservations=0,object_state='unhandled')
                assignments[index]=key
            key=assignments[index];track=self.tracks[key]
            if stamp<track['last_seen']-.051: continue
            gap=stamp-track['last_seen']
            if track['confirmed'] and gap>=self.revisit_gap_s and pass_name not in track['passes']:
                track['reobservations']+=1
                self.events.append(dict(event='reobserved',id=key,time=stamp,gap_s=gap,pass_name=pass_name,camera=camera))
            weight=.25 if track['observations'] else 1.
            track['position_world']=((1-weight)*np.array(track['position_world'])+weight*np.array(d['position_world'])).tolist()
            a,b=track['yaw_world'],d['yaw_world']
            track['yaw_world']=.5*math.atan2((1-weight)*math.sin(2*a)+weight*math.sin(2*b),(1-weight)*math.cos(2*a)+weight*math.cos(2*b))
            track['position_std_m']=max(.05,(1-weight)*track['position_std_m']+weight*d['position_std_m'])
            track['observations']+=1;track['last_seen']=max(stamp,track['last_seen'])
            if camera not in track['cameras']:track['cameras'].append(camera)
            if pass_name not in track['passes']:track['passes'].append(pass_name)
            if not track['evidence_times'] or stamp-track['evidence_times'][-1]>.15:track['evidence_times'].append(stamp)
            if not track['confirmed'] and len(track['evidence_times'])>=3 and stamp-track['first_seen']>=.4:
                track['confirmed']=True
                self.events.append(dict(event='confirmed',id=key,time=stamp,pass_name=pass_name))
        # Unconfirmed one-frame clutter may expire; confirmed targets persist out of view.
        for key in list(self.tracks):
            if not self.tracks[key]['confirmed'] and stamp-self.tracks[key]['last_seen']>8.:
                del self.tracks[key]
        return assignments

    def snapshot(self,stamp):
        return [dict(t,visibility='visible' if stamp-t['last_seen']<1.5 else 'remembered',
                     confidence_note='heuristic uncertainty with floor; not calibrated probability')
                for t in self.tracks.values()]
