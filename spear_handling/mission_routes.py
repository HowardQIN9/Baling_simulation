"""Checked maneuvers for the known north-facing four-bale demo layout."""
import math
import numpy as np
from bale_autonomy.planning import integrate, connector, wrap


def route_cost(path):
    lengths=[math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:])]
    reverse=sum(d for d,p in zip(lengths,path[1:]) if p[3]<0)
    return sum(lengths)+.6*reverse


def segment(start,distance,curvature):
    count=max(1,math.ceil(abs(distance)/.10));direction=1 if distance>=0 else -1
    out=[(*start,direction)];p=start
    for _ in range(count):
        p=integrate(p,distance/count,curvature);out.append((*p,direction))
    return out


def local_alignment(start,goal,valid):
    for back in [1.5,2.,2.5,3.]:
        p=integrate(start,-back,0.)
        reverse=segment(start,-back,0.)
        forward=connector(p,goal,1,[],pose_validator=valid)
        if forward and all(valid(v[:3]) for v in reverse):
            return reverse+forward,dict(method='local_alignment',reverse_m=back)
    raise RuntimeError('No clear local alignment within 3 m; stop for operator')


def demo_route(start,goal,valid):
    candidates=[]
    def accept(path,method):
        if path and all(valid(p[:3]) for p in path):candidates.append((route_cost(path),path,method))
    # Shorter smooth lane changes; only use enough reverse distance to turn.
    for back in np.arange(0.,29.,2.):
        rear=integrate(start,-float(back),0.)
        prefix=segment(start,-float(back),0.) if back else []
        staging=(goal[0],goal[1]-2.5,goal[2])
        if prefix and not all(valid(p[:3]) for p in prefix):continue
        middle=connector(rear,staging,1,[],pose_validator=valid)
        if middle:
            tail=segment(staging,2.5,0.)
            accept(prefix+middle+tail,'smooth_lane_change')
    # Three-point quarter turns replace a long straight retreat where clear.
    side=1 if goal[0]>start[0] else -1
    if abs(goal[0]-start[0])>2:
        for radius in [5.8,6.5]:
            k=-side/radius
            for first_direction in [1,-1]:
                heading=0. if side*first_direction>0 else math.pi
                for lead in [0.,-2.,-4.,-6.]:
                    prefix=segment(start,lead,0.) if lead else []
                    p=prefix[-1][:3] if prefix else start
                    first=segment(p,wrap(heading-p[2])/k,k)
                    last_distance=wrap(goal[2]-heading)/k
                    zero=integrate(first[-1][:3],last_distance,k)
                    middle_distance=(goal[0]-zero[0])/math.cos(heading)
                    if first_direction*middle_distance<0:continue
                    middle=segment(first[-1][:3],middle_distance,0.)
                    last=segment(middle[-1][:3],last_distance,k)
                    end=last[-1][:3]
                    staging_y=min(end[1],goal[1]-2.5)
                    retreat=segment(end,staging_y-end[1],0.) if staging_y<end[1]-.001 else []
                    staging=(end[0],staging_y,goal[2])
                    tail=segment(staging,goal[1]-staging_y,0.)
                    accept(prefix+first+middle+last+retreat+tail,'three_point_turn')
    if not candidates:raise RuntimeError('No checked demo route; stop rather than attempt a large blind retreat')
    _,path,method=min(candidates,key=lambda item:item[0])
    return path,dict(method=method,candidates=len(candidates))
