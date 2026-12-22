#!/usr/bin/env python3
"""Offline metrics from evaluator logs; conservative whole-envelope clearance."""
import bisect
import json
import math
from pathlib import Path
import sys

from run_data import robot_config


def rectangle(x,y,yaw,rear,front,halfwidth):
    c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in [(-rear,-halfwidth),(front,-halfwidth),(front,halfwidth),(-rear,halfwidth)]]


def separation(a,b):
    gaps=[]
    for shape in (a,b):
        for p,q in zip(shape,shape[1:]+shape[:1]):
            nx,ny=-(q[1]-p[1]),q[0]-p[0]
            norm=math.hypot(nx,ny)
            ap=[(x*nx+y*ny)/norm for x,y in a]
            bp=[(x*nx+y*ny)/norm for x,y in b]
            gaps.append(max(min(bp)-max(ap),min(ap)-max(bp)))
    return max(gaps)


def pose(msg):
    p,q=msg['pose']['pose']['position'],msg['pose']['pose']['orientation']
    h=msg['header']['stamp']
    return (h['sec']+h['nanosec']*1e-9,p['x'],p['y'],math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2)))


def summarize(path):
    cfg=robot_config(); radius,track=cfg['radius'],cfg['track']
    truth=[]; estimate=[]; wheels=[]; lane_errors=[]; speeds=[]; active=False
    for line in path.open():
        row=json.loads(line); t,m=row['topic'],row['message']
        if t=='evaluation/ground_truth': truth.append(pose(m))
        elif t=='localization/odom':
            estimate.append(pose(m)); speeds.append(m['twist']['twist']['linear']['x'])
        elif t=='joint_states':
            h=m['header']['stamp']; rates=dict(zip(m['name'],m['velocity']))
            wheels.append((h['sec']+h['nanosec']*1e-9,rates['left_wheel_joint'],rates['right_wheel_joint']))
        elif t=='lane_change_active': active=m['data']
        elif t=='lane_info' and m['lane_detected'] and not active:
            lane_errors.append(m['lateral_offset'])
    if not truth:
        return {'error':'no truth samples'}
    task=2 if 'task2' in path.name else 1
    halfroad=.4 if task==2 else .2
    obstacle=[rectangle(x,y,0,.1,.1,.1) for x,y in [(4,-.2),(8,.2)]] if task==2 else []
    road=1e9; obstacle_gap=1e9; touches=0; previous=set()
    for stamp,x,y,yaw in truth:
        polygon=rectangle(x,y,yaw,cfg['rear'],cfg['front'],cfg['half_width'])
        road=min(road,halfroad-.01-max(abs(v[1]) for v in polygon))
        for box in obstacle: obstacle_gap=min(obstacle_gap,separation(polygon,box))
        current=set()
        for side in (-1,1):
            # Conservative full wheel projection; actual tire contact patch is unmeasured.
            cx=x-math.sin(yaw)*side*track/2; cy=y+math.cos(yaw)*side*track/2
            tire=rectangle(cx,cy,yaw,radius,radius,.015)
            for boundary in ([-.4,0,.4] if task==2 else [-.2,.2]):
                if min(v[1] for v in tire)<=boundary+.01 and max(v[1] for v in tire)>=boundary-.01:
                    current.add((side,boundary))
        touches+=len(current-previous); previous=current
    times=[v[0] for v in truth]
    def error(samples):
        es=[]; ys=[]
        for stamp,x,y,yaw in samples:
            j=bisect.bisect_left(times,stamp)
            if j==0 or j==len(truth): continue
            a,b=truth[j-1],truth[j]; u=(stamp-a[0])/(b[0]-a[0])
            tx=a[1]+u*(b[1]-a[1]); ty=a[2]+u*(b[2]-a[2])
            tyaw=a[3]+u*math.atan2(math.sin(b[3]-a[3]),math.cos(b[3]-a[3]))
            es.append((x-tx)**2+(y-ty)**2); ys.append(math.atan2(math.sin(yaw-tyaw),math.cos(yaw-tyaw))**2)
        return {'position_rmse_m':math.sqrt(sum(es)/len(es)) if es else None,'yaw_rmse_rad':math.sqrt(sum(ys)/len(ys)) if ys else None}
    dead=[]; x,y,yaw=.15,(-.2 if task==2 else 0.),0.
    previous=None
    for stamp,left,right in wheels:
        if previous is not None:
            dt=stamp-previous[0]; v=radius*(previous[1]+previous[2])/2; w=radius*(previous[2]-previous[1])/track
            x+=v*dt*math.cos(yaw+w*dt/2); y+=v*dt*math.sin(yaw+w*dt/2); yaw+=w*dt
        dead.append((stamp,x,y,yaw)); previous=(stamp,left,right)
    result={'truth_final':truth[-1],'minimum_outer_tape_envelope_clearance_m':road,
            'minimum_obstacle_separating_axis_gap_m':obstacle_gap if obstacle else None,
            'conservative_wheel_tape_entry_events':touches,
            'fused_error':error(estimate),'same_samples_wheel_only_error':error(dead),
            'camera_following_lateral_rmse_m':math.sqrt(sum(e*e for e in lane_errors)/len(lane_errors)) if lane_errors else None,
            'notes':'Conservative rectangular whole-envelope bound includes tentative solid bracket. Positive SAT gap proves separation; nonpositive indicates envelope overlap. Wheel tape counts use whole projected tire, not a measured contact patch. Position errors use common declared spawn and interpolated truth; no fitted alignment.'}
    path.with_name(path.name.replace('-samples.jsonl','-metrics.json')).write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    for name in sys.argv[1:]:
        path=Path(name)
        print(path.name,json.dumps(summarize(path)),flush=True)
