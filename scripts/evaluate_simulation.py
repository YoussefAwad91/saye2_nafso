#!/usr/bin/env python3
"""Bounded headless run and source-stamped evidence; never publishes robot feedback.

The simulator opens with time stopped, so the car stands still. It starts by itself when every
program has answered. With --hold it waits for words on standard input instead: start, stop, end.
Stop only stops time. A run stopped on the way is recorded, but it never counts as a pass.
"""
import argparse
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState, Range, Image
import hashlib
from std_msgs.msg import Bool, Int8, Float64, String
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from interfaces.msg import LaneInfo, ObstacleInfo
from rosidl_runtime_py.convert import message_to_ordereddict
import yaml

PROGRAMS=['/lane_controller_node','/mission_manager_node','/diff_drive_controller_node','/localization_node','/lane_detector_node',
          '/obstacle_detector_node','/sensor_noise_adapter','/ultrasonic_sim_adapter','/wheel_command_bridge_node']
EXTRA={'harsh':'/harsh_transport','sensors':'/camera_noise'}   # the one program only this kind of run has
REPLY_LIMIT_S=3.  # Longest wait for one program's settings before asking again.


def source_hashes():
    root=Path(__file__).resolve().parents[1]
    return {str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for part in ['scripts','src'] for f in (root/part).rglob('*')
            if f.is_file() and f.suffix in ('.py','.yaml','.sdf','.xacro','.xml') and '__pycache__' not in str(f)}


def programs(noisy):
    return PROGRAMS+([EXTRA[noisy]] if noisy in EXTRA else [])


def expected_settings(task,noisy,seed,extra=None,floor='plain'):
    """What every program should report: sim_params.yaml, the floor's file, the run's own file, then the launch options."""
    root=Path(__file__).resolve().parents[1]
    expected={}
    files=[root/'src/gazebo/config/sim_params.yaml']+([root/'src/gazebo/config/corridor_params.yaml'] if floor=='corridor' else [])+([Path(extra)] if extra else [])
    for text in [f.read_text() for f in files]:
        for name,part in (yaml.safe_load(text) or {}).items():
            expected.setdefault('/'+name.lstrip('/'),{}).update(part.get('ros__parameters') or {})
    expected.pop('/**',None)
    noise=dict(noisy=noisy!='false',harsh=noisy=='harsh',seed=int(seed))
    for name,values in {'/sensor_noise_adapter':dict(noise,all_sensors=noisy=='sensors'),'/ultrasonic_sim_adapter':noise,
                        '/mission_manager_node':dict(required_switches=2 if task==2 else 0)}.items():
        expected.setdefault(name,{}).update(values)
    if noisy in EXTRA:
        expected.setdefault(EXTRA[noisy],{}).update(seed=int(seed))
    if noisy=='harsh':
        expected['/wheel_command_bridge_node']['wheel_command_topic']='simulation/delayed_wheel_commands'
    return {name:expected.get(name,{}) for name in programs(noisy)}


def settings_problems(expected,reported):
    """One line per program that never answered and per value that differs."""
    problems=[]
    for name,values in expected.items():
        if name not in reported:
            problems.append(f'{name} did not report its settings'); continue
        for key,value in values.items():
            got=reported[name].get(key)
            number=isinstance(value,(int,float)) and not isinstance(value,bool) and isinstance(got,(int,float))
            if not (math.isclose(got,value,rel_tol=1e-9,abs_tol=1e-12) if number else got==value):
                problems.append(f'{name} {key}: expected {value}, reported {got}')
    return problems


class Clock:
    """Starts and stops simulated time. The car, the sensors and the programs' clocks stop together."""

    def __init__(self,log):
        self.log=log; self.process=None; self.waiting=[]; self.failed=False

    def ask(self,request):
        self.waiting.append([request,3])

    def busy(self):
        """Send the next request; repeat one Gazebo did not confirm. True while any is open."""
        if self.process is not None:
            if self.process.poll() is None:
                return True
            fine='data: true' in self.process.stdout.read()
            self.process=None
            self.waiting[0][1]-=1
            if fine:
                self.waiting.pop(0)
            elif self.waiting[0][1]==0:
                self.failed=True; self.waiting.pop(0)
        if self.waiting:
            self.process=subprocess.Popen(['gz','service','-s','/world/lane_world/control','--reqtype','gz.msgs.WorldControl',
                '--reptype','gz.msgs.Boolean','--timeout','3000','--req',self.waiting[0][0]],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=self.log,text=True)
        return self.process is not None


class Run:
    """opening -> ready -> driving <-> stopped. Nothing here can reach the driving programs."""
    STILL_MS=200          # simulated time shown before the start: gives the first picture, too short for the car to move
    OPENING_LIMIT_S=90.
    DRIVING_LIMIT_S=240.
    GAP_S=3.              # no new pose for this long while driving: time was stopped somewhere else
    SETTLE_S=2.           # poses may still arrive this long after time stops
    STEP_DONE_S=.5        # no new pose for this long: the short look has ended. A start before that is undone by its pause
    START_AGAIN_S=3.      # nothing moved this long after a start: ask again

    def __init__(self,node,clock,hold,now):
        self.node,self.clock,self.hold=node,clock,hold
        self.stops=0; self.driven=0.; self.last=self.begun=self.seen_at=now; self.looked=self.opened=None; self.seen=0; self.seen_at_start=-1
        self.change('opening',now)

    def change(self,state,now):
        self.state,self.since=state,now
        self.node.stream.write(json.dumps(dict(topic='evaluation/state',message=dict(state=state,stops=self.stops)))+'\n')
        self.node.stream.flush()

    def step(self,now,words=()):
        """Advance; return a reason to end the run, or None."""
        busy=self.clock.busy()
        passed,self.last=now-self.last,now
        moved=len(self.node.truth)>self.seen
        if moved:
            self.seen=len(self.node.truth)
            if self.state=='driving' and now-self.seen_at>self.GAP_S:
                self.stops+=1; self.change('driving',now)
            self.seen_at=now
        if self.clock.failed:
            return 'gazebo_did_not_answer'
        if 'end' in words:
            return 'interrupted'
        if self.state=='opening':
            if now-self.begun>self.OPENING_LIMIT_S:
                return 'programs_not_ready'
            if busy or not set(self.node.param_clients)<=set(self.node.resolved):
                return None
            if self.node.truth:
                if now-self.seen_at<self.STEP_DONE_S:
                    return None
                self.opened=now-self.begun; self.change('ready',now)
                if not self.hold:
                    self.start(now)
            elif self.looked is None or now-self.looked>3.:
                self.looked=now
                self.clock.ask(f'multi_step: {self.STILL_MS}, pause: true')
        elif self.state=='driving':
            self.driven+=passed
            if self.seen==self.seen_at_start and not busy and now-self.asked>self.START_AGAIN_S:
                self.clock.ask('pause: false'); self.asked=now
            if 'stop' in words:
                self.clock.ask('pause: true'); self.stops+=1; self.change('stopped',now)
            elif self.driven>self.DRIVING_LIMIT_S:
                return 'wall_timeout'
        elif 'start' in words:
            self.start(now)
        elif moved and now-self.since>self.SETTLE_S:   # the play button in Gazebo
            self.seen_at=now; self.seen_at_start=-1; self.change('driving',now)
        return None

    def start(self,now):
        self.clock.ask('pause: false'); self.seen_at=self.asked=now; self.seen_at_start=self.seen; self.change('driving',now)


def typed_words():
    """Words waiting on standard input. A closed input means the window is gone, so the run ends."""
    if not select.select([sys.stdin],[],[],0)[0]:
        return []
    return sys.stdin.readline().split() or ['end']


class Capture(Node):
    def __init__(self, stream, output, noisy='true'):
        super().__init__('simulation_evaluator')
        self.stream=stream
        self.output=output
        self.model_hash=None
        self.resolved={};self.param_request={};self.param_due={};self.param_log={}
        self.param_clients={name:AsyncParameterClient(self,name) for name in programs(noisy)}
        self.create_timer(1.,self.capture_parameters)
        self.create_subscription(String,"robot_description",self.model,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.truth=[]
        self.estimate=[]
        self.events=[]
        self.last={}
        self.start=time.monotonic()
        self.camera_stamps={'raw': [], 'forwarded': []}
        self.create_subscription(Image, "camera/image_raw", self.image, qos_profile_sensor_data)
        raw_topic='simulation/raw_camera' if noisy in EXTRA else 'camera/image_raw'
        self.create_subscription(Image,raw_topic,lambda msg:self.image(msg,'raw'),qos_profile_sensor_data)
        self.finished=False
        self.finish_time=None
        for topic,kind in [('evaluation/ground_truth',Odometry),('localization/odom',Odometry),
                           ('joint_states',JointState),('imu/data',Imu),('ultrasonic/range',Range),
                           ('lane_info',LaneInfo),('obstacle_info',ObstacleInfo),('cmd_vel',Twist),
                           ('wheel_commands/left',Float64),('wheel_commands/right',Float64),('mission_finished',Bool),('target_lane',Int8),('lane_change_active',Bool),('mission_stop',Bool)]:
            # The wheel and gyro readings are replayed later, so none may be lost while recording.
            keep=QoSProfile(depth=500) if topic in ('joint_states','imu/data') else qos_profile_sensor_data
            self.create_subscription(kind,topic,lambda msg,t=topic:self.record(t,msg),keep)

    def capture_parameters(self):
        """Ask every program for its settings; ask again when an answer takes over REPLY_LIMIT_S."""
        now=time.monotonic()
        for name,client in self.param_clients.items():
            if name in self.resolved:
                continue
            if not client.services_are_ready():
                self.parameter_note(name,'service not ready'); continue
            if now<self.param_due.get(name,0.):
                continue
            number=self.param_request.get(name,0)+1
            self.param_request[name]=number
            self.param_due[name]=now+REPLY_LIMIT_S
            self.parameter_note(name,'asked' if number==1 else f'asked again ({number})')
            client.list_parameters(callback=lambda f,n=name,c=client,k=number:self.parameter_names(n,c,k,f))

    def parameter_note(self,name,state):
        log=self.param_log.setdefault(name,[])
        if not log or log[-1][1]!=state:
            log.append((round(time.monotonic()-self.start,2),state))

    def parameter_reply(self,name,number,future):
        """The reply, or None when it failed or belongs to an earlier request."""
        if number!=self.param_request[name] or name in self.resolved:
            self.parameter_note(name,f'late reply to request {number} ignored'); return None
        if future.exception():
            self.parameter_note(name,f'request {number} failed: {future.exception()}'); return None
        return future.result()

    def parameter_names(self,name,client,number,future):
        reply=self.parameter_reply(name,number,future)
        if reply is not None:
            names=reply.result.names
            client.get_parameters(names,callback=lambda f,n=name,k=number,keys=names:self.parameter_values(n,k,keys,f))

    def parameter_values(self,name,number,names,future):
        reply=self.parameter_reply(name,number,future)
        if reply is None:
            return
        fields=['', 'bool_value', 'integer_value', 'double_value', 'string_value',
                'byte_array_value', 'bool_array_value', 'integer_array_value',
                'double_array_value', 'string_array_value']
        self.resolved[name]={key:message_to_ordereddict(value)[fields[value.type]] if value.type else None
                             for key,value in zip(names,reply.values)}
        self.parameter_note(name,'answered')

    def model(self,msg):
        self.model_hash=hashlib.sha256(msg.data.encode()).hexdigest()
        (self.output/"loaded-robot-description.urdf").write_text(msg.data)

    def image(self,msg,kind='forwarded'):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.camera_stamps[kind].append(stamp)
        topic='evaluation/raw_camera_stamp' if kind=='raw' else 'evaluation/camera_stamp'
        self.stream.write(json.dumps(dict(topic=topic,message=dict(header=message_to_ordereddict(msg.header))))+"\n")

    def record(self,topic,msg):
        self.stream.write(json.dumps(dict(topic=topic,message=message_to_ordereddict(msg)))+'\n')
        if topic in ('evaluation/ground_truth','localization/odom'):
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            (self.truth if topic.startswith('evaluation') else self.estimate).append((stamp,p.x,p.y,yaw))
        if topic in ('target_lane','lane_change_active','mission_stop','mission_finished'):
            if self.last.get(topic)!=msg.data:
                self.events.append(dict(topic=topic,value=msg.data,truth=self.truth[-1] if self.truth else None))
            self.last[topic]=msg.data
        if self.truth and self.estimate and self.estimate[-1][1]>=10.0435 and self.last.get('mission_finished'):
            if self.finish_time is None:
                self.finish_time=self.truth[-1][0]
            self.finished=self.truth[-1][0]-self.finish_time >= 1.


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--task',type=int,choices=[1,2],required=True)
    parser.add_argument('--noisy',choices=['true','false','harsh','sensors'],default='true')
    parser.add_argument('--seed',type=int,default=21)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--extra-params',type=Path)
    parser.add_argument('--fail-fast',action='store_true')
    parser.add_argument('--viewers',action='store_true',help='open Gazebo and RViz with the camera picture')
    parser.add_argument('--floor',choices=['plain','corridor'],default='plain',help='plain grey floor, or the real corridor')
    parser.add_argument('--hold',action='store_true',help='open with the car standing still and wait for start, stop or end on standard input')
    parser.add_argument('--sim-timeout',type=float,default=120.)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    name=f'task{args.task}-{args.noisy}-{args.seed}'
    os.environ['ROS_DOMAIN_ID']=os.environ.get('ROS_DOMAIN_ID','91')
    os.environ['GZ_PARTITION']=os.environ.get('GZ_PARTITION','auto21_upgrade')
    os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE',str(Path(__file__).resolve().parents[1]/'src/gazebo/config/fastdds.xml'))   # room for whole pictures
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with (args.output/(name+'-samples.jsonl')).open('w') as samples, (args.output/(name+'-launch.log')).open('w') as log:
        node=Capture(samples,args.output,args.noisy)
        command=['ros2','launch','gazebo','sim.launch.py',f'task:={args.task}',f'headless:={str(not args.viewers).lower()}',f'noisy:={args.noisy}',f'seed:={args.seed}',f'floor:={args.floor}','paused:=true','rviz:=false','camera:=false']
        if args.extra_params:
            command += [f'extra_params:={args.extra_params.resolve()}']
            (args.output/'effective-extra-params.yaml').write_text(args.extra_params.read_text())
        process=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        # RViz can hang or crash while closing. It only watches, so it runs beside the simulation and never counts in the result.
        rviz=None
        if args.viewers:
            # In WSL, draw RViz on the graphics card; on the processor it slows the car's camera down.
            drawing=dict(GALLIUM_DRIVER='d3d12') if Path('/dev/dxg').exists() else {}
            rviz=subprocess.Popen(['rviz2','-d',str(Path(__file__).resolve().parents[1]/'src/description/rviz/robot.rviz'),'--ros-args','-p','use_sim_time:=true'],
                env={**drawing,**os.environ},stdin=subprocess.DEVNULL,stdout=(args.output/'rviz.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
        run=Run(node,Clock(log),args.hold,time.monotonic())
        try:
            while True:
                rclpy.spin_once(node,timeout_sec=.05)
                reason=run.step(time.monotonic(),typed_words() if args.hold else ())
                if reason: break
                if process.poll() is not None:
                    reason='launch_exit'; break
                if node.finished:
                    reason='mission_finish'; break
                if args.fail_fast and node.truth:
                    from score_tuning import geometry
                    road,box,rear=geometry(node.truth[-1],args.task)
                    if road < -.001 or box <= 0:
                        reason='geometry_failure'; break
                if node.truth and node.truth[-1][0]>=args.sim_timeout:
                    reason='sim_timeout'; break
        except (KeyboardInterrupt,ExternalShutdownException):
            reason='interrupted'
        finally:
            if rviz and rviz.poll() is None:
                rviz.kill(); rviz.wait()
            if process.poll() is None:
                os.kill(process.pid,signal.SIGINT)
                try: process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try: process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL); process.wait()
            (args.output/"actual-resolved-params.json").write_text(json.dumps(node.resolved,indent=2))
            result=dict(command=command,reason=reason,floor=args.floor,stops=run.stops,opening_s=run.opened,wall_s=time.monotonic()-node.start,
                        truth_first=node.truth[0] if node.truth else None,
                        truth_last=node.truth[-1] if node.truth else None,
                        parameter_requests=node.param_log,
                        settings_problems=settings_problems(expected_settings(args.task,args.noisy,args.seed,args.extra_params,args.floor),node.resolved),
                        launch_exit=process.returncode,
                        camera_rates={k:dict(frames=len(v),first=v[0] if v else None,last=v[-1] if v else None,
                            simulation_fps=(len(v)-1)/(v[-1]-v[0]) if len(v)>1 and v[-1]>v[0] else None)
                            for k,v in node.camera_stamps.items()}, loaded_model_sha256=node.model_hash, extra_params=str(args.extra_params) if args.extra_params else None,
                        extra_params_contents=args.extra_params.read_text() if args.extra_params else None,
                        source_hashes=source_hashes(),
                        estimate_last=node.estimate[-1] if node.estimate else None,events=node.events)
            (args.output/(name+'-summary.json')).write_text(json.dumps(result,indent=2))
            print(json.dumps(result),flush=True)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    main()
