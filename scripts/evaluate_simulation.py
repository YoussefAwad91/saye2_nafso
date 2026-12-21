#!/usr/bin/env python3
"""Bounded headless run and source-stamped evidence; never publishes robot feedback."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Bool, Int8
from interfaces.msg import LaneInfo, ObstacleInfo
from rosidl_runtime_py.convert import message_to_ordereddict


class Capture(Node):
    def __init__(self, stream):
        super().__init__('simulation_evaluator')
        self.stream=stream
        self.truth=[]
        self.estimate=[]
        self.events=[]
        self.last={}
        self.start=time.monotonic()
        self.finished=False
        self.finish_time=None
        for topic,kind in [('evaluation/ground_truth',Odometry),('localization/odom',Odometry),
                           ('joint_states',JointState),('imu/data',Imu),('ultrasonic/range',Range),
                           ('lane_info',LaneInfo),('obstacle_info',ObstacleInfo),('cmd_vel',Twist),
                           ('mission_finished',Bool),('target_lane',Int8),('lane_change_active',Bool),('mission_stop',Bool)]:
            self.create_subscription(kind,topic,lambda msg,t=topic:self.record(t,msg),qos_profile_sensor_data)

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
        if self.estimate and self.estimate[-1][1]>=10.0435 and self.last.get('mission_finished'):
            if self.finish_time is None:
                self.finish_time=self.truth[-1][0]
            self.finished=self.truth[-1][0]-self.finish_time >= 1.


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--task',type=int,choices=[1,2],required=True)
    parser.add_argument('--noisy',choices=['true','false'],default='true')
    parser.add_argument('--seed',type=int,default=21)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    name=f'task{args.task}-{args.noisy}-{args.seed}'
    os.environ['ROS_DOMAIN_ID']='91'
    os.environ['GZ_PARTITION']='auto21_upgrade'
    rclpy.init()
    with (args.output/(name+'-samples.jsonl')).open('w') as samples, (args.output/(name+'-launch.log')).open('w') as log:
        node=Capture(samples)
        command=['ros2','launch','gazebo','sim.launch.py',f'task:={args.task}','headless:=true',f'noisy:={args.noisy}',f'seed:={args.seed}']
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        reason='wall_timeout'
        try:
            while time.monotonic()-node.start < 150:
                rclpy.spin_once(node,timeout_sec=.05)
                if process.poll() is not None:
                    reason='launch_exit'; break
                if node.finished:
                    reason='mission_finish'; break
                if node.truth and node.truth[-1][0]>=75:
                    reason='sim_timeout'; break
        finally:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try: process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try: process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL); process.wait()
            result=dict(command=command,reason=reason,wall_s=time.monotonic()-node.start,
                        truth_first=node.truth[0] if node.truth else None,
                        truth_last=node.truth[-1] if node.truth else None,
                        estimate_last=node.estimate[-1] if node.estimate else None,events=node.events)
            (args.output/(name+'-summary.json')).write_text(json.dumps(result,indent=2))
            print(json.dumps(result),flush=True)
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
