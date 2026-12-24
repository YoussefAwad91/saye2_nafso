"""Exercise actual callbacks with a controlled simulated clock, without DDS timing."""
import itertools
from types import SimpleNamespace
import numpy as np
from sensor_msgs.msg import Imu, JointState
from localization.localization_node import LocalizationNode


def node(position_from='filter'):
    n=object.__new__(LocalizationNode)
    n.cfg=dict(initial_x=.15,initial_y=0.,initial_yaw=0.,sensor_timeout_sec=.3,
               wheel_radius_m=.0435,wheel_track_m=.177,encoder_cpr=453.2,
               left_wheel_joint='left_wheel_joint',right_wheel_joint='right_wheel_joint',
               odom_frame='odom',base_frame='localization/base_link',
               position_from=position_from,predict_to_now=False)
    clock=SimpleNamespace(time=0.)
    n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(clock.time*1e9)))
    n.get_logger=lambda:SimpleNamespace(error=lambda text:None,info=lambda text:None)
    n.last_clock=0.; n.sequence=itertools.count(); n.reset(); n.gyro_bias=0.
    n.messages=[]
    n.pub=SimpleNamespace(publish=n.messages.append)
    n.tf=SimpleNamespace(sendTransform=lambda msg:None)
    return n,clock


def wheel(t):
    m=JointState(); m.header.stamp.sec=int(t); m.header.stamp.nanosec=round((t-int(t))*1e9)
    m.name=['left_wheel_joint','right_wheel_joint']; m.velocity=[5.,5.]
    return m


def gyro(t):
    m=Imu(); m.header=wheel(t).header; m.angular_velocity.z=.02
    m.angular_velocity_covariance[8]=1e-6
    return m


def test_equal_stamps_both_arrival_orders_and_duplicates():
    results=[]
    for order in [('gyro','wheel'),('wheel','gyro')]:
        n,c=node(); c.time=.04
        for stream in order: n.enqueue(gyro(0) if stream=='gyro' else wheel(0),stream)
        n.publish()
        assert n.last=={'wheel':0.,'gyro':0.}
        before=n.filter.P.copy()
        n.enqueue(wheel(0),'wheel'); n.enqueue(gyro(0),'gyro'); n.publish()
        assert np.array_equal(before,n.filter.P)
        results.append(n.filter.state.copy())
    # Scalar rate corrections commute at the same timestamp.
    assert np.allclose(results[0],results[1])


def test_stale_future_delayed_gyro_invalid_and_real_clock_reset():
    n,c=node(); c.time=.05
    n.enqueue(wheel(0),'wheel'); n.enqueue(gyro(0),'gyro'); n.publish()
    before=n.last.copy()
    n.enqueue(gyro(1),'gyro'); n.publish()
    assert n.last==before
    for covariance in [float('nan'),float('inf'),-1.]:
        m=gyro(.01); m.angular_velocity_covariance[8]=covariance; n.imu(m)
        assert n.last==before
    c.time=.4; n.messages.clear(); n.publish(); assert not n.messages
    c.time=1.; n.enqueue(wheel(.99),'wheel'); c.time=1.04; n.publish()
    assert n.invalid and n.filter.state[0]==.15
    c.time=0.; n.publish()
    assert not n.invalid and n.last=={'wheel':None,'gyro':None}


def test_asynchronous_prediction_uses_each_sample_once():
    n,c=node()
    for i in range(1,21):
        t=i*.01; c.time=t
        n.enqueue(gyro(t),'gyro')
        if i%2==0: n.enqueue(wheel(t),'wheel')
        n.publish()
    assert n.last['wheel']>.1 and n.last['gyro']>.1
    assert n.filter.state[0]>.17
    before=n.filter.time
    c.time=.21; n.enqueue(wheel(.08),'wheel'); n.publish()
    assert n.filter.time>=before and n.last['wheel']>.1


def test_stationary_bias_calibration_gates_output_and_rejects_duplicates():
    n,c=node(); n.gyro_bias=None
    for i in range(50):
        c.time=i*.01
        m=gyro(c.time); m.angular_velocity.z=.003
        n.imu(m)
        n.imu(m)
        if i<49: assert n.last['gyro'] is None
    assert abs(n.gyro_bias-.003)<1e-12
    assert len(n.gyro_calibration)==50
    assert abs(n.filter.state[3])<1e-9


def test_wheels_only_works_without_a_gyro():
    turns=[]
    for choice in ('filter','wheels'):
        n,c=node(choice)
        for i in range(20):
            c.time=.04+.02*i
            n.enqueue(wheel(.02*i),'wheel')
            if choice=='filter': n.enqueue(gyro(.02*i),'gyro')
            n.publish()
        turns.append(n.filter.state[2])
        assert n.messages
    assert turns[0]>.005 and turns[1]==0.
    n,c=node('filter'); c.time=.04
    n.enqueue(wheel(0),'wheel'); n.publish()
    assert not n.messages       # with the filter, no gyro still means no position


def test_estimate_can_be_moved_forward_to_now():
    x=[]
    for ahead in (False,True):
        n,c=node('wheels'); n.cfg['predict_to_now']=ahead
        for i in range(4):
            c.time=.04+.1*i; n.enqueue(wheel(.1*i),'wheel'); n.publish()
        c.time=.44; n.publish()
        out=n.messages[-1]
        x.append(out.pose.pose.position.x)
        assert abs(out.header.stamp.sec+out.header.stamp.nanosec*1e-9-(.44 if ahead else .3))<1e-6
        assert abs(n.filter.time-.3)<1e-9       # the filter itself still waits for the readings
    assert abs(x[1]-x[0]-.14*5*.0435)<1e-6
