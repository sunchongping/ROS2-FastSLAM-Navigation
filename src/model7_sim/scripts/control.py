#!/usr/bin/env python3
"""Bounded driving and feedback-confirmed independent arm commands."""
import argparse
import math
import time
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

def main():
    p=argparse.ArgumentParser(description='Model-7 drive/fold; fold angles in degrees')
    sub=p.add_subparsers(dest='command',required=True)
    d=sub.add_parser('drive');d.add_argument('--linear',type=float,default=0.0);d.add_argument('--angular',type=float,default=0.0);d.add_argument('--seconds',type=float,default=3.0)
    f=sub.add_parser('fold');f.add_argument('--left',type=float,required=True);f.add_argument('--right',type=float,required=True)
    sub.add_parser('unfold');sub.add_parser('stop')
    a=p.parse_args()
    if a.command=='fold' and any(not math.isfinite(x) or not 0<=x<=90 for x in (a.left,a.right)):p.error('angles must be 0..90 degrees')
    if a.command=='drive' and (not all(math.isfinite(x) for x in (a.linear,a.angular,a.seconds)) or abs(a.linear)>.3 or abs(a.angular)>1 or not 0<a.seconds<=60):p.error('limits: |linear|<=0.3 m/s, |angular|<=1 rad/s, 0<seconds<=60')
    rclpy.init();node=rclpy.create_node('model7_control_cli')
    drive=node.create_publisher(Twist,'/model7/cmd_vel',1)
    fold=node.create_publisher(Float64MultiArray,'/model7/fold_command',1)
    state={}
    subscription=node.create_subscription(JointState,'/model7/joint_states',lambda m:state.update(zip(m.name,m.position)),10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    try:
        pub=fold if a.command in ('fold','unfold') else drive
        end=time.monotonic()+5
        while pub.get_subscription_count()==0 and time.monotonic()<end:spin(.1)
        if pub.get_subscription_count()==0:raise RuntimeError('Controller unavailable; start sim.launch.py first')
        if a.command in ('fold','unfold'):
            targets=[math.radians(a.left),math.radians(a.right)] if a.command=='fold' else [0.,0.]
            drive.publish(Twist());spin(.3)
            msg=Float64MultiArray();msg.data=targets;fold.publish(msg)
            end=time.monotonic()+20
            settled=0
            while time.monotonic()<end:
                spin(.1)
                actual=[state.get(n,float('inf')) for n in ('left_arm_joint','right_arm_joint')]
                settled=settled+1 if all(abs(x-y)<.025 for x,y in zip(actual,targets)) else 0
                if settled>=5:
                    print('Arms reached target (degrees):', [round(math.degrees(x),1) for x in actual]);break
            else:raise RuntimeError('Arms did not reach target within 20s; inspect contacts and joint_states')
        elif a.command=='drive':
            spin(.2)
            if any(abs(state.get(n,float('inf'))-math.pi/2)>.04 for n in ('left_arm_joint','right_arm_joint')):raise RuntimeError('Fold both arms to 90 degrees before driving')
            msg=Twist();msg.linear.x=a.linear;msg.angular.z=a.angular
            end=time.monotonic()+a.seconds
            while time.monotonic()<end:drive.publish(msg);spin(.05)
        else:drive.publish(Twist());spin(.2)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):drive.publish(Twist());spin(.05)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
