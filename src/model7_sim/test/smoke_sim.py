#!/usr/bin/env python3
"""Isolated headless integration check; never touches the user's Gazebo instance."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ['ROS_DOMAIN_ID']='89'
os.environ['GAZEBO_MASTER_URI']='http://127.0.0.1:11389'
os.environ['GAZEBO_MODEL_DATABASE_URI']=''
import rclpy
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from ament_index_python.packages import get_package_share_directory,get_package_prefix
share=Path(get_package_share_directory('model7_sim'))
source=Path(__file__).resolve().parents[1]
os.environ['GAZEBO_PLUGIN_PATH']=str(Path(get_package_prefix('model7_sim'))/'lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH','')
report={'configuration':'original_mount_fold90'}
with (source/'test/server.log').open('w') as log:
    server=subprocess.Popen(['gzserver','--verbose',str(share/'worlds/flat.world'),'-slibgazebo_ros_init.so','-slibgazebo_ros_factory.so'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    node=None
    try:
        rclpy.init();node=rclpy.create_node('model7_smoke')
        state={};odom=[]
        js=node.create_subscription(JointState,'/model7/joint_states',lambda m:state.update(zip(m.name,m.position)),10)
        od=node.create_subscription(Odometry,'/model7/odom',lambda m:odom.append(m),10)
        drive=node.create_publisher(Twist,'/model7/cmd_vel',1)
        fold=node.create_publisher(Float64MultiArray,'/model7/fold_command',1)
        def spin(seconds,cmd=None):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                assert server.poll() is None, f'gzserver exited {server.returncode}'
                if cmd is not None:drive.publish(cmd)
                rclpy.spin_once(node,timeout_sec=.02)
        client=node.create_client(SpawnEntity,'/spawn_entity')
        assert client.wait_for_service(timeout_sec=30),'spawn unavailable'
        req=SpawnEntity.Request();req.name='model7';req.initial_pose.position.z=.09;req.initial_pose.orientation.w=1.
        req.xml=(share/'urdf/model7.urdf').read_text().replace('package://model7_sim/',share.as_uri()+'/')
        future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=30)
        assert future.done() and future.result().success,'spawn failed'
        spin(3)
        assert len(state)==6 and len(odom)>20, f'missing state {state}, odom {len(odom)}'
        def pos():
            p=odom[-1].pose.pose.position;return (p.x,p.y,p.z)
        def yaw():
            q=odom[-1].pose.pose.orientation;return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        report['settled_position']=pos();print('Settled:',pos(),flush=True)
        assert -.01<pos()[2]<.03,'unfolded chassis should rest on its belly'
        start=pos();cmd=Twist();cmd.linear.x=.2;spin(1,cmd)
        report['unfolded_drive_drift']=math.dist(start,pos())
        assert report['unfolded_drive_drift']<.01,'unfolded drive must be blocked'
        drive.publish(Twist())
        msg=Float64MultiArray();msg.data=[math.pi/2,math.pi/2];fold.publish(msg);spin(8)
        actual=[state[n] for n in ('left_arm_joint','right_arm_joint')]
        report['wheel_mode_angles']=actual;report['wheel_mode_position']=pos()
        print('90-degree mode:',actual,pos(),flush=True)
        assert max(abs(x-math.pi/2) for x in actual)<.04,'90 degree fold failed'
        assert .16<pos()[2]<.22,'fold did not lift chassis onto vertical wheels'
        start=pos();msg=Twist();msg.linear.x=.12;spin(3,msg);drive.publish(Twist());spin(.5)
        report['forward_distance']=pos()[0]-start[0];print('Forward:',report['forward_distance'],flush=True)
        assert report['forward_distance']>.15,'did not move forward'
        start_yaw=yaw();msg=Twist();msg.angular.z=.6;spin(4,msg);drive.publish(Twist());spin(.6)
        report['turn_angle']=math.atan2(math.sin(yaw()-start_yaw),math.cos(yaw()-start_yaw));print('Turn:',report['turn_angle'],flush=True)
        assert report['turn_angle']>.25,'did not turn left'
        # Watchdog: no explicit stop after the last velocity sample.
        msg=Twist();msg.linear.x=.12;spin(1,msg);spin(1);start=pos();spin(1)
        report['watchdog_drift']=math.dist(start,pos());assert report['watchdog_drift']<.025,'watchdog did not stop drive'
        msg=Float64MultiArray();msg.data=[math.pi/6,math.pi/3];fold.publish(msg);spin(7)
        actual=[state[n] for n in ('left_arm_joint','right_arm_joint')]
        report['fold_angles']=actual;print('Fold:',actual,flush=True)
        assert max(abs(x-y) for x,y in zip(actual,msg.data))<.04,'fold tracking failed'
        cmd=Twist();cmd.linear.x=.2;spin(1,cmd);start=pos();spin(1,cmd)
        report['partial_fold_drive_drift']=math.dist(start,pos());assert report['partial_fold_drive_drift']<.025,'fold interlock failed'
        drive.publish(Twist());msg.data=[0.,0.];fold.publish(msg);spin(7)
        actual=[state[n] for n in ('left_arm_joint','right_arm_joint')];report['unfold_angles']=actual
        assert max(abs(x) for x in actual)<.04,'unfold failed'
        start=pos();cmd=Twist();cmd.linear.x=.1;spin(1,cmd)
        report['returned_unfolded_drift']=math.dist(start,pos())
        assert report['returned_unfolded_drift']<.01,'drive not inhibited after unfolding'
        drive.publish(Twist());msg.data=[math.pi/2,math.pi/2];fold.publish(msg);spin(8)
        start=pos();cmd=Twist();cmd.linear.x=.1;spin(2,cmd);drive.publish(Twist());spin(.5)
        report['post_refold_distance']=math.dist(start,pos());assert report['post_refold_distance']>.08,'drive did not resume at 90 degrees'
        report['result']='PASS';print(json.dumps(report,indent=2),flush=True)
    finally:
        (source/'test/result.json').write_text(json.dumps(report,indent=2)+'\n')
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        if server.poll() is None:
            os.killpg(server.pid,signal.SIGINT)
            try:server.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
