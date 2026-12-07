#!/usr/bin/env python3
"""Check the actual installed launch, CLI and TF, isolated from normal simulations."""
import os
from pathlib import Path
import signal
import subprocess
import time
os.environ['ROS_DOMAIN_ID']='89'
os.environ['GAZEBO_MASTER_URI']='http://127.0.0.1:11389'
os.environ['GAZEBO_MODEL_DATABASE_URI']=''
import rclpy
from tf2_msgs.msg import TFMessage
root=Path(__file__).resolve().parents[1]
with (root/'test/launch.log').open('w') as log:
    launch=subprocess.Popen(['ros2','launch','model7_sim','sim.launch.py','gui:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('model7_launch_check');frames=set()
    sub=node.create_subscription(TFMessage,'/tf',lambda m:frames.update(t.child_frame_id for t in m.transforms),50)
    try:
        end=time.monotonic()+30
        while time.monotonic()<end:
            assert launch.poll() is None,'launch exited'
            rclpy.spin_once(node,timeout_sec=.1)
            if {'model7/base_link','model7/left_arm','model7/right_front_wheel'}.issubset(frames):break
        else:raise AssertionError(f'Missing expected TF: {frames}')
        for args in [['fold','--left','20','--right','40'],['unfold'],['fold','--left','90','--right','90'],['drive','--linear','0.1','--seconds','1'],['stop']]:
            result=subprocess.run(['ros2','run','model7_sim','control']+args,text=True,capture_output=True,timeout=30)
            print(args,result.stdout,result.stderr,flush=True)
            assert result.returncode==0,'CLI failed'
        print('PASS: installed launch spawns model; dynamic TF and fold/unfold/drive/stop CLI work.',flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()
        if launch.poll() is None:
            os.killpg(launch.pid,signal.SIGINT)
            try:launch.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGKILL);launch.wait()
