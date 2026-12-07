"""Integration check with synthetic sensor feedback in a private ROS domain.
Run after sourcing install/setup.bash; starts/stops only its own wheel/EKF nodes.
No Gazebo or SLAM nodes are needed. No commands reach the user's robot/domain.
"""
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

# Must be set before initializing any DDS participants.
os.environ['ROS_DOMAIN_ID'] = '186'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import StaticTransformBroadcaster
from tf2_msgs.msg import TFMessage


def main():
    processes = []
    with tempfile.TemporaryDirectory(prefix='wheel_imu_test_') as tmp:
        logs = open(Path(tmp) / 'nodes.log', 'w+')
        try:
            processes.append(subprocess.Popen([
                'ros2', 'launch', 'turtlebot3_custom_simulation',
                'wheel_imu_odometry.launch.py', 'use_sim_time:=false'],
                stdout=logs, stderr=subprocess.STDOUT, start_new_session=True))
            rclpy.init()
            n = Node('wheel_imu_integration_test')
            joints = n.create_publisher(JointState, '/joint_states', 10)
            imu = n.create_publisher(Imu, '/imu', 10)
            cmd = n.create_publisher(Twist, '/cmd_vel', 10)
            wheels, fused, transforms = [], [], []
            n.create_subscription(Odometry, '/wheel_odom', wheels.append, 100)
            n.create_subscription(Odometry, '/calc_odom', fused.append, 100)
            n.create_subscription(TFMessage, '/tf', transforms.append, 100)
            broadcaster = StaticTransformBroadcaster(n)
            tf = TransformStamped()
            tf.header.stamp = n.get_clock().now().to_msg()
            tf.header.frame_id = 'base_footprint'
            tf.child_frame_id = 'imu_link'
            tf.transform.rotation.w = 1.0
            broadcaster.sendTransform(tf)
            deadline = time.monotonic() + 15
            while (joints.get_subscription_count() < 1 or imu.get_subscription_count() < 1) and time.monotonic() < deadline:
                rclpy.spin_once(n, timeout_sec=0.1)
            assert joints.get_subscription_count() == 1, 'Wheel subscriber missing'
            assert imu.get_subscription_count() == 1, 'EKF IMU subscriber missing'
            left = right = 10.0  # Non-zero first encoder position must not move the robot.
            last_stamp = None

            def run(seconds, speed=0.0, yaw_rate=0.0, command=0.0):
                nonlocal left, right, last_stamp
                start = previous = time.monotonic()
                while time.monotonic() - start < seconds:
                    now = time.monotonic()
                    dt = now - previous
                    previous = now
                    left += speed * dt / 0.033
                    right += speed * dt / 0.033
                    stamp = n.get_clock().now().to_msg()
                    last_stamp = stamp
                    j = JointState()
                    j.header.stamp = stamp
                    # Reordered arrays verify that wheel names, not indices, are used.
                    j.name = ['wheel_right_joint', 'irrelevant', 'wheel_left_joint']
                    j.position = [right, 0.0, left]
                    joints.publish(j)
                    m = Imu()
                    m.header.stamp = stamp
                    m.header.frame_id = 'imu_link'
                    m.orientation_covariance[0] = -1.0
                    m.angular_velocity.z = yaw_rate
                    m.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
                    imu.publish(m)
                    c = Twist()
                    c.linear.x = command
                    cmd.publish(c)
                    for _ in range(5):
                        rclpy.spin_once(n, timeout_sec=0.002)
                    time.sleep(0.02)

            run(2.0, command=0.2)
            assert wheels and fused, 'No wheel or fused odometry'
            assert abs(wheels[-1].pose.pose.position.x) < 1e-9
            assert abs(fused[-1].pose.pose.position.x) < 0.002, 'cmd_vel moved the estimate despite locked wheels'
            assert n.count_publishers('/calc_odom') == 1
            print('PASS: non-zero encoder baseline, reordered joints, locked wheels + forward command')
            start_x = fused[-1].pose.pose.position.x
            run(2.0, speed=0.1)
            assert 0.15 < fused[-1].pose.pose.position.x - start_x < 0.25
            assert abs(wheels[-1].twist.twist.linear.x - 0.1) < 0.02
            run(1.0)
            assert abs(fused[-1].twist.twist.linear.x) < 0.01
            print('PASS: measured forward movement and stop')
            run(1.5, yaw_rate=0.3)
            assert abs(fused[-1].twist.twist.angular.z - 0.3) < 0.03
            q = fused[-1].pose.pose.orientation
            assert 0.3 < 2 * math.atan2(q.z, q.w) < 0.6, 'IMU not affecting yaw'
            assert fused[-1].header.frame_id == 'calc_odom'
            assert fused[-1].child_frame_id == 'calc_base_footprint'
            assert any(t.child_frame_id == 'calc_base_footprint' and t.header.frame_id == 'calc_odom'
                       for packet in transforms for t in packet.transforms)
            assert not any(t.child_frame_id == 'base_footprint'
                           for packet in transforms for t in packet.transforms)
            print('PASS: IMU-only rotation and independent estimate TF branch')
            # Bad samples and duplicate timestamps must not emit new wheel odometry.
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.01)
            count = len(wheels)
            for names, values in [(['missing'], [1.0]),
                                  (['wheel_left_joint', 'wheel_right_joint'], [float('nan'), 0.0]),
                                  (['wheel_left_joint', 'wheel_right_joint'], [left, right])]:
                j = JointState()
                j.header.stamp = last_stamp
                j.name, j.position = names, values
                joints.publish(j)
                for _ in range(10):
                    rclpy.spin_once(n, timeout_sec=0.01)
            assert len(wheels) == count
            print('PASS: malformed/NaN/duplicate samples ignored')
            # A backwards sensor timestamp resets the encoder baseline, without a jump.
            j = JointState()
            j.name = ['wheel_left_joint', 'wheel_right_joint']
            j.position = [0.0, 0.0]
            j.header.stamp.sec = 1
            joints.publish(j)
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.01)
            assert len(wheels) == count
            j.header.stamp.nanosec = 100_000_000
            j.position = [1.0, 1.0]
            joints.publish(j)
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.01)
            assert len(wheels) == count + 1
            assert abs(wheels[-1].pose.pose.position.x - 0.033) < 1e-8
            # A long gap rebaselines rather than integrating arbitrary travel.
            count = len(wheels)
            j.header.stamp.sec = 3
            j.position = [100.0, 100.0]
            joints.publish(j)
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.01)
            assert len(wheels) == count
            print('PASS: timestamp rewind and long-gap rebasing')
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            logs.flush()
            logs.seek(0)
            print(logs.read())
            raise
        finally:
            for proc in processes:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGTERM)
                        proc.wait(timeout=5)
            logs.close()


if __name__ == '__main__':
    main()
