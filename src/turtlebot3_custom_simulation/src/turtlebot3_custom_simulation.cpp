// Copyright 2019 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Authors: Yoonseok Pyo, Ryan Shim

#include "turtlebot3_custom_simulation/turtlebot3_custom_simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tf2/LinearMath/Quaternion.h>

WheelOdometry::WheelOdometry() : Node("wheel_odometry")
{
  left_joint_ = declare_parameter<std::string>("left_joint", "wheel_left_joint");
  right_joint_ = declare_parameter<std::string>("right_joint", "wheel_right_joint");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "calc_odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  radius_ = declare_parameter<double>("wheels.radius", 0.033);
  separation_ = declare_parameter<double>("wheels.separation", 0.160);
  max_interval_ = declare_parameter<double>("max_sample_interval", 0.5);
  linear_variance_ = declare_parameter<double>("linear_velocity_variance", 0.0025);
  lateral_variance_ = declare_parameter<double>("lateral_velocity_variance", 0.0025);
  angular_variance_ = declare_parameter<double>("angular_velocity_variance", 0.01);
  for (double value : {radius_, separation_, max_interval_, linear_variance_,
                       lateral_variance_, angular_variance_}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("Wheel dimensions, sample interval and variances must be positive and finite");
    }
  }
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("wheel_odom", 10);
  joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::SensorDataQoS(),
    std::bind(&WheelOdometry::joint_callback, this, std::placeholders::_1));
  RCLCPP_INFO(get_logger(), "Wheel odometry uses measured joint positions, not cmd_vel");
}

void WheelOdometry::joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  auto position = [&](const std::string &name, double &out) {
    auto it = std::find(msg->name.begin(), msg->name.end(), name);
    if (it == msg->name.end()) {return false;}
    const auto index = static_cast<std::size_t>(it - msg->name.begin());
    if (index >= msg->position.size() || !std::isfinite(msg->position[index])) {return false;}
    out = msg->position[index];
    return true;
  };
  double left, right;
  if (!position(left_joint_, left) || !position(right_joint_, right)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Ignoring joint state: missing/non-finite wheel positions");
    return;
  }
  const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (stamp < 0) {return;}
  if (initialized_ && stamp == last_stamp_) {return;}
  const double dt = static_cast<double>(stamp - last_stamp_) * 1e-9;
  if (!initialized_ || dt < 0.0 || dt > max_interval_) {
    if (initialized_) {
      RCLCPP_WARN(get_logger(), "Wheel timestamp reset/gap: rebasing joint positions without integrating");
    }
    if (initialized_ && dt < 0.0) {x_ = y_ = yaw_ = 0.0;}
    initialized_ = true;
    last_stamp_ = stamp;
    last_left_ = left;
    last_right_ = right;
    return;
  }
  // Gazebo revolute wheel positions are continuous radians, not wrapped angles.
  const double dl = radius_ * (left - last_left_);
  const double dr = radius_ * (right - last_right_);
  const double ds = (dl + dr) * 0.5;
  const double dyaw = (dr - dl) / separation_;
  const double vx = ds / dt;
  const double wz = dyaw / dt;
  last_stamp_ = stamp;
  last_left_ = left;
  last_right_ = right;
  if (!std::isfinite(vx) || !std::isfinite(wz)) {return;}
  const double half = dyaw * 0.5;
  const double chord = ds * (std::abs(half) < 1e-9 ? 1.0 : std::sin(half) / half);
  x_ += chord * std::cos(yaw_ + half);
  y_ += chord * std::sin(yaw_ + half);
  yaw_ = std::atan2(std::sin(yaw_ + dyaw), std::cos(yaw_ + dyaw));

  nav_msgs::msg::Odometry odom;
  odom.header = msg->header;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw_);
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();
  odom.twist.twist.linear.x = vx;
  odom.twist.twist.angular.z = wz;
  // Pose is diagnostic only: EKF fuses velocities, avoiding double-counting encoders.
  for (int i = 0; i < 6; ++i) {
    odom.pose.covariance[i * 7] = 1e6;
    odom.twist.covariance[i * 7] = 1e6;
  }
  odom.twist.covariance[0] = linear_variance_;
  odom.twist.covariance[7] = lateral_variance_;
  odom.twist.covariance[35] = angular_variance_;
  odom_pub_->publish(odom);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelOdometry>());
  rclcpp::shutdown();
  return 0;
}
