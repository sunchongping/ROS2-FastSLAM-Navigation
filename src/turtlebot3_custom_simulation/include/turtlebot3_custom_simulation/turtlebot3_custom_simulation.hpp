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

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <string>

// Wheel measurements only. No command-velocity integration and no TF publisher.
class WheelOdometry : public rclcpp::Node
{
public:
  WheelOdometry();

private:
  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  std::string left_joint_, right_joint_, odom_frame_, base_frame_;
  double radius_, separation_, max_interval_, linear_variance_, lateral_variance_, angular_variance_;
  double last_left_{0.0}, last_right_{0.0}, x_{0.0}, y_{0.0}, yaw_{0.0};
  int64_t last_stamp_{0};
  bool initialized_{false};
};
