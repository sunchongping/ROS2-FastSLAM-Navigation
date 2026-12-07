#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>

namespace model7 {
class FoldController : public gazebo::ModelPlugin {
  gazebo_ros::Node::SharedPtr node_;
  std::array<gazebo::physics::JointPtr, 2> arms_;
  gazebo::event::ConnectionPtr update_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr fold_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr drive_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr drive_pub_;
  std::mutex mutex_;
  std::array<double, 2> targets_{0., 0.};
  geometry_msgs::msg::Twist drive_;
  std::chrono::steady_clock::time_point command_time_{};
  double last_publish_ = -1.;
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node_ = gazebo_ros::Node::Get(sdf);
    arms_ = {model->GetJoint("left_arm_joint"), model->GetJoint("right_arm_joint")};
    if (!arms_[0] || !arms_[1]) {
      RCLCPP_ERROR(node_->get_logger(), "Missing Model-7 arm joints"); return;
    }
    drive_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("drive_cmd", 1);
    fold_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "fold_command", 1, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        if (msg->data.size() != 2 || !std::isfinite(msg->data[0]) || !std::isfinite(msg->data[1]) ||
            msg->data[0] < 0 || msg->data[1] < 0 || msg->data[0] > 1.5707963267948966 || msg->data[1] > 1.5707963267948966) {
          RCLCPP_WARN(node_->get_logger(), "fold_command requires [left,right] radians in [0,pi/2]"); return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        targets_ = {msg->data[0], msg->data[1]};
        drive_ = geometry_msgs::msg::Twist();
        command_time_ = {};
      });
    drive_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        drive_ = geometry_msgs::msg::Twist();
        if (std::isfinite(msg->linear.x) && std::isfinite(msg->angular.z)) {
          drive_.linear.x = std::clamp(msg->linear.x, -0.3, 0.3);
          drive_.angular.z = std::clamp(msg->angular.z, -1.0, 1.0);
        }
        command_time_ = std::chrono::steady_clock::now();
      });
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo &info) { Update(info.simTime.Double()); });
  }
  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    targets_ = {0., 0.}; drive_ = geometry_msgs::msg::Twist();
    command_time_ = {}; last_publish_ = -1.;
  }
  void Update(double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    bool wheel_mode = true;
    for (size_t i = 0; i < 2; ++i) {
      const double angle = arms_[i]->Position(0);
      // ODE velocity motor: bounded speed and torque, no teleporting joint poses.
      arms_[i]->SetParam("fmax", 0, 3.0);
      arms_[i]->SetParam("vel", 0, std::clamp(6.0 * (targets_[i] - angle), -0.35, 0.35));
      wheel_mode = wheel_mode && std::abs(targets_[i] - 1.5707963267948966) < 0.01
        && std::abs(angle - 1.5707963267948966) < 0.04;
    }
    if (now < last_publish_) last_publish_ = -1.;
    if (now - last_publish_ < 0.02) return;
    last_publish_ = now;
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - command_time_).count();
    drive_pub_->publish(wheel_mode && age < 0.5 ? drive_ : geometry_msgs::msg::Twist());
  }
};
GZ_REGISTER_MODEL_PLUGIN(FoldController)
}
