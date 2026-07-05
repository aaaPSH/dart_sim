#include <gazebo/common/Console.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>

#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <geometry_msgs/msg/twist.hpp>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

namespace dart_gazebo_plugins
{

class DartProjectileVelocityPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    if (!model_) {
      gzerr << "[DartProjectileVelocityPlugin] Load called without a model.\n";
      return;
    }

    if (sdf->HasElement("link_name")) {
      link_name_ = sdf->Get<std::string>("link_name");
    }
    if (sdf->HasElement("topic")) {
      topic_name_ = sdf->Get<std::string>("topic");
    }
    if (sdf->HasElement("duplicate_command_window_sec")) {
      duplicate_command_window_sec_ = sdf->Get<double>("duplicate_command_window_sec");
    }
    if (sdf->HasElement("align_with_velocity")) {
      align_with_velocity_ = sdf->Get<bool>("align_with_velocity");
    }
    if (sdf->HasElement("align_min_speed_mps")) {
      align_min_speed_mps_ = sdf->Get<double>("align_min_speed_mps");
    }

    link_ = model_->GetLink(link_name_);
    ros_node_ = gazebo_ros::Node::Get();
    if (!ros_node_) {
      gzerr << "[DartProjectileVelocityPlugin] Failed to create Gazebo ROS node.\n";
      return;
    }

    if (!link_) {
      RCLCPP_ERROR(
        ros_node_->get_logger(),
        "Dart velocity plugin could not find link [%s] in model [%s].",
        link_name_.c_str(), model_->GetName().c_str());
    }

    twist_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      topic_name_,
      rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        this->OnTwist(msg);
      });

    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo &) {
        this->OnUpdate();
      });

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "Dart velocity plugin loaded for model [%s], link [%s], topic [%s], "
      "align_with_velocity=%s.",
      model_->GetName().c_str(), link_name_.c_str(), topic_name_.c_str(),
      align_with_velocity_ ? "true" : "false");
  }

private:
  void OnTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    ignition::math::Vector3d linear(msg->linear.x, msg->linear.y, msg->linear.z);
    ignition::math::Vector3d angular(msg->angular.x, msg->angular.y, msg->angular.z);
    const auto now = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(command_mutex_);
    if (
      has_recent_command_ &&
      now - last_command_time_ < std::chrono::duration<double>(duplicate_command_window_sec_) &&
      VectorsClose(linear, last_linear_) &&
      VectorsClose(angular, last_angular_))
    {
      return;
    }

    last_command_time_ = now;
    last_linear_ = linear;
    last_angular_ = angular;
    has_recent_command_ = true;
    pending_linear_ = linear;
    pending_angular_ = angular;
    command_pending_ = true;
    alignment_active_ = align_with_velocity_;
  }

  void OnUpdate()
  {
    ignition::math::Vector3d linear;
    ignition::math::Vector3d angular;
    bool apply_command = false;

    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (command_pending_) {
        linear = pending_linear_;
        angular = pending_angular_;
        command_pending_ = false;
        apply_command = true;
      }
    }

    if (!EnsureLink()) {
      return;
    }

    if (apply_command) {
      ApplyLaunchVelocity(linear, angular);
    }

    if (alignment_active_) {
      AlignPoseToVelocity();
    }
  }

  bool EnsureLink()
  {
    if (!link_ && model_) {
      link_ = model_->GetLink(link_name_);
    }
    return link_ && model_;
  }

  void ApplyLaunchVelocity(
    const ignition::math::Vector3d & linear,
    const ignition::math::Vector3d & angular)
  {
    model_->SetLinearVel(linear);
    model_->SetAngularVel(angular);
    link_->SetLinearVel(linear);
    link_->SetAngularVel(angular);

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "Applied dart launch velocity: linear=(%.2f, %.2f, %.2f) m/s.",
      linear.X(), linear.Y(), linear.Z());
  }

  void AlignPoseToVelocity()
  {
    const auto velocity = link_->WorldLinearVel();
    if (velocity.Length() < align_min_speed_mps_) {
      return;
    }

    const auto current_pose = link_->WorldPose();
    const double horizontal_speed = std::hypot(velocity.X(), velocity.Y());
    const double yaw =
      horizontal_speed > 1e-6 ? std::atan2(velocity.Y(), velocity.X()) :
      current_pose.Rot().Yaw();
    const double pitch = -std::atan2(velocity.Z(), horizontal_speed);
    const ignition::math::Quaterniond rotation(0.0, pitch, yaw);
    const ignition::math::Pose3d aligned_pose(current_pose.Pos(), rotation);

    model_->SetLinkWorldPose(aligned_pose, link_);

    const ignition::math::Vector3d zero_angular_velocity(0.0, 0.0, 0.0);
    model_->SetLinearVel(velocity);
    link_->SetLinearVel(velocity);
    model_->SetAngularVel(zero_angular_velocity);
    link_->SetAngularVel(zero_angular_velocity);
  }

  bool VectorsClose(
    const ignition::math::Vector3d & lhs,
    const ignition::math::Vector3d & rhs) const
  {
    constexpr double tolerance = 1e-6;
    return
      std::abs(lhs.X() - rhs.X()) < tolerance &&
      std::abs(lhs.Y() - rhs.Y()) < tolerance &&
      std::abs(lhs.Z() - rhs.Z()) < tolerance;
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr link_;
  gazebo::event::ConnectionPtr update_connection_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;

  std::mutex command_mutex_;
  ignition::math::Vector3d pending_linear_{0.0, 0.0, 0.0};
  ignition::math::Vector3d pending_angular_{0.0, 0.0, 0.0};
  ignition::math::Vector3d last_linear_{0.0, 0.0, 0.0};
  ignition::math::Vector3d last_angular_{0.0, 0.0, 0.0};
  std::chrono::steady_clock::time_point last_command_time_;
  bool has_recent_command_{false};
  bool command_pending_{false};
  bool alignment_active_{false};

  std::string link_name_{"base_link"};
  std::string topic_name_{"/dart_projectile/launch_twist"};
  double duplicate_command_window_sec_{0.5};
  bool align_with_velocity_{true};
  double align_min_speed_mps_{0.2};
};

}  // namespace dart_gazebo_plugins

GZ_REGISTER_MODEL_PLUGIN(dart_gazebo_plugins::DartProjectileVelocityPlugin)
