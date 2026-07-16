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
#include <std_msgs/msg/float64.hpp>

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
    if (sdf->HasElement("accept_launch_once")) {
      accept_launch_once_ = sdf->Get<bool>("accept_launch_once");
    }
    if (sdf->HasElement("align_with_velocity")) {
      align_with_velocity_ = sdf->Get<bool>("align_with_velocity");
    }
    if (sdf->HasElement("align_min_speed_mps")) {
      align_min_speed_mps_ = sdf->Get<double>("align_min_speed_mps");
    }
    if (sdf->HasElement("angular_damping")) {
      angular_damping_ = std::max(0.0, sdf->Get<double>("angular_damping"));
    }
    if (sdf->HasElement("pitch_overload_topic")) {
      pitch_overload_topic_ = sdf->Get<std::string>("pitch_overload_topic");
    }
    if (sdf->HasElement("yaw_overload_topic")) {
      yaw_overload_topic_ = sdf->Get<std::string>("yaw_overload_topic");
    }
    if (sdf->HasElement("overload_mass_kg")) {
      overload_mass_kg_ = sdf->Get<double>("overload_mass_kg");
    }
    if (sdf->HasElement("max_overload_g")) {
      max_overload_g_ = std::abs(sdf->Get<double>("max_overload_g"));
    }
    if (sdf->HasElement("overload_command_timeout_sec")) {
      overload_command_timeout_sec_ =
        std::max(0.0, sdf->Get<double>("overload_command_timeout_sec"));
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
    pitch_overload_sub_ = ros_node_->create_subscription<std_msgs::msg::Float64>(
      pitch_overload_topic_,
      rclcpp::QoS(10),
      [this](std_msgs::msg::Float64::SharedPtr msg) {
        this->OnPitchOverload(msg);
      });
    yaw_overload_sub_ = ros_node_->create_subscription<std_msgs::msg::Float64>(
      yaw_overload_topic_,
      rclcpp::QoS(10),
      [this](std_msgs::msg::Float64::SharedPtr msg) {
        this->OnYawOverload(msg);
      });

    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {
        this->OnUpdate(info);
      });

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "Dart velocity plugin loaded for model [%s], link [%s], topic [%s], "
      "accept_launch_once=%s, align_with_velocity=%s, angular_damping=%.2f, "
      "overload topics=[%s, %s].",
      model_->GetName().c_str(), link_name_.c_str(), topic_name_.c_str(),
      accept_launch_once_ ? "true" : "false",
      align_with_velocity_ ? "true" : "false",
      angular_damping_,
      pitch_overload_topic_.c_str(), yaw_overload_topic_.c_str());
  }

private:
  double ClampOverload(double value) const
  {
    return std::max(-max_overload_g_, std::min(max_overload_g_, value));
  }

  void OnTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    ignition::math::Vector3d linear(msg->linear.x, msg->linear.y, msg->linear.z);
    ignition::math::Vector3d angular(msg->angular.x, msg->angular.y, msg->angular.z);
    const auto now = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(command_mutex_);
    if (accept_launch_once_ && launch_command_accepted_) {
      return;
    }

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
    launch_command_accepted_ = true;
    alignment_active_ = align_with_velocity_;
  }

  void OnPitchOverload(const std_msgs::msg::Float64::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    pitch_overload_g_ = ClampOverload(msg->data);
    last_overload_command_time_ = std::chrono::steady_clock::now();
    has_overload_command_ = true;
  }

  void OnYawOverload(const std_msgs::msg::Float64::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    yaw_overload_g_ = ClampOverload(msg->data);
    last_overload_command_time_ = std::chrono::steady_clock::now();
    has_overload_command_ = true;
  }

  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    double dt = 0.0;
    const double sim_time_sec = info.simTime.Double();
    if (has_last_update_time_) {
      dt = std::max(0.0, sim_time_sec - last_update_sim_time_sec_);
    }
    last_update_sim_time_sec_ = sim_time_sec;
    has_last_update_time_ = true;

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
    } else if (guidance_active_) {
      ApplyAngularDamping(dt);
    }

    if (guidance_active_) {
      ApplyOverloadForce();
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
    guidance_active_ = true;

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "Applied dart launch velocity: linear=(%.2f, %.2f, %.2f) m/s, "
      "angular=(%.2f, %.2f, %.2f) rad/s.",
      linear.X(), linear.Y(), linear.Z(),
      angular.X(), angular.Y(), angular.Z());
  }

  void ApplyAngularDamping(double dt)
  {
    if (angular_damping_ <= 0.0 || dt <= 0.0) {
      return;
    }

    const double scale = std::exp(-angular_damping_ * dt);
    const auto angular_velocity = link_->WorldAngularVel() * scale;
    model_->SetAngularVel(angular_velocity);
    link_->SetAngularVel(angular_velocity);
  }

  void ApplyOverloadForce()
  {
    double pitch_overload_g = 0.0;
    double yaw_overload_g = 0.0;

    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (
        overload_command_timeout_sec_ > 0.0 &&
        has_overload_command_ &&
        std::chrono::steady_clock::now() - last_overload_command_time_ >
        std::chrono::duration<double>(overload_command_timeout_sec_))
      {
        pitch_overload_g_ = 0.0;
        yaw_overload_g_ = 0.0;
        has_overload_command_ = false;
      }

      pitch_overload_g = pitch_overload_g_;
      yaw_overload_g = yaw_overload_g_;
    }

    if (std::abs(pitch_overload_g) < 1e-6 && std::abs(yaw_overload_g) < 1e-6) {
      return;
    }

    constexpr double standard_gravity = 9.80665;
    const ignition::math::Vector3d relative_force(
      0.0,
      overload_mass_kg_ * standard_gravity * yaw_overload_g,
      overload_mass_kg_ * standard_gravity * pitch_overload_g);
    link_->AddRelativeForce(relative_force);
  }

  void AlignPoseToVelocity()
  {
    const auto velocity = link_->WorldLinearVel();
    const double speed = velocity.Length();
    if (speed < align_min_speed_mps_ || speed < 1e-6) {
      return;
    }

    const auto current_pose = link_->WorldPose();
    const double horizontal_speed = std::hypot(velocity.X(), velocity.Y());
    const double yaw =
      horizontal_speed > 1e-6 ? std::atan2(velocity.Y(), velocity.X()) :
      current_pose.Rot().Yaw();
    const double pitch = -std::atan2(velocity.Z(), horizontal_speed);
    const double roll = current_pose.Rot().Roll();
    const ignition::math::Quaterniond rotation(roll, pitch, yaw);
    const ignition::math::Pose3d aligned_pose(current_pose.Pos(), rotation);

    model_->SetLinkWorldPose(aligned_pose, link_);

    const ignition::math::Vector3d roll_axis = velocity / speed;
    const auto angular_velocity = link_->WorldAngularVel();
    const double roll_rate =
      angular_velocity.X() * roll_axis.X() +
      angular_velocity.Y() * roll_axis.Y() +
      angular_velocity.Z() * roll_axis.Z();
    const ignition::math::Vector3d roll_angular_velocity = roll_axis * roll_rate;
    model_->SetLinearVel(velocity);
    link_->SetLinearVel(velocity);
    model_->SetAngularVel(roll_angular_velocity);
    link_->SetAngularVel(roll_angular_velocity);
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
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_overload_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_overload_sub_;

  std::mutex command_mutex_;
  ignition::math::Vector3d pending_linear_{0.0, 0.0, 0.0};
  ignition::math::Vector3d pending_angular_{0.0, 0.0, 0.0};
  ignition::math::Vector3d last_linear_{0.0, 0.0, 0.0};
  ignition::math::Vector3d last_angular_{0.0, 0.0, 0.0};
  std::chrono::steady_clock::time_point last_command_time_;
  std::chrono::steady_clock::time_point last_overload_command_time_;
  double pitch_overload_g_{0.0};
  double yaw_overload_g_{0.0};
  bool has_recent_command_{false};
  bool has_overload_command_{false};
  bool command_pending_{false};
  bool launch_command_accepted_{false};
  bool alignment_active_{false};
  bool guidance_active_{false};
  bool has_last_update_time_{false};

  std::string link_name_{"base_link"};
  std::string topic_name_{"/dart_projectile/launch_twist"};
  std::string pitch_overload_topic_{"/dart_launcher/pitch_overload_g"};
  std::string yaw_overload_topic_{"/dart_launcher/yaw_overload_g"};
  double duplicate_command_window_sec_{0.5};
  bool accept_launch_once_{true};
  bool align_with_velocity_{true};
  double align_min_speed_mps_{0.2};
  double angular_damping_{0.0};
  double last_update_sim_time_sec_{0.0};
  double overload_mass_kg_{0.05};
  double max_overload_g_{10.0};
  double overload_command_timeout_sec_{0.0};
};

}  // namespace dart_gazebo_plugins

GZ_REGISTER_MODEL_PLUGIN(dart_gazebo_plugins::DartProjectileVelocityPlugin)
