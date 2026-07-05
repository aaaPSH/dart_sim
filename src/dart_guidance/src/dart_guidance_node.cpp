#include <array>
#include <memory>
#include <sstream>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include "detector.hpp"
#include "guidance.hpp"

namespace dart_guidance_cpp
{

class DartGuidanceNode : public rclcpp::Node
{
public:
  DartGuidanceNode()
  : Node("dart_guidance")
  {
    declareParameters();
    loadParameters();

    detector_ = std::make_unique<GreenLightDetector>(
      green_h_low_,
      green_s_low_,
      green_v_low_,
      green_h_high_,
      green_s_high_,
      green_v_high_,
      detector_min_area_,
      detector_min_circularity_,
      detector_max_aspect_ratio_diff_,
      detector_fallback_min_area_,
      detector_median_kernel_);
    configureGuidance();

    pitch_pub_ = create_publisher<std_msgs::msg::Float64>(pitch_overload_topic_, 10);
    yaw_pub_ = create_publisher<std_msgs::msg::Float64>(yaw_overload_topic_, 10);
    target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("~/target_pixel", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 10);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_,
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        onImage(msg);
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_,
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        onImu(msg);
      });
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      gyro_topic_,
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        onGyro(msg);
      });

    publishZeroOverload();
    RCLCPP_INFO(
      get_logger(),
      "Dart C++ guidance ready. image=[%s], outputs=[%s, %s], yaw_output_sign=%.1f.",
      image_topic_.c_str(), pitch_overload_topic_.c_str(), yaw_overload_topic_.c_str(),
      yaw_output_sign_);
  }

private:
  void declareParameters()
  {
    declare_parameter("enable", true);
    declare_parameter("image_topic", "/dart_projectile/nose_camera/image_raw");
    declare_parameter("imu_topic", "/dart_projectile/imu/data");
    declare_parameter("gyro_topic", "/dart_projectile/gyro/data");
    declare_parameter("pitch_overload_topic", "/dart_launcher/pitch_overload_g");
    declare_parameter("yaw_overload_topic", "/dart_launcher/yaw_overload_g");
    declare_parameter("publish_zero_on_lost", true);
    declare_parameter("use_image_size_from_msg", true);
    declare_parameter("max_dt_sec", 0.2);
    declare_parameter("status_period_sec", 0.5);

    declare_parameter("image_width", 640);
    declare_parameter("image_height", 480);
    declare_parameter("fov_x_deg", 90.0);
    declare_parameter("fov_y_deg", 73.74);
    declare_parameter("navigation_ratio", 3.0);
    declare_parameter("closing_velocity", 15.0);
    declare_parameter("position_to_rate_gain", 0.0);
    declare_parameter("yaw_angle_control_gain", 0.0);
    declare_parameter("pitch_angle_control_gain", 0.0);
    declare_parameter("rate_filter_alpha", -1.0);
    declare_parameter("use_kalman_filter", true);
    declare_parameter("kalman_angle_variance", 0.05);
    declare_parameter("kalman_rate_variance", 1.0);
    declare_parameter("kalman_process_angle_variance", 0.0001);
    declare_parameter("kalman_process_rate_variance", 0.02);
    declare_parameter("kalman_measurement_angle_variance", 0.0025);
    declare_parameter("kalman_measurement_rate_variance", 10.0);
    declare_parameter("max_overload_g", 6.0);
    declare_parameter("roll_compensation", true);
    declare_parameter("roll_sign", 1.0);
    declare_parameter("convert_ros_gyro_to_guidance_body", true);
    declare_parameter("yaw_output_sign", -1.0);
    declare_parameter("pitch_output_sign", 1.0);

    declare_parameter("green_h_low", 45);
    declare_parameter("green_s_low", 80);
    declare_parameter("green_v_low", 120);
    declare_parameter("green_h_high", 85);
    declare_parameter("green_s_high", 255);
    declare_parameter("green_v_high", 255);
    declare_parameter("detector_min_area", 3.0);
    declare_parameter("detector_min_circularity", 0.2);
    declare_parameter("detector_max_aspect_ratio_diff", 0.8);
    declare_parameter("detector_fallback_min_area", 1.0);
    declare_parameter("detector_median_kernel", 1);
  }

  void loadParameters()
  {
    enable_ = get_parameter("enable").as_bool();
    image_topic_ = get_parameter("image_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    gyro_topic_ = get_parameter("gyro_topic").as_string();
    pitch_overload_topic_ = get_parameter("pitch_overload_topic").as_string();
    yaw_overload_topic_ = get_parameter("yaw_overload_topic").as_string();
    publish_zero_on_lost_ = get_parameter("publish_zero_on_lost").as_bool();
    use_image_size_from_msg_ = get_parameter("use_image_size_from_msg").as_bool();
    max_dt_sec_ = get_parameter("max_dt_sec").as_double();
    status_period_sec_ = get_parameter("status_period_sec").as_double();

    image_width_ = get_parameter("image_width").as_int();
    image_height_ = get_parameter("image_height").as_int();
    fov_x_deg_ = get_parameter("fov_x_deg").as_double();
    fov_y_deg_ = get_parameter("fov_y_deg").as_double();
    navigation_ratio_ = get_parameter("navigation_ratio").as_double();
    closing_velocity_ = get_parameter("closing_velocity").as_double();
    position_to_rate_gain_ = get_parameter("position_to_rate_gain").as_double();
    yaw_angle_control_gain_ = get_parameter("yaw_angle_control_gain").as_double();
    pitch_angle_control_gain_ = get_parameter("pitch_angle_control_gain").as_double();
    rate_filter_alpha_ = get_parameter("rate_filter_alpha").as_double();
    use_kalman_filter_ = get_parameter("use_kalman_filter").as_bool();
    kalman_angle_variance_ = get_parameter("kalman_angle_variance").as_double();
    kalman_rate_variance_ = get_parameter("kalman_rate_variance").as_double();
    kalman_process_angle_variance_ =
      get_parameter("kalman_process_angle_variance").as_double();
    kalman_process_rate_variance_ =
      get_parameter("kalman_process_rate_variance").as_double();
    kalman_measurement_angle_variance_ =
      get_parameter("kalman_measurement_angle_variance").as_double();
    kalman_measurement_rate_variance_ =
      get_parameter("kalman_measurement_rate_variance").as_double();
    max_overload_g_ = get_parameter("max_overload_g").as_double();
    roll_compensation_ = get_parameter("roll_compensation").as_bool();
    roll_sign_ = get_parameter("roll_sign").as_double();
    convert_ros_gyro_to_guidance_body_ =
      get_parameter("convert_ros_gyro_to_guidance_body").as_bool();
    yaw_output_sign_ = get_parameter("yaw_output_sign").as_double();
    pitch_output_sign_ = get_parameter("pitch_output_sign").as_double();

    green_h_low_ = static_cast<int>(get_parameter("green_h_low").as_int());
    green_s_low_ = static_cast<int>(get_parameter("green_s_low").as_int());
    green_v_low_ = static_cast<int>(get_parameter("green_v_low").as_int());
    green_h_high_ = static_cast<int>(get_parameter("green_h_high").as_int());
    green_s_high_ = static_cast<int>(get_parameter("green_s_high").as_int());
    green_v_high_ = static_cast<int>(get_parameter("green_v_high").as_int());
    detector_min_area_ = get_parameter("detector_min_area").as_double();
    detector_min_circularity_ = get_parameter("detector_min_circularity").as_double();
    detector_max_aspect_ratio_diff_ =
      get_parameter("detector_max_aspect_ratio_diff").as_double();
    detector_fallback_min_area_ =
      get_parameter("detector_fallback_min_area").as_double();
    detector_median_kernel_ =
      static_cast<int>(get_parameter("detector_median_kernel").as_int());
  }

  void configureGuidance()
  {
    guidance_.configure(
      image_width_,
      image_height_,
      fov_x_deg_,
      fov_y_deg_,
      navigation_ratio_,
      closing_velocity_,
      position_to_rate_gain_,
      yaw_angle_control_gain_,
      pitch_angle_control_gain_,
      max_overload_g_,
      roll_compensation_,
      roll_sign_,
      use_kalman_filter_,
      rate_filter_alpha_,
      kalman_angle_variance_,
      kalman_rate_variance_,
      kalman_process_angle_variance_,
      kalman_process_rate_variance_,
      kalman_measurement_angle_variance_,
      kalman_measurement_rate_variance_);
  }

  void onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    if (!quaternionLooksValid(*msg)) {
      return;
    }
    latest_roll_rad_ = quaternionToRoll(*msg);
    has_roll_ = true;
  }

  void onGyro(sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    if (convert_ros_gyro_to_guidance_body_) {
      latest_gyro_b_ = {
        msg->angular_velocity.x,
        -msg->angular_velocity.y,
        -msg->angular_velocity.z,
      };
    } else {
      latest_gyro_b_ = {
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z,
      };
    }
  }

  void onImage(sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (!enable_) {
      publishZeroOverload();
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
    } catch (const cv_bridge::Exception & exc) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Failed to convert camera image to RGB8: %s", exc.what());
      return;
    }

    if (use_image_size_from_msg_) {
      guidance_.updateCameraModel(
        static_cast<int>(msg->width),
        static_cast<int>(msg->height));
    }

    const double dt = imageDt(msg);
    const auto detection = detector_->detect(cv_ptr->image);
    if (!detection.detected) {
      guidance_.predictKalman(dt);
      if (publish_zero_on_lost_) {
        publishZeroOverload();
      }
      publishTargetPixel(msg, -1.0, -1.0, false);
      publishStatus(detection, guidance_.lostResult(), false);
      return;
    }

    const double roll_rad = has_roll_ ? latest_roll_rad_ : 0.0;
    const auto result = guidance_.update(
      detection.x,
      detection.y,
      dt,
      roll_rad,
      latest_gyro_b_);

    const double pitch_cmd_g = pitch_output_sign_ * result.pitch_overload_g;
    const double yaw_cmd_g = yaw_output_sign_ * result.yaw_overload_g;
    publishOverload(pitch_cmd_g, yaw_cmd_g);
    publishTargetPixel(msg, detection.x, detection.y, true);
    publishStatus(detection, result, true, pitch_cmd_g, yaw_cmd_g);
  }

  double imageDt(sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0) {
      stamp = now();
    }

    if (!has_last_image_time_) {
      last_image_time_ = stamp;
      has_last_image_time_ = true;
      return 0.0;
    }

    double dt = (stamp - last_image_time_).seconds();
    last_image_time_ = stamp;
    if (dt <= 0.0 || dt > max_dt_sec_) {
      guidance_.reset();
      return 0.0;
    }
    return dt;
  }

  void publishOverload(double pitch_g, double yaw_g)
  {
    std_msgs::msg::Float64 pitch_msg;
    std_msgs::msg::Float64 yaw_msg;
    pitch_msg.data = pitch_g;
    yaw_msg.data = yaw_g;
    pitch_pub_->publish(pitch_msg);
    yaw_pub_->publish(yaw_msg);
  }

  void publishZeroOverload()
  {
    publishOverload(0.0, 0.0);
  }

  void publishTargetPixel(
    sensor_msgs::msg::Image::ConstSharedPtr image_msg,
    double x,
    double y,
    bool detected)
  {
    geometry_msgs::msg::PointStamped msg;
    msg.header = image_msg->header;
    msg.point.x = x;
    msg.point.y = y;
    msg.point.z = detected ? 1.0 : 0.0;
    target_pub_->publish(msg);
  }

  void publishStatus(
    const DetectionResult & detection,
    const GuidanceResult & result,
    bool detected,
    double pitch_cmd_g = 0.0,
    double yaw_cmd_g = 0.0)
  {
    const auto stamp = now();
    if (has_last_status_time_ &&
      (stamp - last_status_time_).seconds() < status_period_sec_)
    {
      return;
    }
    last_status_time_ = stamp;
    has_last_status_time_ = true;

    std::ostringstream stream;
    if (!detected) {
      stream << "target lost, overload=(0.00, 0.00) g";
    } else {
      stream
        << "target=(" << detection.x << ", " << detection.y << "), area="
        << detection.area << ", los=(" << result.yaw_los_angle_rad << ", "
        << result.pitch_los_angle_rad << ") rad, overload=(pitch "
        << pitch_cmd_g << ", yaw " << yaw_cmd_g << ") g";
    }

    std_msgs::msg::String msg;
    msg.data = stream.str();
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
  }

  bool enable_{true};
  bool publish_zero_on_lost_{true};
  bool use_image_size_from_msg_{true};
  double max_dt_sec_{0.2};
  double status_period_sec_{0.5};
  std::string image_topic_;
  std::string imu_topic_;
  std::string gyro_topic_;
  std::string pitch_overload_topic_;
  std::string yaw_overload_topic_;

  int image_width_{640};
  int image_height_{480};
  double fov_x_deg_{90.0};
  double fov_y_deg_{73.74};
  double navigation_ratio_{3.0};
  double closing_velocity_{15.0};
  double position_to_rate_gain_{0.0};
  double yaw_angle_control_gain_{0.0};
  double pitch_angle_control_gain_{0.0};
  double rate_filter_alpha_{-1.0};
  bool use_kalman_filter_{true};
  double kalman_angle_variance_{0.05};
  double kalman_rate_variance_{1.0};
  double kalman_process_angle_variance_{0.0001};
  double kalman_process_rate_variance_{0.02};
  double kalman_measurement_angle_variance_{0.0025};
  double kalman_measurement_rate_variance_{10.0};
  double max_overload_g_{6.0};
  bool roll_compensation_{true};
  double roll_sign_{1.0};
  bool convert_ros_gyro_to_guidance_body_{true};
  double yaw_output_sign_{-1.0};
  double pitch_output_sign_{1.0};

  int green_h_low_{45};
  int green_s_low_{80};
  int green_v_low_{120};
  int green_h_high_{85};
  int green_s_high_{255};
  int green_v_high_{255};
  double detector_min_area_{3.0};
  double detector_min_circularity_{0.2};
  double detector_max_aspect_ratio_diff_{0.8};
  double detector_fallback_min_area_{1.0};
  int detector_median_kernel_{1};

  ProportionalGuidance guidance_;
  std::unique_ptr<GreenLightDetector> detector_;
  std::array<double, 3> latest_gyro_b_{0.0, 0.0, 0.0};
  double latest_roll_rad_{0.0};
  bool has_roll_{false};
  bool has_last_image_time_{false};
  rclcpp::Time last_image_time_;
  bool has_last_status_time_{false};
  rclcpp::Time last_status_time_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};

}  // namespace dart_guidance_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dart_guidance_cpp::DartGuidanceNode>());
  rclcpp::shutdown();
  return 0;
}
