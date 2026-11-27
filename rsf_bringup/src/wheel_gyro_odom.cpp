#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace rsf_bringup
{

class WheelGyroOdom : public rclcpp::Node
{
public:
  WheelGyroOdom()
  : Node("wheel_gyro_odom"),
    odom_frame_(declare_parameter<std::string>("odom_frame", "odom")),
    base_frame_(declare_parameter<std::string>("base_frame", "base_footprint")),
    publish_period_(declare_parameter<double>("publish_period", 0.01)),
    wheel_timeout_(declare_parameter<double>("wheel_timeout", 0.5)),
    still_time_(declare_parameter<double>("still_time", 2.0)),
    bias_time_constant_(declare_parameter<double>("bias_time_constant", 30.0)),
    rate_time_constant_(declare_parameter<double>("rate_time_constant", 0.1)),
    tf_broadcaster_(*this)
  {
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    wheel_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/icart/odom", 10, std::bind(&WheelGyroOdom::on_wheel, this, std::placeholders::_1));
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "/rsf/imu", rclcpp::SensorDataQoS().keep_last(2000),
      std::bind(&WheelGyroOdom::on_imu, this, std::placeholders::_1));
  }

private:
  void on_wheel(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    speed_ = msg->twist.twist.linear.x;
    wheel_still_ = std::fabs(speed_) < 1e-3 && std::fabs(msg->twist.twist.angular.z) < 1e-3;
    wheel_received_ = now();
    has_wheel_ = true;
  }

  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    const rclcpp::Time stamp(msg->header.stamp);
    const double dt = has_imu_ ? (stamp - imu_stamp_).seconds() : 0.0;
    imu_stamp_ = stamp;
    has_imu_ = true;
    if (dt <= 0.0 || dt > 0.5) {
      return;
    }
    const bool fresh = has_wheel_ && (now() - wheel_received_).seconds() < wheel_timeout_;
    const double speed = fresh ? speed_ : 0.0;
    const double rate = msg->angular_velocity.y;
    still_elapsed_ = fresh && wheel_still_ ? still_elapsed_ + dt : 0.0;
    if (still_elapsed_ > still_time_) {
      calibrated_ += dt;
      bias_ += dt / std::min(calibrated_, bias_time_constant_) * (rate - bias_);
    }
    yaw_ += (rate - bias_) * dt;
    x_ += speed * std::cos(yaw_) * dt;
    y_ += speed * std::sin(yaw_) * dt;
    rate_ += dt / (rate_time_constant_ + dt) * (rate - bias_ - rate_);
    if (has_published_ && (stamp - published_).seconds() < publish_period_) {
      return;
    }
    published_ = stamp;
    has_published_ = true;
    publish(msg->header.stamp, speed);
  }

  void publish(const builtin_interfaces::msg::Time & stamp, double speed)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    odom.twist.twist.linear.x = speed;
    odom.twist.twist.angular.z = rate_;
    odom_publisher_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_.sendTransform(transform);
  }

  std::string odom_frame_;
  std::string base_frame_;
  double publish_period_;
  double wheel_timeout_;
  double still_time_;
  double bias_time_constant_;
  double rate_time_constant_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Time wheel_received_;
  rclcpp::Time imu_stamp_;
  rclcpp::Time published_;
  bool has_wheel_ = false;
  bool has_imu_ = false;
  bool has_published_ = false;
  bool wheel_still_ = false;
  double speed_ = 0.0;
  double still_elapsed_ = 0.0;
  double calibrated_ = 0.0;
  double bias_ = 0.0;
  double rate_ = 0.0;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
};

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rsf_bringup::WheelGyroOdom>());
  rclcpp::shutdown();
  return 0;
}
