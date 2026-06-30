#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>

#include <librealsense2/rs.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

class T265PoseNode : public rclcpp::Node
{
public:
  T265PoseNode()
  : Node("t265_pose_node")
  {
    serial_no_ = declare_parameter<std::string>("serial_no", "");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/camera/odom/sample");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/camera/pose/sample");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_odom_frame");
    child_frame_id_ = declare_parameter<std::string>("child_frame_id", "camera_pose_frame");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 200.0);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 20);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic_, 20);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    rs2::config cfg;
    if (!serial_no_.empty()) {
      cfg.enable_device(serial_no_);
    }
    cfg.enable_stream(RS2_STREAM_POSE);

    try {
      profile_ = pipeline_.start(cfg);
      RCLCPP_INFO(get_logger(), "T265 pipeline started with librealsense 2.50. Publishing %s and %s", odom_topic_.c_str(), pose_topic_.c_str());
    } catch (const rs2::error & e) {
      RCLCPP_FATAL(get_logger(), "Failed to start T265 pipeline: %s", e.what());
      throw;
    }

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&T265PoseNode::poll, this));
  }

  ~T265PoseNode() override
  {
    try {
      pipeline_.stop();
    } catch (const rs2::error & e) {
      RCLCPP_WARN(get_logger(), "Ignoring librealsense stop error: %s", e.what());
    }
  }

private:
  void poll()
  {
    rs2::frameset frames;
    bool got_pose = false;
    try {
      while (pipeline_.poll_for_frames(&frames)) {
        rs2::pose_frame pose_frame = frames.first_or_default(RS2_STREAM_POSE);
        if (!pose_frame) {
          continue;
        }
        publish_pose(pose_frame.get_pose_data());
        got_pose = true;
      }
    } catch (const rs2::error & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "T265 poll error: %s", e.what());
    }

    if (!got_pose) {
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for T265 pose frames...");
    }
  }

  void publish_pose(const rs2_pose & data)
  {
    const auto stamp = now();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.position.x = data.translation.x;
    odom.pose.pose.position.y = data.translation.y;
    odom.pose.pose.position.z = data.translation.z;
    odom.pose.pose.orientation.x = data.rotation.x;
    odom.pose.pose.orientation.y = data.rotation.y;
    odom.pose.pose.orientation.z = data.rotation.z;
    odom.pose.pose.orientation.w = data.rotation.w;
    odom.twist.twist.linear.x = data.velocity.x;
    odom.twist.twist.linear.y = data.velocity.y;
    odom.twist.twist.linear.z = data.velocity.z;
    odom.twist.twist.angular.x = data.angular_velocity.x;
    odom.twist.twist.angular.y = data.angular_velocity.y;
    odom.twist.twist.angular.z = data.angular_velocity.z;
    odom_pub_->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    pose_pub_->publish(pose);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = child_frame_id_;
      tf.transform.translation.x = odom.pose.pose.position.x;
      tf.transform.translation.y = odom.pose.pose.position.y;
      tf.transform.translation.z = odom.pose.pose.position.z;
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "T265 pose OK tracker_conf=%u mapper_conf=%u p=[%.3f %.3f %.3f]",
      data.tracker_confidence, data.mapper_confidence,
      data.translation.x, data.translation.y, data.translation.z);
  }

  std::string serial_no_;
  std::string odom_topic_;
  std::string pose_topic_;
  std::string frame_id_;
  std::string child_frame_id_;
  bool publish_tf_;
  double publish_rate_hz_;

  rs2::pipeline pipeline_;
  rs2::pipeline_profile profile_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<T265PoseNode>());
  } catch (const std::exception & e) {
    std::cerr << "t265_pose_node fatal error: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
