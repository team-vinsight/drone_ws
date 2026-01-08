#ifndef __RGBD_SLAM_NODE_HPP__
#define __RGBD_SLAM_NODE_HPP__

#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "System.h"
#include "utility.hpp"

class RgbdSlamNode : public rclcpp::Node {
public:
  using ImageMsg = sensor_msgs::msg::Image;

  explicit RgbdSlamNode(ORB_SLAM3::System *pSLAM);
  ~RgbdSlamNode();

private:
  // Callback signature MUST use ConstSharedPtr& for ROS2 message_filters
  void GrabRGBD(const ImageMsg::ConstSharedPtr &msgRGB,
                const ImageMsg::ConstSharedPtr &msgD);

  using ApproxSyncPolicy =
      message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg>;

  ORB_SLAM3::System *m_SLAM;

  // Subscribers
  message_filters::Subscriber<ImageMsg> rgb_sub_;
  message_filters::Subscriber<ImageMsg> depth_sub_;
  std::shared_ptr<message_filters::Synchronizer<ApproxSyncPolicy>>
      syncApproximate_;

  // Pose publisher: /orbslam3/pose
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;

  // Odometry publisher: /odom
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // TF Broadcaster
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif // __RGBD_SLAM_NODE_HPP__
