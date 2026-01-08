#ifndef __RGBD_INERTIAL_NODE_HPP__
#define __RGBD_INERTIAL_NODE_HPP__

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <cv_bridge/cv_bridge.h>

#include "Frame.h"
#include "Map.h"
#include "System.h"
#include "Tracking.h"

#include "utility.hpp"
#include <deque>
#include <mutex>

using ImuMsg = sensor_msgs::msg::Imu;
using ImageMsg = sensor_msgs::msg::Image;

class RgbdInertialNode : public rclcpp::Node {
public:
  RgbdInertialNode(ORB_SLAM3::System *pSLAM);
  ~RgbdInertialNode();

private:
  void GrabImu(const ImuMsg::SharedPtr msg); // Keep for combined option
  void GrabAccel(const ImuMsg::SharedPtr msg);
  void GrabGyro(const ImuMsg::SharedPtr msg);

  void GrabRGBD(const ImageMsg::ConstSharedPtr &msgRGB,
                const ImageMsg::ConstSharedPtr &msgD);
  cv::Mat GetImage(const ImageMsg::ConstSharedPtr &msg);
  void SyncWithImu();

  rclcpp::Subscription<ImuMsg>::SharedPtr subImu_;
  rclcpp::Subscription<ImuMsg>::SharedPtr subAccel_;
  rclcpp::Subscription<ImuMsg>::SharedPtr subGyro_;

  // RGBD use message_filters
  message_filters::Subscriber<ImageMsg> rgb_sub_;
  message_filters::Subscriber<ImageMsg> depth_sub_;
  typedef message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg>
      ApproxSyncPolicy;
  std::shared_ptr<message_filters::Synchronizer<ApproxSyncPolicy>>
      syncApproximate_;

  ORB_SLAM3::System *SLAM_;
  std::thread *syncThread_;

  // IMU Buffers
  // We use deque to easily peek/pop from front
  std::deque<ImuMsg::SharedPtr> imuBuf_;
  std::deque<ImuMsg::SharedPtr> accBuf_;
  std::deque<ImuMsg::SharedPtr> gyroBuf_;

  std::mutex bufMutex_;
  std::mutex bufMutexAccel_;
  std::mutex bufMutexGyro_;

  // Image
  queue<ImageMsg::ConstSharedPtr> imgRGBBuf_, imgDepthBuf_;
  std::mutex bufMutexRGB_, bufMutexDepth_;

  // Merge helper
  void MergeImuMeasurements();
};

#endif
