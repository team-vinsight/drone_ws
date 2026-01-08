#include "rgbd-slam-node.hpp"

#include <cmath>
#include <opencv2/core/core.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "Tracking.h" // for ORB_SLAM3::Tracking::OK

using std::placeholders::_1;
using std::placeholders::_2;

// Transform from camera_color_optical_frame to base_link
//
// The URDF defines camera_link → camera_color_optical_frame with rotation:
// RPY = (-π/2, 0, -π/2) = Rz(-90°) * Rx(-90°)
//
// To go from optical back to body (base_link), we need the INVERSE:
// R_body_optical = (R_optical_body)^(-1) = Rx(90°) * Rz(90°)
//
// When camera is level and forward:
// - Optical frame: Z-forward, X-right, Y-down
// - Body frame: X-forward, Y-left, Z-up
//
// The inverse rotation matrix is:
//   Body X = -Optical Y (forward = -down direction)
//   Body Y = -Optical X (left = -right)
//   Body Z = Optical Z (up = forward) -- wait this is wrong
//
// Let me recalculate properly:
// URDF: camera_link (X-fwd) → optical (Z-fwd) with Rz(-90)*Rx(-90)
// So: optical_axis = R * body_axis
// Therefore: body_axis = R^T * optical_axis
// R = Rz(-90)*Rx(-90), R^T = Rx(90)*Rz(90)
//
// Rx(90) = [[1,0,0],[0,0,-1],[0,1,0]]
// Rz(90) = [[0,-1,0],[1,0,0],[0,0,1]]
// Rx(90)*Rz(90) = [[0,-1,0],[0,0,-1],[1,0,0]]
//
// Check: If optical Z-axis (0,0,1) → should be body X-axis (1,0,0)
// R^T * (0,0,1) = (0,-1,1) - wrong!
//
// Actually the URDF transform is FROM camera_link TO optical.
// When we have optical pose and want body pose, we need:
// R_odom_body = R_odom_optical * R_optical_body
// Where R_optical_body = (R_body_optical)^(-1) = R^T from URDF
static Eigen::Quaternionf getOpticalToBodyRotation() {
  // The URDF has camera_link → optical as RPY(-π/2, 0, -π/2)
  // We need optical → camera_link, which is the inverse
  // Since camera_link and base_link are co-located with same orientation,
  // this gives us optical → base_link

  // RPY(-π/2, 0, -π/2) = Rz(-90°) * Ry(0) * Rx(-90°)
  // In Eigen: AngleAxis around z by -90°, then around x by -90°
  // The inverse is: Rx(90°) then Rz(90°)
  Eigen::Matrix3f R_body_optical; // from URDF
  R_body_optical = Eigen::AngleAxisf(-M_PI / 2, Eigen::Vector3f::UnitZ()) *
                   Eigen::AngleAxisf(-M_PI / 2, Eigen::Vector3f::UnitX());

  // We want optical → body = inverse of body → optical
  Eigen::Matrix3f R_optical_body = R_body_optical.transpose();

  return Eigen::Quaternionf(R_optical_body).normalized();
}

// Camera offset from base_link (must match URDF)
static const Eigen::Vector3f CAMERA_OFFSET_IN_BASE(0.15f, 0.0f, 0.0f);

RgbdSlamNode::RgbdSlamNode(ORB_SLAM3::System *pSLAM)
    : Node("ORB_SLAM3_ROS2"), m_SLAM(pSLAM) {
  // Subscribe to Orbbec camera topics
  rgb_sub_.subscribe(this, "/camera/color/image_raw");
  depth_sub_.subscribe(this, "/camera/depth/image_raw");

  // Approximate time synchronization
  syncApproximate_ =
      std::make_shared<message_filters::Synchronizer<ApproxSyncPolicy>>(
          ApproxSyncPolicy(10), rgb_sub_, depth_sub_);

  // One functor, two placeholders – ROS2 message_filters style
  syncApproximate_->registerCallback(
      std::bind(&RgbdSlamNode::GrabRGBD, this, _1, _2));

  // Publish SLAM pose as geometry_msgs/PoseStamped
  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "orbslam3/pose", rclcpp::QoS(10));

  // Publish SLAM odometry as nav_msgs/Odometry
  odom_pub_ =
      this->create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));

  // Initialize TF Broadcaster
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  RCLCPP_INFO(this->get_logger(), "RGBD SLAM node constructed");
}

RgbdSlamNode::~RgbdSlamNode() {
  if (m_SLAM) {
    RCLCPP_INFO(this->get_logger(),
                "Shutting down ORB-SLAM3 and saving trajectory...");
    m_SLAM->Shutdown();
    m_SLAM->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
  }
}

void RgbdSlamNode::GrabRGBD(const ImageMsg::ConstSharedPtr &msgRGB,
                            const ImageMsg::ConstSharedPtr &msgD) {
  cv_bridge::CvImageConstPtr cv_ptrRGB;
  cv_bridge::CvImageConstPtr cv_ptrD;

  // Convert RGB image
  try {
    cv_ptrRGB = cv_bridge::toCvShare(msgRGB);
  } catch (cv_bridge::Exception &e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception (RGB): %s", e.what());
    return;
  }

  // Convert depth image
  try {
    cv_ptrD = cv_bridge::toCvShare(msgD);
  } catch (cv_bridge::Exception &e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception (Depth): %s",
                 e.what());
    return;
  }

  // In your ORB-SLAM3 build, TrackRGBD returns Sophus::SE3f (Tcw)
  Sophus::SE3f Tcw =
      m_SLAM->TrackRGBD(cv_ptrRGB->image, cv_ptrD->image,
                        Utility::StampToSec(msgRGB->header.stamp));

  // Only publish when tracking is OK
  if (m_SLAM->GetTrackingState() != ORB_SLAM3::Tracking::OK) {
    return;
  }

  // Convert to Twc (world pose of the camera in optical frame coordinates)
  Sophus::SE3f Twc = Tcw.inverse();

  // Extract camera pose in optical frame
  Eigen::Vector3f t_cam_optical = Twc.translation();
  Eigen::Quaternionf q_cam_optical(Twc.rotationMatrix());

  // Transform from optical frame conventions to body frame conventions
  //
  // ORB-SLAM3's world (odom) frame is initialized in optical conventions:
  //   Optical: Z-forward, X-right, Y-down
  // We need odom and base_link in body conventions:
  //   Body: X-forward, Y-left, Z-up
  //
  // This requires a similarity transform: both the reference frame (odom)
  // AND the pose must be transformed to the new convention.
  //
  // T_body = R * T_optical * R^T (similarity transform)
  // For rotation: q_body = R * q_optical * R^T
  // For position: t_body = R * t_optical
  //
  // R maps optical axes to body axes:
  //   body X = optical Z (forward = forward)
  //   body Y = -optical X (left = -right)
  //   body Z = -optical Y (up = -down)

  // Get the optical-to-body rotation
  Eigen::Quaternionf q_optical_to_body = getOpticalToBodyRotation();

  // Apply similarity transform to orientation
  // Use body-to-optical (conjugate) to fix the cyclic axis shift
  // q_base = R^(-1) * q_optical * R
  Eigen::Quaternionf q_base =
      q_optical_to_body.conjugate() * q_cam_optical * q_optical_to_body;

  // Apply rotation to position to convert from optical to body frame
  // coordinates (still use optical-to-body for position)
  Eigen::Vector3f t_cam_body = q_optical_to_body * t_cam_optical;

  // Account for camera mounting offset (camera is at +X from base_link in body
  // frame) base_link_pos = camera_pos - R_base * camera_offset
  Eigen::Vector3f camera_offset_in_odom = q_base * CAMERA_OFFSET_IN_BASE;
  Eigen::Vector3f t_base = t_cam_body - camera_offset_in_odom;

  // Publish pose message (for debugging/monitoring)
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = msgRGB->header.stamp;
  pose.header.frame_id = "odom";

  // Position (base_link in odom frame)
  pose.pose.position.x = static_cast<double>(t_base.x());
  pose.pose.position.y = static_cast<double>(t_base.y());
  pose.pose.position.z = static_cast<double>(t_base.z());

  // Orientation (base_link in odom frame)
  pose.pose.orientation.x = static_cast<double>(q_base.x());
  pose.pose.orientation.y = static_cast<double>(q_base.y());
  pose.pose.orientation.z = static_cast<double>(q_base.z());
  pose.pose.orientation.w = static_cast<double>(q_base.w());

  pose_pub_->publish(pose);

  // Publish standard Odometry message
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = msgRGB->header.stamp;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_link";

  // Pose
  odom_msg.pose.pose = pose.pose;

  // Covariance for Visual SLAM odometry
  // Using reasonable values for ORB-SLAM3 uncertainty
  // Diagonal: [x, y, z, roll, pitch, yaw] variances
  // Position variance ~0.01m^2, orientation variance ~0.01rad^2
  odom_msg.pose.covariance[0] = 0.01;  // x
  odom_msg.pose.covariance[7] = 0.01;  // y
  odom_msg.pose.covariance[14] = 0.01; // z
  odom_msg.pose.covariance[21] = 0.01; // roll
  odom_msg.pose.covariance[28] = 0.01; // pitch
  odom_msg.pose.covariance[35] = 0.01; // yaw

  // Twist covariance (velocity) - set high since we don't estimate velocity
  odom_msg.twist.covariance[0] = 99999.0;
  odom_msg.twist.covariance[7] = 99999.0;
  odom_msg.twist.covariance[14] = 99999.0;
  odom_msg.twist.covariance[21] = 99999.0;
  odom_msg.twist.covariance[28] = 99999.0;
  odom_msg.twist.covariance[35] = 99999.0;

  odom_pub_->publish(odom_msg);

  // Publish TF (odom -> base_link)
  geometry_msgs::msg::TransformStamped transformStamped;
  transformStamped.header.stamp = msgRGB->header.stamp;
  transformStamped.header.frame_id = "odom";
  transformStamped.child_frame_id = "base_link";

  transformStamped.transform.translation.x = pose.pose.position.x;
  transformStamped.transform.translation.y = pose.pose.position.y;
  transformStamped.transform.translation.z = pose.pose.position.z;
  transformStamped.transform.rotation = pose.pose.orientation;

  tf_broadcaster_->sendTransform(transformStamped);
}
