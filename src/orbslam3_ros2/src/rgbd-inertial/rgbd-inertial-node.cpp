#include "rgbd-inertial-node.hpp"

#include <opencv2/core/core.hpp>

using std::placeholders::_1;
using std::placeholders::_2;

RgbdInertialNode::RgbdInertialNode(ORB_SLAM3::System *SLAM)
    : Node("ORB_SLAM3_ROS2"), SLAM_(SLAM) {
  // Subscribe to Accel and Gyro separately
  subAccel_ = this->create_subscription<ImuMsg>(
      "accel", 1000, std::bind(&RgbdInertialNode::GrabAccel, this, _1));
  subGyro_ = this->create_subscription<ImuMsg>(
      "gyro", 1000, std::bind(&RgbdInertialNode::GrabGyro, this, _1));

  // Also support combined IMU for flexibility
  subImu_ = this->create_subscription<ImuMsg>(
      "imu", 1000, std::bind(&RgbdInertialNode::GrabImu, this, _1));

  rgb_sub_.subscribe(this, "camera/color/image_raw");
  depth_sub_.subscribe(this, "camera/depth/image_raw");

  syncApproximate_ =
      std::make_shared<message_filters::Synchronizer<ApproxSyncPolicy>>(
          ApproxSyncPolicy(10), rgb_sub_, depth_sub_);

  syncApproximate_->registerCallback(
      std::bind(&RgbdInertialNode::GrabRGBD, this, _1, _2));

  syncThread_ = new std::thread(&RgbdInertialNode::SyncWithImu, this);

  RCLCPP_INFO(
      this->get_logger(),
      "RGBD-Inertial node started (Expects Accel+Gyro or Combined IMU).");
}

RgbdInertialNode::~RgbdInertialNode() {
  syncThread_->join();
  delete syncThread_;

  SLAM_->Shutdown();
  SLAM_->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void RgbdInertialNode::GrabImu(const ImuMsg::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(bufMutex_);
  imuBuf_.push_back(msg);
}

void RgbdInertialNode::GrabAccel(const ImuMsg::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(bufMutexAccel_);
  accBuf_.push_back(msg);
}

void RgbdInertialNode::GrabGyro(const ImuMsg::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(bufMutexGyro_);
  gyroBuf_.push_back(msg);
}

void RgbdInertialNode::GrabRGBD(const ImageMsg::ConstSharedPtr &msgRGB,
                                const ImageMsg::ConstSharedPtr &msgD) {
  bufMutexRGB_.lock();
  if (!imgRGBBuf_.empty())
    imgRGBBuf_.pop();
  imgRGBBuf_.push(msgRGB);
  bufMutexRGB_.unlock();

  bufMutexDepth_.lock();
  if (!imgDepthBuf_.empty())
    imgDepthBuf_.pop();
  imgDepthBuf_.push(msgD);
  bufMutexDepth_.unlock();
}

cv::Mat RgbdInertialNode::GetImage(const ImageMsg::ConstSharedPtr &msg) {
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg);
  } catch (cv_bridge::Exception &e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
  }

  if (cv_ptr->image.type() == 0)
    return cv_ptr->image.clone();
  return cv_ptr->image.clone();
}

void RgbdInertialNode::MergeImuMeasurements() {
  std::unique_lock<std::mutex> lockAcc(bufMutexAccel_);
  std::unique_lock<std::mutex> lockGyro(bufMutexGyro_);

  while (!accBuf_.empty() && !gyroBuf_.empty()) {
    auto acc = accBuf_.front();
    auto gyro = gyroBuf_.front();

    double tAcc = Utility::StampToSec(acc->header.stamp);
    double tGyro = Utility::StampToSec(gyro->header.stamp);

    // Simple closest match logic (assuming high rate)
    if (tAcc < tGyro - 0.005) // Acc too old
    {
      accBuf_.pop_front();
      continue;
    }
    if (tGyro < tAcc - 0.005) // Gyro too old
    {
      gyroBuf_.pop_front();
      continue;
    }

    // Match found (within 5ms)
    auto imu = std::make_shared<ImuMsg>();
    imu->header = acc->header;
    imu->linear_acceleration = acc->linear_acceleration;
    imu->angular_velocity = gyro->angular_velocity;

    {
      std::lock_guard<std::mutex> lockImu(bufMutex_);
      imuBuf_.push_back(imu);
    }

    accBuf_.pop_front();
    gyroBuf_.pop_front();
  }
}

void RgbdInertialNode::SyncWithImu() {
  while (1) {
    // Try to merge Accel/Gyro if available
    MergeImuMeasurements();

    cv::Mat imRGB, imDepth;
    double tImRGB = 0;

    if (!imgRGBBuf_.empty() && !imgDepthBuf_.empty() && !imuBuf_.empty()) {
      tImRGB = Utility::StampToSec(imgRGBBuf_.front()->header.stamp);

      // Check if we have enough IMU data
      std::unique_lock<std::mutex> lockImu(bufMutex_);
      if (Utility::StampToSec(imuBuf_.back()->header.stamp) < tImRGB) {
        lockImu.unlock();
        std::chrono::milliseconds tSleep(1);
        std::this_thread::sleep_for(tSleep);
        continue;
      }
      lockImu.unlock();

      // Get images
      bufMutexRGB_.lock();
      imRGB = GetImage(imgRGBBuf_.front());
      imgRGBBuf_.pop();
      bufMutexRGB_.unlock();

      bufMutexDepth_.lock();
      imDepth = GetImage(imgDepthBuf_.front());
      imgDepthBuf_.pop();
      bufMutexDepth_.unlock();

      // Get IMU data up to image timestamp
      vector<ORB_SLAM3::IMU::Point> vImuMeas;
      lockImu.lock();
      while (!imuBuf_.empty() &&
             Utility::StampToSec(imuBuf_.front()->header.stamp) <= tImRGB) {
        double t = Utility::StampToSec(imuBuf_.front()->header.stamp);
        cv::Point3f acc(imuBuf_.front()->linear_acceleration.x,
                        imuBuf_.front()->linear_acceleration.y,
                        imuBuf_.front()->linear_acceleration.z);
        cv::Point3f gyr(imuBuf_.front()->angular_velocity.x,
                        imuBuf_.front()->angular_velocity.y,
                        imuBuf_.front()->angular_velocity.z);
        vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc, gyr, t));
        imuBuf_.pop_front();
      }
      lockImu.unlock();

      SLAM_->TrackRGBD(imRGB, imDepth, tImRGB, vImuMeas);
    }

    std::chrono::milliseconds tSleep(1);
    std::this_thread::sleep_for(tSleep);
  }
}
