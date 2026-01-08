#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>

#include "System.h"
#include "rclcpp/rclcpp.hpp"
#include "rgbd-inertial-node.hpp"

int main(int argc, char **argv) {
  if (argc < 3) {
    std::cerr << "\nUsage: ros2 run orbslam3 rgbd-inertial path_to_vocabulary "
                 "path_to_settings"
              << std::endl;
    return 1;
  }

  rclcpp::init(argc, argv);

  // Create SLAM system. It initializes all system threads and gets ready to
  // process frames.
  bool visualization = false; // Disabled by default for headless/robot usage
  if (argc >= 4 && std::string(argv[3]) == "true")
    visualization = true;

  ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::IMU_RGBD,
                         visualization);

  auto node = std::make_shared<RgbdInertialNode>(&SLAM);
  std::cout << "============================ " << std::endl;

  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
