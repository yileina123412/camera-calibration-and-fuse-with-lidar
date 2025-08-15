#include "camera_lidar_calibration.h"

int main(int argc, char **argv) {
  ros::init(argc, argv, "camera_lidar_calibration_node");
  ros::NodeHandle nh("~"); // 私有节点句柄

  try {
    // 创建标定对象
    CameraLidarCalibration calibration(nh);

    // 初始化
    if (!calibration.initialize()) {
      ROS_ERROR("Failed to initialize Camera-Lidar Calibration!");
      return -1;
    }

    ROS_INFO("Camera-Lidar Calibration Node Started Successfully!");
    ROS_INFO(
        "Use rqt_reconfigure to adjust calibration parameters in real-time");
    ROS_INFO("View the fusion results in rviz on topic: "
             "/camera_lidar_calibration/fusion_image");

    // 保持节点运行
    ros::spin();

  } catch (const std::exception &e) {
    ROS_ERROR("Exception in camera_lidar_calibration_node: %s", e.what());
    return -1;
  }

  return 0;
}