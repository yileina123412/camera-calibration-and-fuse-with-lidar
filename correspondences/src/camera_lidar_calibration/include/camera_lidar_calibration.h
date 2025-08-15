#ifndef CAMERA_LIDAR_CALIBRATION_H
#define CAMERA_LIDAR_CALIBRATION_H

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/opencv.hpp>

#include "camera_lidar_calibration/CalibrationConfig.h"
#include <dynamic_reconfigure/server.h>

#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Dense>

class CameraLidarCalibration {
public:
  // 构造函数
  explicit CameraLidarCalibration(ros::NodeHandle &nh);

  // 析构函数
  ~CameraLidarCalibration();

  // 初始化函数
  bool initialize();

  // 处理点云投影到图像
  cv::Mat
  projectPointCloudToImage(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in,
                           const cv::Mat &image);

  // 变换点云到相机坐标系
  pcl::PointCloud<pcl::PointXYZI>::Ptr
  transformPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in);

  // 获取当前变换矩阵
  Eigen::Matrix4f getTransformMatrix();

  // 发布变换矩阵作为TF
  void publishTransform();

private:
  // ROS相关
  ros::NodeHandle nh_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber image_sub_;
  ros::Subscriber camera_info_sub_;
  ros::Publisher cloud_pub_;
  ros::Publisher projected_cloud_pub_;
  image_transport::ImageTransport it_;
  image_transport::Publisher image_pub_;

  // Dynamic reconfigure
  dynamic_reconfigure::Server<camera_lidar_calibration::CalibrationConfig>
      dr_server_;
  dynamic_reconfigure::Server<
      camera_lidar_calibration::CalibrationConfig>::CallbackType dr_callback_;

  // TF广播
  tf2_ros::StaticTransformBroadcaster static_tf_broadcaster_;

  // 相机参数
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  cv::Size image_size_;

  // 标定参数
  double tx_, ty_, tz_; // 平移参数
  double rx_, ry_, rz_; // 旋转参数 (度)

  // 变换矩阵
  Eigen::Matrix4f transform_matrix_;

  // 话题名称
  std::string camera_topic_;
  std::string camera_info_topic_;
  std::string lidar_topic_;
  std::string camera_frame_;
  std::string lidar_frame_;
  std::string output_frame_;

  // 数据缓存
  cv::Mat current_image_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr current_cloud_;
  bool camera_info_received_;

  // 回调函数
  void imageCallback(const sensor_msgs::ImageConstPtr &msg);
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg);
  void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr &msg);
  void dynamicReconfigureCallback(
      camera_lidar_calibration::CalibrationConfig &config, uint32_t level);

  // 内部函数
  bool loadCameraParams();
  void updateTransformMatrix();
  void processAndPublish();
  cv::Scalar getDepthColor(float depth, float max_intensity = 255.0);
};

#endif // CAMERA_LIDAR_CALIBRATION_H