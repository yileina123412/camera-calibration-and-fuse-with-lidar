#include "camera_lidar_calibration.h"

CameraLidarCalibration::CameraLidarCalibration(ros::NodeHandle &nh)
    : nh_(nh), it_(nh_), current_cloud_(new pcl::PointCloud<pcl::PointXYZI>),
      camera_info_received_(false) {
  // 初始化参数
  tx_ = ty_ = tz_ = 0.0;
  rx_ = ry_ = rz_ = 0.0;
  transform_matrix_ = Eigen::Matrix4f::Identity();
}

CameraLidarCalibration::~CameraLidarCalibration() {}

bool CameraLidarCalibration::initialize() {
  // 读取参数
  nh_.param<std::string>("camera_topic", camera_topic_, "/hikrobot_camera/rgb");
  nh_.param<std::string>("camera_info_topic", camera_info_topic_,
                         "/hikrobot_camera/camera_info");
  nh_.param<std::string>("lidar_topic", lidar_topic_, "/livox/lidar");
  nh_.param<std::string>("camera_frame", camera_frame_, "hikrobot_camera");
  nh_.param<std::string>("lidar_frame", lidar_frame_, "livox_frame");
  nh_.param<std::string>("output_frame", output_frame_,
                         "camera_lidar_calibrated");

  // 读取初始标定参数
  nh_.param<double>("initial_tx", tx_, 0.0);
  nh_.param<double>("initial_ty", ty_, 0.0);
  nh_.param<double>("initial_tz", tz_, 0.0);
  nh_.param<double>("initial_rx", rx_, 0.0);
  nh_.param<double>("initial_ry", ry_, 0.0);
  nh_.param<double>("initial_rz", rz_, 0.0);

  // 尝试从相机驱动获取参数，如果失败则从配置文件加载
  bool use_camera_info;
  nh_.param<bool>("use_camera_info", use_camera_info, true);

  if (!use_camera_info) {
    if (!loadCameraParams()) {
      ROS_ERROR("Failed to load camera parameters from config file!");
      return false;
    }
  }

  // 初始化订阅者和发布者
  image_sub_ = nh_.subscribe(camera_topic_, 1,
                             &CameraLidarCalibration::imageCallback, this);
  cloud_sub_ = nh_.subscribe(lidar_topic_, 1,
                             &CameraLidarCalibration::cloudCallback, this);

  // 订阅相机信息（如果启用）
  nh_.param<bool>("use_camera_info", use_camera_info, true);
  if (use_camera_info) {
    camera_info_sub_ =
        nh_.subscribe(camera_info_topic_, 1,
                      &CameraLidarCalibration::cameraInfoCallback, this);
    ROS_INFO("Waiting for camera_info from: %s", camera_info_topic_.c_str());
  }

  // 发布者
  cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("transformed_cloud", 1);
  projected_cloud_pub_ =
      nh_.advertise<sensor_msgs::PointCloud2>("projected_cloud", 1);
  image_pub_ = it_.advertise("fusion_image", 1);

  // 设置dynamic reconfigure
  dr_callback_ = boost::bind(
      &CameraLidarCalibration::dynamicReconfigureCallback, this, _1, _2);
  dr_server_.setCallback(dr_callback_);

  // 更新初始变换矩阵
  updateTransformMatrix();

  ROS_INFO("Camera-Lidar Calibration Node Initialized!");
  ROS_INFO("Camera topic: %s", camera_topic_.c_str());
  ROS_INFO("Lidar topic: %s", lidar_topic_.c_str());
  ROS_INFO(
      "Initial transform - tx:%.3f ty:%.3f tz:%.3f rx:%.3f ry:%.3f rz:%.3f",
      tx_, ty_, tz_, rx_, ry_, rz_);

  return true;
}

bool CameraLidarCalibration::loadCameraParams() {
  // 从参数服务器读取相机内参
  std::vector<double> camera_matrix_data, dist_coeffs_data;
  int image_width, image_height;

  if (!nh_.getParam("camera_matrix", camera_matrix_data) ||
      camera_matrix_data.size() != 9) {
    ROS_ERROR("Failed to load camera_matrix parameter (should be 9 elements)");
    return false;
  }

  if (!nh_.getParam("distortion_coefficients", dist_coeffs_data) ||
      dist_coeffs_data.size() < 4) {
    ROS_ERROR("Failed to load distortion_coefficients parameter (should be at "
              "least 4 elements)");
    return false;
  }

  nh_.param<int>("image_width", image_width, 640);
  nh_.param<int>("image_height", image_height, 480);

  // 构建相机内参矩阵
  camera_matrix_ =
      (cv::Mat_<double>(3, 3) << camera_matrix_data[0], camera_matrix_data[1],
       camera_matrix_data[2], camera_matrix_data[3], camera_matrix_data[4],
       camera_matrix_data[5], camera_matrix_data[6], camera_matrix_data[7],
       camera_matrix_data[8]);

  // 构建畸变参数矩阵
  dist_coeffs_ = cv::Mat::zeros(1, dist_coeffs_data.size(), CV_64F);
  for (size_t i = 0; i < dist_coeffs_data.size(); ++i) {
    dist_coeffs_.at<double>(0, i) = dist_coeffs_data[i];
  }

  image_size_ = cv::Size(image_width, image_height);

  ROS_INFO("Camera parameters loaded successfully");
  ROS_INFO("Image size: %dx%d", image_width, image_height);

  return true;
}

void CameraLidarCalibration::cameraInfoCallback(
    const sensor_msgs::CameraInfoConstPtr &msg) {
  if (camera_info_received_)
    return; // 只需要接收一次

  // 从camera_info消息中提取相机参数
  if (msg->K.size() == 9) {
    camera_matrix_ =
        (cv::Mat_<double>(3, 3) << msg->K[0], msg->K[1], msg->K[2], msg->K[3],
         msg->K[4], msg->K[5], msg->K[6], msg->K[7], msg->K[8]);

    image_size_ = cv::Size(msg->width, msg->height);

    // 畸变参数
    if (msg->D.size() >= 4) {
      dist_coeffs_ = cv::Mat::zeros(1, msg->D.size(), CV_64F);
      for (size_t i = 0; i < msg->D.size(); ++i) {
        dist_coeffs_.at<double>(0, i) = msg->D[i];
      }
    } else {
      // 如果没有畸变参数，设为0
      dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
    }

    camera_info_received_ = true;
    ROS_INFO("Camera parameters received from camera_info:");
    ROS_INFO("  Image size: %dx%d", msg->width, msg->height);
    ROS_INFO("  Focal length: fx=%.2f, fy=%.2f", msg->K[0], msg->K[4]);
    ROS_INFO("  Principal point: cx=%.2f, cy=%.2f", msg->K[2], msg->K[5]);
  }
}

void CameraLidarCalibration::imageCallback(
    const sensor_msgs::ImageConstPtr &msg) {
  try {
    cv_bridge::CvImagePtr cv_ptr =
        cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    current_image_ = cv_ptr->image.clone();

    // 如果有点云数据，进行融合处理
    if (!current_cloud_->empty()) {
      processAndPublish();
    }
  } catch (cv_bridge::Exception &e) {
    ROS_ERROR("cv_bridge exception: %s", e.what());
  }
}

void CameraLidarCalibration::cloudCallback(
    const sensor_msgs::PointCloud2ConstPtr &msg) {
  // 转换点云格式
  pcl::fromROSMsg(*msg, *current_cloud_);

  // 如果有图像数据，进行融合处理
  if (!current_image_.empty()) {
    processAndPublish();
  }
}

void CameraLidarCalibration::dynamicReconfigureCallback(
    camera_lidar_calibration::CalibrationConfig &config, uint32_t level) {
  // 更新参数
  tx_ = config.tx;
  ty_ = config.ty;
  tz_ = config.tz;
  rx_ = config.rx;
  ry_ = config.ry;
  rz_ = config.rz;

  // 更新变换矩阵
  updateTransformMatrix();

  // 发布TF变换
  publishTransform();

  ROS_INFO("Calibration parameters updated: tx=%.3f, ty=%.3f, tz=%.3f, "
           "rx=%.3f, ry=%.3f, rz=%.3f",
           tx_, ty_, tz_, rx_, ry_, rz_);
}

void CameraLidarCalibration::updateTransformMatrix() {
  // 将角度转换为弧度
  double rx_rad = rx_ * M_PI / 180.0;
  double ry_rad = ry_ * M_PI / 180.0;
  double rz_rad = rz_ * M_PI / 180.0;

  // 使用Eigen构建变换矩阵
  Eigen::Matrix4f translation = Eigen::Matrix4f::Identity();
  translation(0, 3) = tx_;
  translation(1, 3) = ty_;
  translation(2, 3) = tz_;

  Eigen::Matrix4f rotation_x = Eigen::Matrix4f::Identity();
  rotation_x(1, 1) = cos(rx_rad);
  rotation_x(1, 2) = -sin(rx_rad);
  rotation_x(2, 1) = sin(rx_rad);
  rotation_x(2, 2) = cos(rx_rad);

  Eigen::Matrix4f rotation_y = Eigen::Matrix4f::Identity();
  rotation_y(0, 0) = cos(ry_rad);
  rotation_y(0, 2) = sin(ry_rad);
  rotation_y(2, 0) = -sin(ry_rad);
  rotation_y(2, 2) = cos(ry_rad);

  Eigen::Matrix4f rotation_z = Eigen::Matrix4f::Identity();
  rotation_z(0, 0) = cos(rz_rad);
  rotation_z(0, 1) = -sin(rz_rad);
  rotation_z(1, 0) = sin(rz_rad);
  rotation_z(1, 1) = cos(rz_rad);

  // 组合变换矩阵: T = Translation * Rz * Ry * Rx
  transform_matrix_ = translation * rotation_z * rotation_y * rotation_x;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr
CameraLidarCalibration::transformPointCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in) {
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_transformed(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::transformPointCloud(*cloud_in, *cloud_transformed, transform_matrix_);
  return cloud_transformed;
}

cv::Mat CameraLidarCalibration::projectPointCloudToImage(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in,
    const cv::Mat &image) {
  cv::Mat result_image = image.clone();

  if (cloud_in->empty()) {
    return result_image;
  }

  // 变换点云到相机坐标系
  pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud =
      transformPointCloud(cloud_in);

  // 准备投影点
  std::vector<cv::Point3f> object_points;
  std::vector<float> intensities;

  for (const auto &point : transformed_cloud->points) {
    // 只投影在相机前方的点 (z > 0)
    if (point.z > 0.05) { // 最小距离阈值
      object_points.push_back(cv::Point3f(point.x, point.y, point.z));
      intensities.push_back(point.intensity);
    }
  }

  if (object_points.empty()) {
    return result_image;
  }

  // 投影到图像平面
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0),
                    camera_matrix_, dist_coeffs_, image_points);

  // 绘制投影点
  for (size_t i = 0; i < image_points.size(); ++i) {
    cv::Point2f &point = image_points[i];

    // 检查点是否在图像范围内
    if (point.x >= 0 && point.x < image.cols && point.y >= 0 &&
        point.y < image.rows) {
      float depth = object_points[i].z;
      cv::Scalar color = getDepthColor(intensities[i]);

      // 绘制更明显的点，固定大小
      int radius = 1; // 固定半径，更明显
      cv::circle(result_image, point, radius, color, -1);

      // 可选：添加外圈增强可视性
      cv::circle(result_image, point, radius + 1, cv::Scalar(255, 255, 255), 1);
    }
  }

  return result_image;
}

cv::Scalar CameraLidarCalibration::getDepthColor(float intensity,
                                                 float max_intensity) {
  // 模拟RViz的Intensity彩虹映射
  float normalized = std::min(intensity / max_intensity, 1.0f);

  // RViz彩虹色映射算法
  float h = normalized * 300.0f; // 色调范围0-300度
  float s = 1.0f;                // 饱和度
  float v = 1.0f;                // 亮度

  // HSV到RGB转换
  int i = static_cast<int>(h / 60.0f) % 6;
  float f = h / 60.0f - i;
  float p = v * (1.0f - s);
  float q = v * (1.0f - s * f);
  float t = v * (1.0f - s * (1.0f - f));

  float r, g, b;
  switch (i) {
  case 0:
    r = v;
    g = t;
    b = p;
    break;
  case 1:
    r = q;
    g = v;
    b = p;
    break;
  case 2:
    r = p;
    g = v;
    b = t;
    break;
  case 3:
    r = p;
    g = q;
    b = v;
    break;
  case 4:
    r = t;
    g = p;
    b = v;
    break;
  case 5:
    r = v;
    g = p;
    b = q;
    break;
  }

  return cv::Scalar(static_cast<int>(b * 255), static_cast<int>(g * 255),
                    static_cast<int>(r * 255));
}

void CameraLidarCalibration::processAndPublish() {
  if (current_image_.empty() || current_cloud_->empty()) {
    return;
  }

  // 如果使用camera_info但还没收到，等待
  bool use_camera_info = true;
  nh_.param<bool>("use_camera_info", use_camera_info, true);
  if (use_camera_info && !camera_info_received_) {
    return;
  }

  // 生成融合图像
  cv::Mat fusion_image =
      projectPointCloudToImage(current_cloud_, current_image_);

  // 发布融合图像
  sensor_msgs::ImagePtr msg =
      cv_bridge::CvImage(std_msgs::Header(), "bgr8", fusion_image).toImageMsg();
  msg->header.stamp = ros::Time::now();
  msg->header.frame_id = camera_frame_;
  image_pub_.publish(msg);

  // 发布变换后的点云
  pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud =
      transformPointCloud(current_cloud_);
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(*transformed_cloud, cloud_msg);
  cloud_msg.header.stamp = ros::Time::now();
  cloud_msg.header.frame_id = camera_frame_;
  cloud_pub_.publish(cloud_msg);
}

Eigen::Matrix4f CameraLidarCalibration::getTransformMatrix() {
  return transform_matrix_;
}

void CameraLidarCalibration::publishTransform() {
  geometry_msgs::TransformStamped transformStamped;

  transformStamped.header.stamp = ros::Time::now();
  transformStamped.header.frame_id = camera_frame_;
  transformStamped.child_frame_id = lidar_frame_ + "_calibrated";

  transformStamped.transform.translation.x = tx_;
  transformStamped.transform.translation.y = ty_;
  transformStamped.transform.translation.z = tz_;

  tf2::Quaternion q;
  q.setRPY(rx_ * M_PI / 180.0, ry_ * M_PI / 180.0, rz_ * M_PI / 180.0);
  transformStamped.transform.rotation.x = q.x();
  transformStamped.transform.rotation.y = q.y();
  transformStamped.transform.rotation.z = q.z();
  transformStamped.transform.rotation.w = q.w();

  static_tf_broadcaster_.sendTransform(transformStamped);
}