# 相机雷达标定模块使用说明

## 功能特性

- ✅ **实时参数调整**: 使用 dynamic_reconfigure 实现边看边调的效果
- ✅ **可视化融合**: 在 rviz 中实时显示点云投影到图像的效果
- ✅ **参数持久化**: 支持从 YAML 文件加载初始参数
- ✅ **TF 发布**: 自动发布标定后的坐标变换
- ✅ **深度着色**: 根据距离为投影点着色，便于观察

## 目录结构

```
camera_lidar_calibration/
├── include/
│   └── camera_lidar_calibration.h         # 头文件
├── src/
│   ├── camera_lidar_calibration.cpp       # 主要实现
│   └── camera_lidar_calibration_node.cpp  # 节点入口
├── cfg/
│   └── Calibration.cfg                     # dynamic_reconfigure 配置
├── config/
│   └── calibration_params.yaml            # 参数配置文件
├── launch/
│   └── camera_lidar_calibration.launch    # 启动文件
├── rviz/
│   └── calibration.rviz                   # rviz 配置
├── CMakeLists.txt                          # 编译配置
└── package.xml                            # 包描述
```

## 安装和编译

### 1. 创建 ROS 包
```bash
cd ~/catkin_ws/src
mkdir camera_lidar_calibration
cd camera_lidar_calibration

# 将所有文件复制到对应目录
mkdir -p include src cfg config launch rviz
```

### 2. 编译
```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## 配置参数

### 1. 修改相机内参
编辑 `config/calibration_params.yaml` 文件：

```yaml
# 相机内参矩阵 (需要通过相机标定获得)
camera_matrix: [fx, 0.0, cx,
                0.0, fy, cy,
                0.0, 0.0, 1.0]

# 畸变系数
distortion_coefficients: [k1, k2, p1, p2, k3]

# 图像尺寸
image_width: 640
image_height: 480
```

### 2. 设置初始标定参数
根据手工测量的结果设置初值：

```yaml
# 初始标定参数 (通过手工测量获得)
initial_tx: 0.15    # X方向平移 (米)
initial_ty: -0.02   # Y方向平移 (米)  
initial_tz: 0.08    # Z方向平移 (米)
initial_rx: 0.0     # X轴旋转 (度)
initial_ry: 2.0     # Y轴旋转 (度)
initial_rz: -1.5    # Z轴旋转 (度)
```

## 使用方法

### 1. 启动标定节点
```bash
# 启动完整的标定系统 (包含 rviz 和 rqt_reconfigure)
roslaunch camera_lidar_calibration camera_lidar_calibration.launch

# 或者只启动标定节点
roslaunch camera_lidar_calibration camera_lidar_calibration.launch rviz:=false rqt_reconfigure:=false
```

### 2. 手动启动可视化工具
```bash
# 启动 rviz
rviz -d $(rospack find camera_lidar_calibration)/rviz/calibration.rviz

# 启动参数调节界面
rqt_reconfigure
```

### 3. 实时调参
在 `rqt_reconfigure` 界面中：
- 拖动滑条调整 `tx`, `ty`, `tz` (平移参数)
- 拖动滑条调整 `rx`, `ry`, `rz` (旋转参数)
- 观察 rviz 中的融合效果实时变化

## 标定步骤

### 1. 粗调平移参数
- 先调整 `tx`, `ty`, `tz` 让点云大致投影到图像的正确区域
- 观察点云是否在图像边界内

### 2. 精调旋转参数
- 选择场景中的明显几何特征（如墙角、门框）
- 调整 `rx`, `ry`, `rz` 让点云的几何结构与图像特征对齐

### 3. 细微调整
- 在不同距离下验证对齐效果
- 来回微调直到满意为止

## 输出话题

- `/camera_lidar_calibration/fusion_image`: 融合后的图像
- `/camera_lidar_calibration/transformed_cloud`: 变换到相机坐标系的点云
- `/tf_static`: 发布的静态变换

## 在代码中使用

```cpp
#include "camera_lidar_calibration.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "my_node");
    ros::NodeHandle nh("~");
    
    // 创建标定对象
    CameraLidarCalibration calibration(nh);
    
    // 初始化
    calibration.initialize();
    
    // 获取当前变换矩阵
    Eigen::Matrix4f transform = calibration.getTransformMatrix();
    
    // 变换点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr output_cloud = calibration.transformPointCloud(input_cloud);
    
    return 0;
}
```

## 常见问题

### 1. 编译错误
- 确保安装了所有依赖：`sudo apt install ros-$ROS_DISTRO-pcl-*`
- 检查 OpenCV 和 Eigen 是否正确安装

### 2. 没有图像显示
- 检查相机话题是否正确：`rostopic echo /hikrobot_camera/rgb`
- 确认相机内参是否正确设置

### 3. 点云投影位置不对
- 首先检查坐标系定义是否正确
- 确认测量的平移和旋转参数符号是否正确

### 4. dynamic_reconfigure 不工作
- 检查 cfg 文件是否正确生成
- 重新编译：`catkin_make --force-cmake`

## 调试技巧

1. **使用 rostopic**: 监控话题数据
   ```bash
   rostopic hz /hikrobot_camera/rgb
   rostopic hz /livox/lidar
   ```

2. **查看 TF 树**: 确认坐标变换
   ```bash
   rosrun tf view_frames
   rosrun tf tf_echo hikrobot_camera livox_frame_calibrated
   ```

3. **保存参数**: 将调好的参数保存
   ```bash
   rosparam dump calibration_result.yaml /camera_lidar_calibration
   ```