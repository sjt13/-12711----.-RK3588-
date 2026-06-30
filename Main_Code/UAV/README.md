# 巡翼智行——无人机端重要代码

本目录保存“巡翼智行”空地协同系统的无人机端 ROS2 重要代码，主要包含无人机传感器接入、位姿发布、RKNN 目标检测、RGB-D 目标定位、多目标管理、飞控状态与动作服务、安全控制、任务执行和空地协同接口。

## 目录结构

```text
UAV/
├─ README.md
└─ src/
   ├─ uav_bringup/
   ├─ coordination_manager/
   ├─ car_yolo/
   ├─ yolo_annotator_cpp/
   ├─ t265_driver/
   ├─ uav_interfaces/
   ├─ uav_state_node/
   ├─ uav_action_node/
   ├─ uav_autonomy_core/
   ├─ uav_mission_executor/
```

## 功能包说明

- `uav_bringup`：无人机整机启动编排，包含 Astra、T265、飞控、协同感知、建图、安全控制和现场启停脚本。
- `coordination_manager`：RGB-D 目标投影、坐标对齐、无人机位姿共享、多目标管理和 RViz 状态显示。
- `car_yolo`：RK3588/RKNN YOLO11 检测节点。包名来自早期工程命名，当前代码用于无人机侧目标检测。
- `yolo_annotator_cpp`：检测框和类别结果的 C++ 图像标注节点。
- `t265_driver`：T265 位姿读取与 ROS2 发布节点。
- `uav_interfaces`：无人机平台使用的自定义消息和服务接口。
- `uav_state_node`：飞控、传感器和里程计状态聚合，以及 T265 里程计桥接。
- `uav_action_node`：无人机解锁、上锁、悬停、返航和降落等动作服务。
- `uav_autonomy_core`：激光安全约束和 RGB-D SLAM 数据中继。
- `uav_mission_executor`：起飞、定高悬停等结构化任务执行节点。

## 主要启动入口

无人机空地协同感知主链：

```bash
ros2 launch uav_bringup uav_coop_bringup.launch.py
```

对应现场一键脚本：

```bash
./src/uav_bringup/scripts/uav_coop_start.sh
```

无人机传感器、飞控与安全能力组合入口：

```bash
ros2 launch uav_bringup uav_platform.launch.py
```

起飞并定高悬停入口默认带安全确认开关：

```bash
ros2 launch uav_bringup uav_takeoff_hold.launch.py confirm_fly:=true
```

## 编译方式

运行环境为 ROS2 Humble。将本目录作为 ROS2 工作空间后执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 主要接口

- `/uav/yolo/detections`：无人机图像目标检测结果，类型为 `vision_msgs/msg/Detection2DArray`。
- `/uav/target_detections`：完成深度投影后的多目标三维检测结果，类型为 `vision_msgs/msg/Detection3DArray`。
- `/uav/odom`：无人机里程计。
- `uav_map`、`uav/odom`、`uav/base_link`：无人机侧主要 TF frame。

## 外部依赖与模型

本提交目录以自研重要代码为主。

主要外部依赖包括：

- ROS2 Humble、MAVROS、Nav/TF、`vision_msgs`、`cv_bridge`、OpenCV；
- Orbbec Astra ROS2 相机驱动；
- RTAB-Map ROS2；
- RKNN Runtime / RKNN Toolkit2。
