# car_yolo 使用说明（给无人机侧）

**当前 `car_yolo` 只完成了“目标检测”这一步，还没有直接输出目标在地图中的 3D/2D 坐标。** 也就是说，现在拿到的是“这个目标出现在图像哪里”，不是“这个目标在地图上哪里”。后面还需要结合相机外参、载体位姿、深度/测距信息，才能真正落图。

---

## 1. 功能概述

`car_yolo` 是基于 RKNN YOLO11 的 ROS2 检测节点。

当前节点直接：

- 从本机摄像头读取图像
- 在 RK3588 上跑 RKNN 推理
- 发布标准检测结果 `vision_msgs/Detection2DArray`
- 发布带框可视化图像 `sensor_msgs/Image`
- 发布当前推理帧率 `std_msgs/Float32`

---

## 2. 启动方式

### 2.1 编译

在工作空间下：

```bash
colcon build --packages-select car_yolo
source install/setup.bash
```

### 2.2 启动

```bash
ros2 launch car_yolo yolo_detector.launch.py
```

### 2.3 常用可改参数

```bash
ros2 launch car_yolo yolo_detector.launch.py \
  camera_device:=/dev/video21 \
  camera_frame_id:=camera_link \
  model_path:=/home/elf/rknn/yolo11/model/yolo11n.rknn \
  target:=rk3588 \
  timer_hz:=15.0
```

参数说明：

- `model_path`：RKNN 模型路径
- `target`：推理目标平台，当前默认 `rk3588`
- `device_id`：RKNN 设备 ID，一般留空
- `camera_device`：摄像头设备节点，例如 `/dev/video21`
- `camera_frame_id`：检测结果所属坐标系，当前默认 `camera_link`
- `timer_hz`：节点处理频率，默认 `15 Hz`

---

## 3. 当前输出话题

### 3.1 `/yolo/detections`

- **消息类型：** `vision_msgs/msg/Detection2DArray`
- **作用：** 发布当前这一帧的所有检测框
- **这是后续做目标定位时最核心的话题**

可以这样看：

```bash
ros2 topic echo /yolo/detections
```

#### 3.1.1 顶层结构

`Detection2DArray` 主要包含：

- `header`
  - `stamp`：这帧检测结果对应的时间戳
  - `frame_id`：检测结果所属坐标系，当前由参数 `camera_frame_id` 指定，默认是 `camera_link`
- `detections[]`
  - 一个数组，每个元素对应一个检测目标

#### 3.1.2 每个 `detections[i]` 代表什么

每个目标是一个 `vision_msgs/msg/Detection2D`，当前节点里实际填了这些关键字段：

- `header.stamp`
  - 这个检测的时间戳
  - 和外层数组的时间一致
- `header.frame_id`
  - 这个检测所属坐标系
  - 当前也是 `camera_link`
- `id`
  - 当前帧内的序号字符串，例如 `"0"`、`"1"`
  - **注意：这不是跨帧稳定跟踪 ID**，只是这一帧里临时编号，下一帧会重新编号
- `bbox`
  - 2D 检测框
- `results[]`
  - 分类结果列表
  - 当前实现里只放了一个最高置信度类别

#### 3.1.3 `bbox` 里的每个量是什么意思

`bbox` 表示图像里的矩形框，当前节点填充方式如下：

- `bbox.center.position.x`
  - 检测框中心点横坐标，单位：**像素**
- `bbox.center.position.y`
  - 检测框中心点纵坐标，单位：**像素**
- `bbox.center.theta`
  - 当前固定写 `0.0`
  - 这里**暂时没有朝向语义**，可以忽略
- `bbox.size_x`
  - 检测框宽度，单位：**像素**
- `bbox.size_y`
  - 检测框高度，单位：**像素**

如果想还原左上/右下角：

```text
x_min = center_x - size_x / 2
y_min = center_y - size_y / 2
x_max = center_x + size_x / 2
y_max = center_y + size_y / 2
```

#### 3.1.4 `results[0]` 里的每个量是什么意思

当前每个检测只塞了一个最高分候选：

- `results[0].hypothesis.class_id`
  - 类别名字符串
  - 例如：`person`、`car`、`bottle` 等
- `results[0].hypothesis.score`
  - 该类别的置信度，范围通常在 `0 ~ 1`

也就是说，一个检测目标当前最该关心的是这四样：

- 时间戳 `header.stamp`
- 坐标系 `header.frame_id`
- 框中心/大小 `bbox`
- 类别与置信度 `results[0].hypothesis.class_id / score`

#### 3.1.5 一个简化理解例子

如果收到一条检测：

```text
class_id = person
score = 0.91
center_x = 320
center_y = 180
size_x = 100
size_y = 220
frame_id = camera_link
```

含义就是：

- 在 `camera_link` 对应这路图像里
- 时间戳对应的那一帧
- 检测到一个 `person`
- 置信度 0.91
- 框中心在图像像素 `(320, 180)`
- 框大小约 `100 x 220` 像素

这仍然只是**图像平面信息**，还不是地图坐标。

---

### 3.2 `/yolo/image_annotated`

- **消息类型：** `sensor_msgs/msg/Image`
- **作用：** 发布带检测框和类别标注的图像
- **用途：** 主要用于调试和可视化，不建议直接拿它做定位计算

可以在rqt里看。

或者自己订阅后转 OpenCV 显示。

这个话题更像“人眼确认检测有没有跑对”。

---

### 3.3 `/yolo/debug_fps`

- **消息类型：** `std_msgs/msg/Float32`
- **作用：** 当前推理帧率
- **用途：** 仅调试性能

比如：

```bash
ros2 topic echo /yolo/debug_fps
```

这个值对定位本身没直接帮助，但能看系统负载和实时性是否够用。

---

## 4. 当前坐标系语义

### 4.1 当前检测结果在哪个坐标系里？

`/yolo/detections.header.frame_id` 当前默认写的是：

```text
camera_link
```

它表达的是：

- 这批检测结果来源于相机视角
- 这不是 `map` 坐标系
- 这也不是 `odom` 或 `base_link` 下的直接位置结果

严格说，当前 `Detection2DArray` 里的框坐标本质上是**像素平面坐标**，`frame_id` 只是告诉你“这些检测属于哪路相机/哪个传感器参考系”。

### 4.2 车端目前已有的位姿链

车端当前已有：

- `/odom`：`nav_msgs/Odometry`
- TF：`odom -> base_footprint`
- URDF 固定 TF：`base_footprint -> base_link`
- URDF 中还定义了：`laser_link`
- **当前还没有在 URDF 里正式定义 `camera_link` 的安装位姿**

这个点很关键：

> 现在检测消息里虽然写了 `camera_link`，但如果 TF 树里没有真实、正确的 `camera_link -> base_link` 外参，那就没法严肃地把检测结果投到车体坐标系，更别说 `odom/map`。

所以后续若要定位，**第一优先级不是瞎算，而是把相机外参补齐。**

---

## 5. 后续怎么确定“目标在地图中的位置”

核心逻辑就一句话：

> **2D 检测框 + 相机模型 + 深度/距离 + 载体位姿 + 坐标变换 = 地图中的目标位置**

当前 `car_yolo` 只提供了前面第一块：**2D 检测框**。

要落到地图上，至少还需要下面这些条件。

### 5.1 必备条件一：相机内参

需要知道相机标定参数：

- 焦距 `fx, fy`
- 主点 `cx, cy`
- 畸变参数

用途：

- 把像素点 `(u, v)` 转成相机坐标系下的一条视线方向
- 没有内参，就只能“看着像”，不能严肃反投影

ROS 里通常来自：

- `/camera_info`
- 或标定文件

---

### 5.2 必备条件二：相机外参

需要知道相机相对于机体的安装位姿，例如：

- `base_link -> camera_link`
  或
- `camera_link -> base_link`

本质上要知道：

- 相机装在车/无人机哪里
- 朝哪个方向
- 高度、偏移、俯仰角是多少

---

### 5.3 必备条件三：目标距离信息

#### 方案 A：深度相机 / RGB-D

最直接。

- 在检测框中心取深度值
- 或在框内做深度中值滤波
- 得到目标到相机的距离

然后就能从像素点反投影到相机 3D 点。

#### 方案 B：激光雷达配准

如果目标能和点云/雷达观测关联：

- 先根据检测框得到视线方向
- 再和雷达点云、地面、障碍点进行关联
- 选取对应 3D 点或目标簇中心

#### 方案 C：已知目标高度/尺寸做单目估距

例如目标是标准尺寸的标志物、二维码板、已知直径圆环等。

- 利用目标真实尺寸
- 结合成像大小估算距离

这个方案能用，但误差通常比前两种大。

#### 方案 D：假设目标落在已知平面上

如果明确目标在地面上，可以：

- 用检测框底边中点作为“接地点”近似像素
- 通过相机光线与地面平面求交
- 得到目标在地面坐标系的位置

---

### 5.4 必备条件四：载体当前位姿

还需要知道检测发生时载体在全局中的姿态和位置。

比如：

- 车端：`odom` / `map` 下位姿
- 无人机端：飞控/SLAM 输出的机体位姿

注意一定要和检测消息时间戳对齐：

- 用检测消息 `header.stamp`
- 去 TF 或位姿缓存里查对应时刻的变换

别拿“当前时刻位姿”去配“几百毫秒之前的检测”，那种做法很快就会把目标点甩飞。

---

## 6. 一条推荐的落图流程

### 流程 1：先从检测框得到目标视线

输入：

- `/yolo/detections`
- 相机内参

对每个检测目标：

1. 取框中心 `(u, v)`
2. 用内参把 `(u, v)` 反投影成相机坐标系下一条单位方向射线

输出：

- `camera_link` 下目标方向向量

### 流程 2：补距离，得到相机系 3D 点

根据手头传感器选择一种：

- 深度相机：直接取深度
- 雷达：做视线与点云关联
- 地面假设：做视线与地面平面求交
- 已知尺寸目标：单目估距

输出：

- `camera_link` 下目标点 `P_camera = [x, y, z]`

### 流程 3：变换到机体系

使用外参：

```text
P_base = T_base_camera * P_camera
```

输出：

- `base_link` 下目标位置

### 流程 4：变换到全局地图系

再结合检测时刻的机体位姿：

```text
P_map = T_map_base * P_base
```

### 流程 5：做多帧融合

单帧结果通常不稳，建议至少做：

- 同类目标的时间窗聚类
- 连续多帧平均/滤波
- 置信度门限
- 重复观测去重

否则地图上会长出一片“目标星云”，很艺术，但没法比赛。

---

## 7. 当前版本限制

当前 `car_yolo` 的限制：

1. **只输出 2D 检测，不输出目标 3D 坐标**
2. **当前没有稳定跨帧跟踪 ID**，`detection.id` 只是单帧序号
3. **当前没有输出目标速度、朝向、尺寸估计**
4. **当前节点直接开本机 `/dev/videoX`**，不是订阅 ROS 图像流
5. **当前 `camera_link` 只是消息里写的 frame_id，TF 外参链还需要补完整**
6. **没有与地图/SLAM/点云做融合**
7. **类别集合当前沿用 COCO 80 类**，如果比赛目标不是 COCO 类，后面需要换模型或重训

---


