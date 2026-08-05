# KFS Alignment - 视觉对齐系统

基于 ROS 2 Jazzy 的 KFS 立方体视觉识别、PnP 位姿求解、RViz2 可视化和底盘闭环对齐控制系统。

- **相机**: 海康威视工业相机 (MVS SDK) / USB 相机 / ROS Topic
- **检测**: YOLO OBB + Pose 级联检测 → 立方体四角点
- **位姿**: PnP (IPPE_SQUARE) + LM 优化 + 多帧 BA
- **控制**: PID 四轴闭环 (X/Y/Z/Yaw)，支持积分高度抬升
- **可视化**: RViz2 实时显示

---

## 目录

- [环境要求](#环境要求)
- [克隆后必改项](#克隆后必改项)
- [快速开始](#快速开始)
- [相机配置](#相机配置)
- [参数说明](#参数说明)
- [Yaw 对齐补偿](#yaw-对齐补偿)
- [灰度模式](#灰度模式)
- [仓库维护建议](#仓库维护建议)
- [常见问题](#常见问题)

---

## 环境要求

| 依赖 | 说明 |
|------|------|
| Ubuntu 24.04 | 其他版本未测试 |
| ROS 2 Jazzy | `apt install ros-jazzy-desktop` |
| Python 3.12 | 系统自带 |
| OpenCV | `pip install opencv-python` |
| PyTorch | `pip install torch` (CPU) 或 CUDA 版本 |
| Ultralytics | `pip install ultralytics` |
| SciPy | `pip install scipy` |
| **海康 MVS SDK** | 仅 `input.mode: hikvision` 时需要，见下方 |

### 海康 MVS SDK 安装（可选）

如果你使用海康工业相机：
1. 从 [海康机器人官网](https://www.hikrobotics.com/cn/machinevision/service/download/?module=0) 下载 Linux 版 MVS
2. 解压安装到 `/opt/MVS/`
3. 无需额外配置环境变量，代码会自动处理

> **注意**: 不装 MVS SDK 也可以使用 USB 相机模式或 ROS Topic 模式。

---

## 克隆后必改项

别人克隆你的仓库后，**必须修改以下内容**才能运行：

### 1. YOLO 模型路径

编辑 `src/kfs_alignment/config/cube_pose_estimator.yaml`：

```yaml
yolo:
  obb_model_path: "/home/<用户名>/kfs_alignment/src/kfs_alignment/models/obb/best.pt"
  pose_model_path: "/home/<用户名>/kfs_alignment/src/kfs_alignment/models/pose/best.pt"
```

当前配置使用的是**绝对路径**，必须改成克隆者自己的 home 目录。如果想减少迁移成本，后续可以把代码改成从 ROS package share 目录解析模型路径。

### 2. 相机内参（重要！）

同样是 `cube_pose_estimator.yaml`，两个参数必须根据实际相机标定：

```yaml
camera:
  intrinsics:
    fx: 833.6   # ← 用你的标定结果替换
    fy: 832.9
    cx: 637.7
    cy: 350.0
  distortion: [-0.053, 0.240, -0.001, 0.002, -0.307]  # ← 用你的标定结果替换
```

> **不校准直接跑会导致 PnP 位姿严重偏差**。建议用棋盘格标定板 + OpenCV `cv2.calibrateCamera()` 获取内参。

### 3. 立方体尺寸

```yaml
target:
  cube_size_mm: 350.0   # ← 改成你实际 KFS 立方体的边长 (mm)
```

### 4. CUDA / CPU 推理

```yaml
yolo:
  device: "cpu"    # 有 NVIDIA GPU + CUDA 则改成 "cuda"
```

### 5. 输入模式

```yaml
input:
  mode: "hikvision"   # hikvision | usb | topic
```

---

## 快速开始

```bash
# 1. 进入工作空间
cd ~/kfs_alignment

# 2. 编译（只编译 kfs_alignment，不要全编）
colcon build --packages-select kfs_alignment

# 3. 加载环境
source install/setup.bash

# 4. 关闭 MVS 客户端（如果开着的话）
pkill MVS

# 5. 启动
ros2 launch kfs_alignment kfs_align.launch.py
```

启动后会自动打开 RViz2 窗口，可以看到：
- 立方体角点（红/绿/蓝/黄圆点）
- 立方体中心位姿（坐标轴）
- 实时 FPS

如果只想启动视觉节点和融合节点，可以使用：

```bash
ros2 launch kfs_alignment cube_pose_estimator_with_fusion.launch.py
```

---

## 相机配置

程序通过 `input.mode` 选择图像来源：

```yaml
input:
  mode: "hikvision"   # hikvision | usb | topic
```

改完配置后重新编译并 source：

```bash
colcon build --packages-select kfs_alignment
source install/setup.bash
```

### 海康相机 (`hikvision`)

海康工业相机走 MVS SDK，不走普通 `/dev/video*` 的 OpenCV 摄像头接口。使用前需要做这些事：

1. 安装海康 MVS SDK，默认安装路径应为 `/opt/MVS/`。
2. 插好相机，确认 MVS Viewer 里能看到相机并正常出图。
3. 启动本程序前关闭 MVS Viewer，否则 SDK 可能报设备被占用。
4. 在 YAML 中把 `input.mode` 改成 `"hikvision"`。
5. 根据现场亮度调 `exposure_time` 和 `gain`。

```yaml
input:
  mode: "hikvision"
hikvision:
  camera_index: 0         # 第几个海康相机（0 开始）
  exposure_time: 80000.0  # 曝光时间 (微秒)，越大越亮，但运动拖影也越明显
  gain: 2.0               # 模拟增益，越大越亮，但噪点也越多
  frame_rate: 30.0        # 目标帧率
  timeout_ms: 1000        # 取帧超时
```

调亮度优先调 `exposure_time`，不够再加 `gain`。如果目标或机器人运动较快，曝光不要一味加大，否则图像会亮但边缘会糊，YOLO 角点和 PnP 会抖。

常见问题：

- `MV_E_ACCESS_DENIED`: 相机被 MVS Viewer 或其他程序占用，先执行 `pkill MVS`，或者关掉所有正在用相机的软件。
- 找不到 MVS Python 模块: 确认 `/opt/MVS/Samples/64/Python/MvImport` 存在；代码会自动把这个路径加入 `sys.path`。
- 找不到动态库: 确认 `/opt/MVS/lib/64/libMvCameraControl.so` 存在；代码会自动设置 `MVCAM_COMMON_RUNENV=/opt/MVS/lib`。
- 多个海康相机同时接入: 修改 `hikvision.camera_index`，从 `0` 开始试。

### USB 相机 (`usb`)

普通 USB 相机走 OpenCV `VideoCapture`，也就是 Linux 下常见的 `/dev/video0`、`/dev/video1` 这类设备。使用前需要做这些事：

1. 插上 USB 相机。
2. 查看设备号：

```bash
ls /dev/video*
```

3. 如果不确定哪个设备是目标相机，可以临时用播放器或 OpenCV 小脚本测试；通常第一个摄像头是 `camera_id: 0`，也就是 `/dev/video0`。
4. 在 YAML 中把 `input.mode` 改成 `"usb"`。
5. 设置相机支持的分辨率和帧率。

```yaml
input:
  mode: "usb"
usb:
  camera_id: 0       # /dev/video0 对应 0，/dev/video1 对应 1
  width: 128         # 改成相机实际支持的宽度
  height: 1024       # 改成相机实际支持的高度
  fps: 30.0
  backend: "any"     # any | v4l2，Linux 下遇到兼容问题可试 v4l2
  auto_exposure: false
  exposure: -2.0     # OpenCV 曝光单位依赖相机驱动，不同相机含义可能不同
  gain: -1.0         # <0 表示不主动设置 gain
```

USB 相机的曝光参数最不统一：有的驱动用负数档位，有的用毫秒，有的根本不接受设置。所以如果画面亮度不对，先确认相机驱动是否接受这些参数。程序启动时会打印 readback 的 `auto_exposure`、`exposure`、`gain`，可以看实际有没有设置成功。

更重要的是，相机内参必须针对当前 USB 相机重新标定。不同 USB 相机的焦距、主点和畸变参数都不一样，不能直接沿用海康相机或其他相机的参数。完成棋盘格/标定板标定后，把结果写回 YAML：

```yaml
camera:
  intrinsics:
    fx: 833.61463566
    fy: 832.9014869
    cx: 637.7242648
    cy: 350.0573426
  distortion: [-0.0529944, 0.23989666, -0.00135811, 0.00179641, -0.30690112]
```

这里的 `fx/fy/cx/cy` 和 `distortion` 必须换成当前 USB 相机在当前分辨率下的标定结果。分辨率变了，也建议重新标定或至少确认内参是否需要缩放。

常见问题：

- `Failed to open USB camera id=0`: `camera_id` 不对，或者相机正在被其他程序占用。
- 分辨率设置后不生效: 相机不支持该分辨率，换成设备支持的组合。
- 延迟很大: 降低分辨率或帧率，或者把 `backend` 改成 `"v4l2"` 试试。
- 画面是灰度还是彩色: 由启动参数 `use_grayscale` 控制；USB 相机本身仍按 BGR 读取，节点会在送入 YOLO 前按需转灰度。

### ROS Topic (`topic`)

```yaml
input:
  mode: "topic"
image_topic: "/camera/color/image_raw"
```

---

## 参数说明

### PID 控制参数

在 `cube_pose_estimator.yaml` 中配置（`[kp, ki, kd]` 格式）：

```yaml
pid:
  x: [1.0, 0.0, 0.1]      # 前后 (X)
  y: [1.0, 0.0, 0.15]     # 左右 (Y)
  z: [0.5, 0.0, 0.1]      # 高度 (Z)，建议用小 P
  yaw: [1.0, 0.0, 0.1]    # 偏航 (Yaw)
```

### 安全限幅

```yaml
limit:
  lift_max_mm: 150.0       # 抬升机构最大伸出高度
  lift_min_mm: 0.0         # 最小高度
  linear_x: 0.5            # X 轴最大速度 (m/s)
  linear_y: 0.5
  linear_z: 0.1            # Z 轴速度要小
  angular_z: 1.0           # 最大角速度 (rad/s)
```

### 目标位姿

```yaml
target:
  distance: 0.8            # 目标停止距离 (米)
  yaw: 0.0                 # 目标偏航角 (弧度)
  y_offset: 0.0            # Y 轴物理偏置 (米)
  z_offset: 0.0            # Z 轴物理偏置 (米)
```

`distance`、`y_offset`、`z_offset` 用的是视觉节点发布出来的 FLU 坐标：

- `x`: 前后深度，正方向向前
- `y`: 左右偏移，正方向向左
- `z`: 高度偏移，正方向向上

### PnP 求解

```yaml
pnp:
  method: "IPPE_SQUARE"    # IPPE_SQUARE | ITERATIVE | SQPNP
  min_face_size_px: 30.0   # 面太小时跳过 (像素)
  reproj_error_max_px: 100.0  # 重投影误差阈值
  refine: "LM"             # NONE | LM (Levenberg-Marquardt)
  ba_window_size: 1        # 多帧 BA 窗口 (>1 引入滞后)
```

## Yaw 对齐补偿

控制节点在 [kfs_align_controller_node.py](src/kfs_alignment/kfs_alignment/kfs_align_controller_node.py) 中会从 `/cube_pose/pose` 的四元数取出欧拉角：

```python
rx, ry, rz = R.from_quat(q).as_euler('xyz', degrees=False)
raw_yaw = rz
current_yaw = raw_yaw + np.pi / 2
error_yaw = (target_yaw - current_yaw + np.pi) % (2 * np.pi) - np.pi
```

这里的 `current_yaw = raw_yaw + pi/2` 是一个坐标建模补偿，不是随便加的经验值。

对齐控制的标准可以理解为：**物体的 X 轴需要和机器人坐标系的 X 轴重合**。但是当前 KFS 立方体建模时使用的目标坐标轴，与机器人底盘使用的 FLU 坐标轴在 yaw 方向上天然相差 `pi/2`。也就是说，RViz2 里看起来物体已经和机器人正对时，直接从 PnP 姿态换出来的 `raw_yaw` 仍然会差大约 90 度。

所以控制前要把这个建模差异补偿回来：

```text
current_yaw = raw_yaw + pi/2
```

补偿后，`target.yaw: 0.0` 才表示“物体 X 轴与机器人 X 轴对齐”。这一点在 RViz2 里看坐标轴最直观：当 KFS 模型坐标轴和机器人坐标轴的朝向关系正确时，补偿后的 yaw 误差会收敛到 0 附近。如果将来重新定义了 KFS 模型坐标轴、换了角点顺序、或者把机器人控制坐标改成了别的约定，这个补偿量也要一起复查。

## 灰度模式

灰度模式现在不需要单独的 `yolo_detector_grey.py`。主检测器 [yolo_detector.py](src/kfs_alignment/kfs_alignment/yolo_detector.py) 已经同时支持灰度图和 BGR 图：

- `use_grayscale: true` 时，视觉节点先把 BGR 图转成单通道灰度，再交给 detector；
- detector 内部会把灰度图复制成 3 通道，保证 Ultralytics YOLO 输入格式兼容；
- RViz2 可视化底图也会显示为黑白图，但角点、框线、坐标轴仍然用彩色绘制。

启动文件里默认会传入：

```python
{"use_grayscale": use_grayscale}
```

因此灰度/彩色切换应该通过 launch 参数或 YAML 参数完成，而不是维护两份 detector 代码。

---

## 话题接口

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/cube_pose/pose` | `PoseStamped` | 发布 | 立方体中心位姿 |
| `/cube_pose/face_corners_3d` | `PolygonStamped` | 发布 | 立方体面四角点 (3D) |
| `/cube_pose/visualization` | `Image` | 发布 | 可视化图像 |
| `/cube_pose/markers` | `MarkerArray` | 发布 | RViz 标记 |
| `t0x0101_action` | `Float32MultiArray` | 发布 | 底盘速度指令 `[vx, vy, wz]` |
| `t0x0102_` | `Float32MultiArray` | 发布 | 抬升高度 `[h, h, h, h]` (mm) |

## 仓库维护建议

这个仓库是 ROS 2 / colcon 工作空间，真正需要长期维护的主要是：

- `src/kfs_alignment/kfs_alignment/`: Python 源码
- `src/kfs_alignment/config/`: YAML 和 RViz 配置
- `src/kfs_alignment/launch/`: 启动文件
- `src/kfs_alignment/models/`: 当前运行依赖的 YOLO 权重
- `src/kfs_alignment/package.xml` 和 `src/kfs_alignment/setup.py`
- `README.md`、`.gitignore` 等仓库说明和配置

下面这些通常不应该提交到 Git：

- `build/`: colcon 构建缓存
- `install/`: colcon 安装结果
- `log/`: colcon 日志
- `__pycache__/`、`*.pyc`、`*.egg-info/`: Python 生成文件

如果这些文件已经被 Git 跟踪，仅靠 `.gitignore` 不会把它们移出版本库。推荐执行：

```bash
git rm -r --cached build install log
git add .gitignore
```

---

## 常见问题

### Q: 启动报 `FileNotFoundError: OBB model not found`
**A**: YOLO 模型路径是绝对路径，改成你自己的 home 目录。

### Q: 启动报 `No CUDA GPUs are available`
**A**: 把 `yolo.device` 从 `"cuda"` 改成 `"cpu"`。

### Q: 海康相机报 `MV_E_ACCESS_DENIED (0x80000203)`
**A**: MVS 客户端还开着，关掉它：`pkill MVS`。

### Q: 图像很暗
**A**: 增大 `hikvision.exposure_time`（单位微秒），30fps 下最大约 30000。

### Q: 编译报 `hikvision_ros2_driver` 相关的错误
**A**: 用 `colcon build --packages-select kfs_alignment`，不要把无关包一起编译。如果本地工作空间里还有旧的 C++ 海康驱动目录，可以先移出工作空间或加 `COLCON_IGNORE`。

### Q: RViz 没有显示
**A**: 确认 `rviz` 启动参数是 `true`，检查 `config/cube_pose_estimator.rviz` 是否存在。

---

## 项目结构

```
kfs_alignment/
├── src/kfs_alignment/
│   ├── kfs_alignment/
│   │   ├── __init__.py
│   │   ├── cube_pose_node.py              # 主视觉节点
│   │   ├── hikvision_camera.py            # 海康 MVS SDK 封装
│   │   ├── yolo_detector.py               # YOLO 级联检测
│   │   ├── pnp_solver.py                  # PnP 位姿求解
│   │   ├── kfs_align_controller_node.py   # PID 底盘控制
│   │   ├── pose_fusion_node.py            # 多源位姿融合
│   │   └── geometry_utils.py              # 几何工具
│   ├── config/
│   │   ├── cube_pose_estimator.yaml       # 主参数文件
│   │   ├── cube_pose_estimator.rviz       # RViz 配置
│   │   └── cube_pose_fusion.yaml          # 融合参数
│   ├── launch/
│   │   ├── kfs_align.launch.py            # 主启动文件
│   │   └── cube_pose_estimator_with_fusion.launch.py
│   ├── models/
│   │   ├── obb/best.pt                    # YOLO OBB 模型
│   │   └── pose/best.pt                   # YOLO Pose 模型
│   ├── setup.py
│   └── package.xml
├── CLAUDE.md
├── .gitignore
└── README.md
```
