# MID360 ↔ D435 静态无靶标标定

本目录保留 2026-08-13 现场标定的可复现处理入口；原始 rosbag、场地地图和派生点云不进入 Git。

## 已验证结果

七组静止双包先被转换为标准 ROS 2 输入：Livox `CustomMsg` 转为 `sensor_msgs/PointCloud2`，D435 RGB 与 `CameraInfo` 原样保留。随后使用官方 `direct_visual_lidar_calibration` 完成预处理、SuperGlue 匹配和 NID 优化。

第 03、05 组被选为一致候选：两者平移差 `0.0354 m`，旋转差 `1.10 deg`。当前实验变换为 `T_lidar_camera`，即把 MID360 `livox_frame` 中的点变换到 D435 `camera_color_optical_frame`：

```text
translation (m):  [ 0.0457007901,  0.0361370568, -0.0116624668]
quaternion (xyzw):[-0.4457588488,  0.4620805681, -0.5419046766,  0.5423282389]
```

该值已通过静态 TF 的唯一发布者检查，但仍是实验外参；在运动/标定板独立验证前，不应作为融合或安全控制的最终依据。

## 离线转换

```bash
python3 -m pip install rosbags numpy
python3 scripts/3d_nav/mid360_d435_offline_calibration.py
```

模块提供 `export_pair(livox_bag, d435_bag, output_bag)`：输入为一组独立 Livox/D435 SQLite rosbag2 目录，输出为一个仅含 `/livox/points`、`/camera/color/image_raw`、`/camera/color/camera_info` 的 ROS 2 bag。输入目录只读，输出目录必须不存在。

之后按 [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration) 的流程运行 `preprocess`、`find_matches_superglue.py`、`initial_guess_auto` 和 `calibrate`。Livox 原始消息没有逐点时间戳时，官方预处理会使用伪时间戳；静止数据可用，但应在报告中保留此限制。

## 部署当前实验值

先确认不存在同一 parent/child 的 `/tf_static` 发布者，再仅启动：

```bash
ros2 run go2_bringup run_mid360_d435_extrinsics.sh
```

该脚本只发布一条 `livox_frame → camera_color_optical_frame` 静态 TF，不启动传感器、导航、PCT、SCAN 或控制发布。

## 与 Go2 手眼标定的关系

`/utlidar/robot_pose` 的 2026-08-12 人工动作验证证明其随前进、后退和转向一致变化，可作为 `MID360 ↔ base_link` 低速 Hand-Eye 采集的独立候选参考。其源消息没有 child frame、速度或协方差，因此最终机体外参仍须以多段轨迹的残差、可观测性和重复性验收。
