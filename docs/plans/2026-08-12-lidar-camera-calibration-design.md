# MID360–D435i 无靶标标定设计

日期：2026-08-12

## 目标

求解MID360雷达坐标系与D435i彩色相机光学坐标系之间的完整6DoF外参，并用未参与优化的数据验证。深度相机内部的color–depth外参由RealSense设备模型提供，本阶段不重复估计。

## 算法选择

主算法使用`koide3/direct_visual_lidar_calibration`：

- 对Livox非重复扫描雷达有官方数据采集和示例；
- 不需要棋盘格或反光板；
- 用环境纹理和几何完成直接视觉–点云配准；
- 支持多段ROS2 bag联合优化；
- NID fine registration输出完整6DoF变换。

本项目是非商业研究，可启用SuperGlue获得自动初值。自动初值不作为唯一证据；同时执行人工3D–2D对应点初值，两条路径独立优化后比较。

Autoware CalibrationTools不作为主方案：它的独立部署仍带有较多Autoware依赖，现有camera–LiDAR工具主要是标记板或人工对应点路线，不如本算法贴合当前无靶标目标。它只保留为结果无法稳定复现时的备选验证工具。

## 运行隔离

- Jetson：只负责传感器启动、bag录制、完整性与hash，不安装标定依赖。
- x86开发机：Docker Desktop + WSL2，运行官方Humble AMD64镜像。
- 输入bag只读挂载；预处理、初值、优化、截图和报告写入新的结果目录。
- 不把bag、现场图像、地图、设备身份或绝对现场路径提交到公开仓库。

## 数据合同

每段bag必须包含：

- MID360 `sensor_msgs/msg/PointCloud2`，保留有效`intensity`；
- D435i RGB `sensor_msgs/msg/Image`；
- 对应RGB profile的`sensor_msgs/msg/CameraInfo`。

每段保持静止10–15 s。正式集合为5–10段不同场景，其中至少2段held-out。场景应同时具备可见纹理和三维几何，避免纯白墙、强反光、玻璃和过近目标占据主要视野。

## 求解与验收

1. 固定镜像digest和工具commit。
2. 用官方Livox样例跑通preprocess、初值、calibrate和viewer。
3. 对自采训练bag生成预处理结果。
4. 分别由SuperGlue和人工对应点产生初值并优化。
5. 检查两次结果差异、优化收敛和点云投影截图。
6. 在held-out bag上复算投影，不重新优化。
7. 明确记录变换方向；同时导出7元组、4×4矩阵和ROS静态TF格式。

任一条件不满足时只保存候选结果，不发布到机器人运行配置。
