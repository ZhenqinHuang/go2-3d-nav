# 2026-08-13：MID360 ↔ D435 静态外参候选

状态：已部署为实验静态 TF；尚未通过运动或标定板独立验收。

- 收集并校验 7 组静止 Livox/D435 双 rosbag；每组单独保存，原始文件保留在受限存储。
- 将 Livox `CustomMsg` 离线转换为 `PointCloud2`，与 D435 RGB、`CameraInfo` 组成统一标定输入。
- 官方 `direct_visual_lidar_calibration` 完成预处理、SuperGlue 匹配、自动初值和 NID 优化。
- 第 03、05 组结果一致：平移差 3.54 cm、旋转差 1.10°；其余五组因匹配/优化结果不一致被排除，不参与平均。
- 选定 `livox_frame → camera_color_optical_frame` 实验变换并核验 `/tf_static` 仅一个发布者。

边界：静止无靶标数据仅形成候选；Livox 预处理使用伪逐点时间，且未完成与机体外参的闭环验证。PCT、SCAN、导航与控制均未随此部署启动。
