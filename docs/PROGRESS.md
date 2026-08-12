# 项目进展

更新日期：2026-08-12；公开代码基线：`6759558`，采集工具后续修复仍在隔离分支验证

## 总览

| 模块 | 当前结论 | 下一步 |
|---|---|---|
| Foxy 构建与 provenance | Ready | 保持固定 source archive、sidecar 和 build manifest |
| MID360 + FAST-LIO2 | 静止采集 Ready；平移/旋转 raw bag 已取得 | 补充横移段并求解 LiDAR–base 外参 |
| RealSense D435 | 424×240@15 raw capture Ready | 采集 5–10 段无靶标 RGB–LiDAR 静止 bag |
| 私有 rosbag2 | production build + reader-first integration GTest 通过 | 用于所有正式运动 bag |
| KISS + small_gicp | 合成配准 probe 通过 | 用真实 20-case 验证精度和拒绝逻辑 |
| PCT | wrapper 与 smoke 坐标回归通过；正式结果仍 provisional | 完成固定 `4 reachable + 1 unreachable`，保存外部 result manifest/hash |
| SCAN | Foxy 构建、planner-only launch 和 benchmark runner 完成 | 真实 bag、结构化 telemetry 和三次回放尚未完成 |
| LiDAR–camera 标定 | 算法与数据合同已确定，尚未部署完成 | Docker官方样例→自采bag预处理→自动/人工双初值→NID精配准 |
| 传感器融合 | 未完成 | 缺 LiDAR–base 与 LiDAR–camera 外参及 held-out 验证 |
| 三维控制 | 未开放 | 离线与影子门禁通过前保持断开 |

## 2026-08-11 正式静止采集

- `status=success`
- `raw_success=true`
- `fusion_complete=false`
- 21.905 s，7058 条消息，12 个固定 topic
- SQLite integrity：通过
- offered QoS metadata：12/12 非空
- Livox LiDAR：约 9.99 Hz；IMU：约 200 Hz
- FAST-LIO2：Odometry 和两路点云约 10 Hz
- D435：color/depth/aligned depth 约 14.8–15 Hz
- 静止位置漂移：约 0.0134 m
- 静止偏航漂移：约 0.00365 rad
- 控制 topic：全程无消息
- 采集进程：全部清理，ROS graph 恢复基线

Validator 唯一缺失项：

1. `body/base_link -> livox_frame/livox_lidar`
2. `body/base_link -> camera_link/d435i_link`

因此该 bag 可以进入离线外参和数据质量分析，但不能作为融合完成或生产导航的证明。

## 2026-08-12 实机数据进展

- S00静止复核：20.775 s、6749条消息、12/12 topics，`raw_success=true`，SQLite完整。
- Unitree Pose只读桥接：输入约18.71 Hz、输出约18.71 Hz；共同时间戳的位姿逐值一致。
- 75 s人工动作验证覆盖前进、后退、左转和右转，轨迹与控制事件顺序一致。
- 手眼平移段与旋转段均成功封存，具备约1 m平移和约50°偏航激励。
- 这些数据证明采集链和候选轨迹可用，但没有独立证明`unitree_base_link`语义，不能直接宣称 LiDAR–base 外参已经标定。
- LiDAR–camera选择无靶标 `direct_visual_lidar_calibration`；正式结果必须同时通过自动/人工初值一致性、NID收敛和held-out投影检查。

## 已知限制

- PCT 上游要求 CUDA ≥11.7；当前 Jetson 为 CUDA 11.4.19，现有结果属于不受上游支持的兼容性证据。
- RealSense source/tag/package 显示 4.0.1，runtime banner 显示 4.1.0；已如实记录，后续应统一。
- D435 启动阶段曾出现少量 exposure/gain `HW not ready` 和 USB temporary warning；正式 424×240@15 数据稳定，仍需持续观察。
- SCAN `DataDisp` 尚不能提供 cycle id、结果和完整规划耗时，不能用 B-spline 到达时间代替 planning p95。
- 当前没有真实 KISS/small_gicp 20-case、PCT 正式 `4 reachable + 1 unreachable` 结果 manifest、完整 SCAN telemetry 或已验证机器人安装外参。
- 官方 `direct_visual_lidar_calibration:humble` 镜像为 AMD64，不能在 Jetson ARM64 原生运行；采用开发机 Docker/WSL 离线标定。

## 质量状态

- 原功能基线：369 passed，1 skipped（提交 `6759558` 时）
- 公开发布候选（含脱敏合同）：373 passed，1 skipped
- rosbag2 reader-first → writer-later integration：1/1 passed
- 独立复审：静止 raw capture Ready；融合与生产导航 Not Ready
