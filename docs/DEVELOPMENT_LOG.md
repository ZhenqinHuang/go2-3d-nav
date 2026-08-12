# 开发日志

本页按仓库提交、设计文档和已保存的验证报告整理。早期条目用于说明技术演进，不代表当前版本仍采用相同实现，也不替代现行门禁。

## 2026-04-18 至 2026-04-24：MID360与FAST-LIO2基础链路

- 建立首版MID360时间同步和Livox驱动配置，仓库记录的早期软件同步误差约40 ms。
- 完成FAST-LIO2建图的首轮集成。
- 增加`/odom`、点云到激光扫描和SLAM数据桥接的早期实现，以及Nav2输入检查脚本。
- 引入并随后替换早期hdl-localization方案，为后续FAST-LIO定位路线做准备。
- 这一阶段的大部分结论后来经过重新实现和实机门禁；不能直接作为当前精度证明。

## 2026-04-28 至 2026-05-10：2D导航、重定位与Web控制

- 将重定位主线切换为FAST-LIO localization并完成首轮实机集成。
- 增加PCD到2D地图流程、Nav2接线、ICP融合和DWB参数调试。
- 逐步修正漂移、擦墙、横向速度配置和lifecycle启动时序。
- 建立一键启动、开机启动、到点播报、局域网Web控制台和服务端双向通信。
- 早期提交记录了室内导航运行结果，但缺少当前3D项目要求的结构化bag、外参和可重复性能证据，因此这里只作为历史背景。

## 2026-07-23：Jetson传感器重构与Go2内载LiDAR实验

- 将MID360、FAST-LIO2地图服务和Jetson网络准备流程改造成可复现工具。
- 记录Go2闭环控制边界，并为机器人内载L2 LiDAR分别验证FAST-LIO2和Point-LIO候选路线。
- Point-LIO实验识别出稀疏回波、时间字段和IMU初始化问题；最终记录动态发散诊断，没有把该候选提升为正式定位源。

## 2026-07-25：FAST-LIVO2隔离部署设计

- 设计独立Foxy工作区、固定第三方依赖、RealSense接入、时间架构和向Humble迁移的边界。
- 明确不覆盖既有Livox、FAST-LIO和导航active workspace。
- 将外参、性能、错误处理和验收条件拆成独立阶段；FAST-LIVO2不作为当前已完成能力宣称。

## 2026-07-28 至 2026-07-29：安全控制网关与统一Web控制台

- 建立Jetson到Go2内载SDK的UDP控制网关、ACK/watchdog和fail-closed sender状态机。
- 增加控制租约、鉴权、急停、姿态命令、允许列表ROS可视化代理和多航点接口。
- 合并局域网控制台与导航前端，同时保持Go2链路断开时控制界面可诊断、不可误发运动。

## 2026-07-30：MID360安装角与坐标体系收敛

- 将MID360约13°安装姿态集中为单一配置源，避免在驱动、FAST-LIO、点云桥和Nav2中重复补偿。
- 增加FAST-LIO body odometry到`base_link`的转换设计与测试。
- 该阶段使用的是工程测量先验；2026-08-12开始采集运动数据，准备以标定结果替换或验证该先验。

## 2026-08-10：三维导航可行性基线

- 冻结 KISS-Matcher、small_gicp、SCAN-Planner 和 PCT Planner commit。
- 建立 ROS 2 Foxy/aarch64 构建探针和 SCAN 最小兼容补丁。
- 完成合成点云配准探针、数值边界和原子结果证据。
- 建立代表性 full-sensor bag 合同，覆盖 topic、type、QoS、frame、TF edge、时间、gap 和 SQLite。
- 增加 planner-only SCAN shadow launch；明确 controller 与 `/cmd_vel` 不进入可行性阶段。
- 增加 PCT 离线 wrapper、原生依赖闭包和可达/不可达结果门禁。

## 2026-08-11：真实 Jetson 采集闭环

- 将 source archive、third-party commit、补丁、build command、environment、install tree 和 runtime ldd 纳入 provenance。
- 建立私有 Livox + FAST-LIO2 staging，修正 component library 与 SDK runtime closure。
- 实现 fail-closed 静止全传感器采集器：进程组、逆序清理、控制静默 watchdog、topic owner/GID/QoS、速率窗口、TF edge 和 SQLite 门禁。
- 通过实机逐项定位并修复：
  - ROS graph/DDS discovery 窗口；
  - FAST/D435 rate probe readiness；
  - Jetson RealSense `align.enable`；
  - D435 640×480 带宽压力，固定为设备支持的 424×240@15；
  - Foxy rosbag2 writer endpoint discovery 与 offered QoS metadata race。
- 私有 rosbag2 production build 和 reader-first → writer-later integration GTest 均通过。
- 完成 21.905 s、7058 条消息、12 topics 的正式静止 raw capture。唯一未满足项为两组机器人安装外参。

## 2026-08-12：静止复核、运动数据与标定路线

- 完成第二份正式静止全传感器采集：20.775 s、6749 条消息、12/12 topics，`raw_success=true`。
  - Livox LiDAR 约 9.97 Hz，IMU 约 200 Hz；
  - FAST-LIO2 三路约 9.8–10.2 Hz；
  - D435 三路图像约 14.8 Hz；
  - 静止位置漂移约 0.0242 m，偏航漂移约 0.0050 rad；
  - SQLite、QoS、frame、时间、控制静默和进程清理门禁全部通过。
- 验证机器人侧 `/utlidar/robot_pose` 到标准 `/unitree/odom` 的只读桥接：约 18.7 Hz，匹配样本的时间戳、位置和姿态逐值一致，桥接不发布 TF 或控制命令。
- 完成一次 75 s 遥控器低速前进、后退、左转、右转动作验证。候选轨迹与控制序列定性一致，但源消息没有真实 child frame、twist 和 covariance，因此仍不能当作独立 body odometry 真值。
- 完成两段 MID360/FAST-LIO2 与 Unitree 候选姿态的受控运动 raw bag：
  - 平移段包含约 0.95–1.08 m 的主要位移激励；
  - 旋转段包含约 50–53° 的主要偏航激励；
  - 两段均通过消息、SQLite 和清理门禁；尚未求解或发布安装外参。
- LiDAR–camera 标定路线确定为 `koide3/direct_visual_lidar_calibration`：
  - 使用 MID360 `PointCloud2`、D435i RGB 和 `CameraInfo`；
  - 非商业研究场景启用 SuperGlue 自动初值，同时保留人工对应点复核；
  - 使用 NID fine registration 求解完整 6DoF；
  - 采集 5–10 段静止多场景 bag，并留出至少 2 段只做验证。
- 官方 Humble 容器当前为 `linux/amd64`；标定将在隔离的 x86 Docker/WSL 环境离线执行，Jetson 继续只负责采集。
- Windows 开发机已启用 WSL 2 与 Docker Desktop Linux engine，并从官方
  `docker/humble/Dockerfile_with_superglue` 构建、验证了隔离镜像
  `go2/direct-visual-lidar-calibration:humble-superglue-02a0dc0`。
  镜像内标定源码固定为 `02a0dc0`，SuperGlue 固定为 `ddcf11f`；ROS 2
  的 7 个标定入口以及 PyTorch、OpenCV、SuperGlue 导入均已通过实测。
- Jetson 项目服务停止后，`/lowcmd` 仍有 bare-DDS publisher/subscriber。
  结合遥控器动作链，将其视为“遥控器意图进入机器狗内部控制器后的低层控制链”；
  不能把发布者直接标成遥控器硬件。采集和标定工具均禁止发布该 topic。

详细步骤见[受控运动数据采集计划](plans/2026-08-12-controlled-motion-data-collection.md)和[LiDAR–camera 标定设计](plans/2026-08-12-lidar-camera-calibration-design.md)。
