# 开发日志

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

## 2026-08-12：计划

- 先做安全前置和静止复核。
- 采集外参目标、低速动作、20-case 初定位和 SCAN 场景数据。
- 原始数据只做 hash、完整性和双备份，不在现场临时调参数覆盖失败。
- 当天目标是可信数据集，不是自动导航演示。

详细步骤见 [受控运动数据采集计划](plans/2026-08-12-controlled-motion-data-collection.md)。
