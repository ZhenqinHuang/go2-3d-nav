# 开发日志

## 2026-08-13：PCT/SCAN 生产控制台本地实现

- `a70bfc0`：增加 hash 绑定的 PCT 预览/确认与固定后端控制入口。
- `e53b917`：协调 PCT、冻结 SCAN、短 TTL sender 授权和 fail-closed 状态。
- `36a5122`：补齐 SCAN 预检健康证据。
- `864e7ee`：连接 PCT 路线与 SCAN 执行链。
- `13e817d`：建立前端三维导航状态模型、fixture 和健康条数据。
- `17bfab0`：实现 Global View、Local View、Tomogram 进度和目标确认界面。
- `5a705ad`：删除 active Web runtime 中旧二维导航包和界面。
- Task 13 脚本契约先得到预期 `5 failed, 2 passed`，扩展只读云桥和 SCAN 授权契约后为 `10 passed`；完整 interface 套件 `55 passed`，gateway 套件 `78 passed`。安装脚本不再自动启停服务。
- Task 12 完整 Python 回归为 `405 passed`；前端 Vitest 为 `41 passed`，ESLint 无 warning/error，Vite production build 通过。
- 本地开发期间未连接或修改 Jetson，未启动 ROS 节点、systemd 或任何运动接口。
- Task 14 最终全仓 Python 回归 `410 passed`；前端 6 个文件 `41 passed`，lint/build 和 Git Bash 语法检查通过。
- 生成并目检 1440×1000 desktop 与 760×1000 narrow fixture 截图；无水平溢出、按钮裁切、console warning/error 或旧二维标签。
- 验证报告：`docs/verification-report-pct-scan-web-console.md`。Jetson service cutover and physical motion not yet performed.

## 2026-08-12：PCT/SCAN 生产控制台第一批实现

- `a0e7394`：从已验证可行性分支冻结 PCT/SCAN 来源、Foxy 补丁和回归资产；随后补齐 provenance 工具声明的完整关键文件闭包。
- `0de2a42`：新增 schema-2 不可变三维地图 bundle、hash 绑定 active 指针、文件与目录 `fsync` 顺序及启动重校验；保留 schema-1 兼容路径。
- `68bbfab`：拆分 Tomogram build 与只读 route query，共享既有 offline driver 的坐标、原生 closure 和 hash 逻辑。
- 独立只读审查后增加：全路线几何/地图/高度校验、规划后 bundle 二次校验、PCD 单次不可变快照、metadata 交叉 hash、唯一 active 临时指针、dirty PCT 审计 manifest 门禁、最终取消检查和 Windows Git Bash 明确选择。
- 本批最终本地 Python 回归：`355 passed`。现有 `python scripts/map_bundle.py validate maps` 继续通过。
- 未连接或修改 Jetson，未启动 ROS 节点、导航、systemd 或任何运动接口。现场 dirty PCT 审计 manifest 只能在 Task 15 经新授权后生成。

本日志按仓库提交、设计文档和已保存的验证报告整理，并区分设计、代码完成、Jetson staging、服务切换和实机验收。早期条目用于说明技术演进，不代表当前版本仍采用相同实现，也不替代现行门禁。没有保存证据的步骤不得标记为完成；日志不得记录密码、token 或其他凭据。

## 2026-04-18 至 2026-04-24：MID360 与 FAST-LIO2 基础链路

- 建立首版 MID360 时间同步和 Livox 驱动配置，仓库记录的早期软件同步误差约 40 ms。
- 完成 FAST-LIO2 建图的首轮集成。
- 增加 `/odom`、点云到激光扫描和 SLAM 数据桥接的早期实现，以及 Nav2 输入检查脚本。
- 引入并随后替换早期 hdl-localization 方案，为后续 FAST-LIO 定位路线做准备。
- 这一阶段的大部分结论后来经过重新实现和实机门禁；不能直接作为当前精度证明。

## 2026-04-28 至 2026-05-10：2D 导航、重定位与 Web 控制

- 将重定位主线切换为 FAST-LIO localization 并完成首轮实机集成。
- 增加 PCD 到 2D 地图流程、Nav2 接线、ICP 融合和 DWB 参数调试。
- 逐步修正漂移、擦墙、横向速度配置和 lifecycle 启动时序。
- 建立一键启动、开机启动、到点播报、局域网 Web 控制台和服务端双向通信。
- 早期提交记录了室内导航运行结果，但缺少当前 3D 项目要求的结构化 bag、外参和可重复性能证据，因此这里只作为历史背景。

## 2026-07-23：Jetson 传感器重构与 Go2 内载 LiDAR 实验

- 将 MID360、FAST-LIO2 地图服务和 Jetson 网络准备流程改造成可复现工具。
- 记录 Go2 闭环控制边界，并为机器人内载 L2 LiDAR 分别验证 FAST-LIO2 和 Point-LIO 候选路线。
- Point-LIO 实验识别出稀疏回波、时间字段和 IMU 初始化问题；最终记录动态发散诊断，没有把该候选提升为正式定位源。

## 2026-07-25：FAST-LIVO2 隔离部署设计

- 设计独立 Foxy 工作区、固定第三方依赖、RealSense 接入、时间架构和向 Humble 迁移的边界。
- 明确不覆盖既有 Livox、FAST-LIO 和导航 active workspace。
- 将外参、性能、错误处理和验收条件拆成独立阶段；FAST-LIVO2 不作为当前已完成能力宣称。

## 2026-07-28 至 2026-07-29：安全控制网关与统一 Web 控制台

- 建立 Jetson 到 Go2 内载 SDK 的 UDP 控制网关、ACK/watchdog 和 fail-closed sender 状态机。
- 增加控制租约、鉴权、急停、姿态命令、允许列表 ROS 可视化代理和多航点接口。
- 合并局域网控制台与导航前端，同时保持 Go2 链路断开时控制界面可诊断、不可误发运动。

## 2026-07-30：MID360 安装角与坐标体系收敛

- 将 MID360 约 13° 安装姿态集中为单一配置源，避免在驱动、FAST-LIO、点云桥和 Nav2 中重复补偿。
- 增加 FAST-LIO body odometry 到 `base_link` 的转换设计与测试。
- 该阶段使用的是工程测量先验；2026-08-12 开始采集运动数据，准备以标定结果替换或验证该先验。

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
- 通过实机逐项定位并修复 ROS graph/DDS discovery 窗口、FAST/D435 rate probe readiness、Jetson RealSense `align.enable`、D435 640×480 带宽压力，以及 Foxy rosbag2 writer endpoint discovery 与 offered QoS metadata race。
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
- 完成两段 MID360/FAST-LIO2 与 Unitree 候选姿态的受控运动 raw bag：平移段包含约 0.95–1.08 m 的主要位移激励，旋转段包含约 50–53° 的主要偏航激励；两段均通过消息、SQLite 和清理门禁，尚未求解或发布安装外参。
- LiDAR–camera 标定路线确定为 `koide3/direct_visual_lidar_calibration`：使用 MID360 `PointCloud2`、D435i RGB 和 `CameraInfo`；非商业研究场景启用 SuperGlue 自动初值，同时保留人工对应点复核；使用 NID fine registration 求解完整 6DoF；采集 5–10 段静止多场景 bag，并留出至少 2 段只做验证。
- 官方 Humble 容器当前为 `linux/amd64`；标定将在隔离的 x86 Docker/WSL 环境离线执行，Jetson 继续只负责采集。
- Windows 开发机已启用 WSL 2 与 Docker Desktop Linux engine，并从官方 `docker/humble/Dockerfile_with_superglue` 构建、验证隔离镜像 `go2/direct-visual-lidar-calibration:humble-superglue-02a0dc0`。镜像内标定源码固定为 `02a0dc0`，SuperGlue 固定为 `ddcf11f`；ROS 2 的 7 个标定入口以及 PyTorch、OpenCV、SuperGlue 导入均已通过实测。
- Jetson 项目服务停止后，`/lowcmd` 仍有 bare-DDS publisher/subscriber。结合遥控器动作链，将其视为“遥控器意图进入机器狗内部控制器后的低层控制链”；不能把发布者直接标成遥控器硬件。采集、标定和 Web 工具均禁止发布该 topic。

## 2026-08-12：确定 PCT + SCAN 生产 Web 控制台方案

### 决策

- 以本地最新 `codex/go2-nav-web-integration` 提交 `89c2547b6e6bf2918aeb1961d13a1b1d5caca891` 为代码基线。
- 在 `go2-3d-nav` 仓库创建 `Web-console` 分支和独立 worktree。
- 不从零开发控制台；保留现有登录、控制租约、手动运动、姿态、急停、遥测、任务记录、只读 rosbridge 和 UDP 安全运动链。
- 新生产导航后端只使用 PCT + SCAN；后续实施将删除或停用 Nav2、二维 costmap、NavFn/DWB/RPP 和 `NavigateToPose`。
- 现场建图结束后由 Jetson 自动生成并校验 Tomogram，成功后自动进入静止的 `NAV_READY`；操作员确认目标后才允许运动。
- PCT 继续复用 Jetson 上已经跑通的 CUDA 11.4.19 本地兼容环境，并记录它低于上游声明 CUDA 11.7 的证据边界。
- 当前为非商业科研项目，控制台、PCT 和 SCAN 的既有许可证可在保留声明和来源的条件下使用。

### 备份

- 基线 tag：`backup/web-console-base-20260812`。
- 离线 Git bundle：`D:\Github\backups\go2-3d-nav-web-console-base-20260812.bundle`。
- bundle 大小：215,811,500 bytes。
- bundle SHA-256：`2e37f9012fcf172ebb4746730f317f99daa05755ba53c6cfc854097a55149c9c`。
- `git bundle verify`：通过，包含完整历史、基线 tag 和 `Web-console` 分支。

### 基线验证

- Python：`202 passed`。
- 前端 Vitest：`33 passed`，4 个测试文件通过。
- ESLint：0 error，67 条基线 warning。
- TypeScript/Vite 生产构建：通过。
- 前端依赖安装使用 Codex bundled pnpm；构建产生的可再生静态文件变化已恢复，没有混入文档提交。

### 本次文档工作

- 新增生产设计：`docs/plans/2026-08-12-pct-scan-production-web-console-design.md`。
- 新增严格 TDD 实施计划：`docs/plans/2026-08-12-pct-scan-production-web-console-implementation.md`。
- 创建本开发日志并从根 README 链接。
- 独立设计审查发现并修正：PCT 规划/确认 TOCTOU、SCAN freeze 单点依赖、缺少 plan-only 预览、目录未 `fsync` 的断电持久性缺口，以及 Nav2 清理词表不完整。最终设计采用绑定 route/bundle hash 的两阶段确认，并在现有 sender 增加默认拒绝、短 TTL 导航授权。

### 当时边界

- 该文档提交当时只创建分支、备份和文档，没有修改功能代码。
- 该阶段没有连接、启动、停止或修改 Jetson 服务。
- 之后的本地实现进展见本日志顶部；Jetson staging 和实机门禁仍未执行。
