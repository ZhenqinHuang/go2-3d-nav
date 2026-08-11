# go2-3d-nav

Unitree Go2 在 Jetson Orin NX 上的三维感知、初定位和规划可行性项目。当前链路以 Livox MID360、FAST-LIO2、Intel RealSense D435、PCT Planner 和 SCAN-Planner 为核心，重点是先取得可复现的数据和离线证据，再逐级开放实机运动与控制。

> **当前状态（2026-08-11）**：正式 12-topic 静止 raw sensor bag 已通过完整性、速率、QoS、时序、静止性和进程清理门禁；`raw_success=true`。两组机器人安装外参尚未标定，因此 `fusion_complete=false`。PCT 目前仅完成 wrapper 与 smoke 坐标回归，SCAN 目前仅完成 Foxy 构建与影子链路，不能宣称三维自主导航已经完成。

## 系统边界

```text
MID360 ──> FAST-LIO2 ──> /Odometry + registered clouds ──┐
                                                         ├─> 受控 rosbag ─> 离线验证
D435 ───────────────────> RGB + depth + camera info ─────┘

全局地图 ─> PCT（离线全局路线） ─> nav_msgs/Path ─┐
                                                   ├─> SCAN（影子局部规划）
实时点云 + 位姿 ───────────────────────────────────┘

SCAN 输出当前不接控制器，不发布运动命令。
```

项目保留原有 Go2 2D Nav2、定位、感知和 Web bridge 模块，但三维升级按独立 staging、固定依赖、只读输入和原子证据目录运行，不覆盖机器人上的 active workspace。

## 已验证里程碑

- 固定 KISS-Matcher、small_gicp、SCAN-Planner 和 PCT Planner 上游 commit。
- 在 ROS 2 Foxy/aarch64 上构建 SCAN、FAST-LIO2 capture staging 和私有 rosbag2 overlay。
- KISS-Matcher + small_gicp 合成点云配准探针通过。
- PCT wrapper 与 Building/MID360 5-case smoke 坐标已通过仓库回归；公开仓库尚无绑定 hash 的外部结果 manifest，因此正式 PCT 结论仍为 provisional。
- SCAN planner-only 影子 launch、bag validator 和三次回放 runner 已具备；真实结构化性能 telemetry 尚未采集。
- 2026-08-11 完成一份 21.905 s、7058 条消息、12 个 topic 的静止全传感器 bag：
  - Livox LiDAR 约 9.99 Hz，IMU 约 200 Hz；
  - FAST-LIO2 三路约 10 Hz；
  - D435 图像约 14.8–15 Hz；
  - 最大位置漂移 1.34 cm，最大偏航漂移 0.00365 rad；
  - SQLite integrity、topic 类型、QoS、frame、时间和清理门禁均通过；
  - 仅缺 `lidar_extrinsic` 和 `d435_extrinsic`。

## 仍需完成

1. 采集受控运动数据并完成两组安装外参标定。
2. 建立 5 个位置 × 4 个朝向的真实 20-case KISS/small_gicp 初定位数据集。
3. 用固定 PCT 场景完成 `4 reachable + 1 unreachable` 正式离线闸门，并保存 result manifest/hash。
4. 对正式 raw sensor bag 执行 SCAN 三次影子回放并补齐结构化 planning/drop/backlog telemetry。
5. 增加 Global View / Local View 双 RViz2 可视化。
6. 所有离线门禁通过后，才进行低速、有人监护的实机规划验证。

## 仓库结构

| 路径 | 作用 |
|---|---|
| `src/Go2_navigation/go2_3d_nav_bringup/` | SCAN 影子启动和三维导航接线 |
| `scripts/3d_nav/` | 构建、采集、PCT、配准、bag 验证和 SCAN benchmark 工具 |
| `config/3d_nav/` | 正式 raw sensor bag 合同与规划配置 |
| `compat/foxy/` | FAST-LIO2、Livox、SCAN、rosbag2 的固定 Foxy 补丁 |
| `manifests/` | 固定第三方 commit 和平台版本 |
| `test/` | fail-closed 合同与回归测试 |
| `docs/` | 项目安排、进展、使用方法、开发日志和现场计划 |

## 快速验证

```bash
git clone https://github.com/ZhenqinHuang/go2-3d-nav.git
cd go2-3d-nav

# 只运行仓库级离线测试，不启动 ROS 节点或控制链。
python3 -m pytest test -q
```

第三方 checkout、现场地图、bag、编译产物和 Jetson staging 不进入公开仓库。首次使用前请阅读 [使用方法](docs/USAGE.md)、[第三方依赖边界](docs/third_party/go2-3d-navigation.md) 和 [第三方通知](THIRD_PARTY_NOTICES.md)。

## 文档

- [项目安排](docs/PROJECT_PLAN.md)
- [项目进展](docs/PROGRESS.md)
- [使用方法](docs/USAGE.md)
- [开发日志](docs/DEVELOPMENT_LOG.md)
- [2026-08-12 受控运动数据采集计划](docs/plans/2026-08-12-controlled-motion-data-collection.md)
- [三维导航设计](docs/plans/2026-08-10-go2-3d-navigation-upgrade-design.md)
- [Foxy 可行性计划](docs/plans/2026-08-10-go2-3d-navigation-foxy-feasibility.md)

## 数据与安全

- 本仓库不保存真实 WebSocket 端点、token、密钥或 `.env` 文件；部署时必须通过环境变量注入。
- 本仓库不保存现场 PCD/PGM、rosbag、标定照片或客户环境信息。
- PCT 当前仅作离线研究验证；其 GPLv2/NOTICE 边界见第三方依赖说明。
- 在 `fusion_complete=true`、真实 20-case 和 SCAN telemetry 完成前，禁止把当前结果描述为生产级三维自主导航。

本仓库尚未声明统一的顶层开源许可证，因此当前公开方式是 source-available，不等同于获得开源许可。第三方依赖通过固定 commit 获取；其许可边界见 `THIRD_PARTY_NOTICES.md`。
