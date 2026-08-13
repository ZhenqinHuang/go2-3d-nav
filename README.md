# Go2 PCT + SCAN Navigation Workspace

Unitree Go2 的现场三维建图、PCT 全局规划、SCAN 局部闭环、安全运动网关和局域网 Web 控制工程。

```text
MID360S -> FAST-LIO2 -> immutable PCD/Tomogram bundle
                         -> PCT route preview
                         -> operator confirms exact route + bundle hash
                         -> frozen-by-default SCAN -> /cmd_vel
                         -> Jetson UDP sender -> internal gateway -> Go2
```

`NAV_READY` 只表示三维定位和 SCAN 已就绪，机器人仍保持零速。只有持有控制租约的操作员确认当前 PCT 预览后，后端才短时授权同一条路线运动。浏览器不能发布 ROS topic，也不能选择任意 ROS service 名称。

## 操作入口

| 操作 | 命令 |
|---|---|
| 系统检查 | `bash scripts/check_system.sh` |
| 启动现场建图 | Web 控制台“开始建图” |
| 启动冻结的 PCT/SCAN | `bash scripts/start_navigation.sh` |
| 安全停止 | `bash scripts/stop_all.sh` |
| Web 控制台 | `http://192.168.0.101:8080` |
| 离线界面 fixture | `http://127.0.0.1:8080/?fixture=1` |

建图进程由 Web 控制台单一持有；`scripts/start_mapping.sh` 仅用于拒绝旧的命令行建图流程。其余根目录脚本是稳定的 shell 入口。安装脚本只构建和安装文件，不自动启用、启动或重启服务。

## 目录

```text
Go2_Nav_ws/
├── docs/                    架构、部署、运维、计划和验证报告
├── maps/                    schema-2 三维 bundle 与 active.json
├── scripts/                 稳定操作入口及 PCT/bundle 工具
├── src/
│   ├── Go2_bringup/         PCT/SCAN 启动、检查和停止
│   ├── Go2_navigation/      SCAN Foxy bringup 与安全配置
│   ├── Go2_Slam/            FAST-LIO2 建图接入
│   ├── Go2_localization/    三维定位和 odom TF
│   ├── Go2_control_gateway/ sender、ACK、授权 TTL 与内载 gateway
│   ├── Go2_web_console/     认证 Web 控制台和只读 rosbridge
│   ├── Go2_web_bridge/      可选只读遥测/TTS 桥
│   └── Go2_time_sync/       NTP/PTP 工具
└── test/                    接口、安全和零运动验证
```

Livox 驱动和 FAST-LIO2 由独立工作区提供。PCT 与 SCAN 第三方来源、固定提交和许可证见 [第三方说明](docs/third_party/go2-3d-navigation.md)。本项目是非商业科研用途。

## 现场流程

1. 操作员开始建图，页面显示 PCD 保存、Tomogram 生成、校验和原子激活进度。
2. 新 bundle 激活后自动启动冻结的三维定位和 SCAN，进入静止的 `NAV_READY`。
3. 操作员选择目标，PCT 只生成预览；页面显示路线、bundle hash 和有效期。
4. 操作员确认该精确预览后才允许运动。取消、手动接管、急停、定位/点云/ACK 失效都会冻结 SCAN、撤销短 TTL 授权并归零。

## 文档

- [生产设计](docs/plans/2026-08-12-pct-scan-production-web-console-design.md)
- [严格 TDD 实施计划](docs/plans/2026-08-12-pct-scan-production-web-console-implementation.md)
- [系统架构](docs/architecture.md)
- [部署与回滚](docs/deployment.md)
- [地图工作流](docs/mapping.md)
- [启动与操作](docs/operations.md)
- [故障排查](docs/troubleshooting.md)
- [开发日志](docs/DEVELOPMENT_LOG.md)
- [Jetson 开发边界](docs/jetson-development-guardrails.md)
- [2026-08-10 历史工作日志](docs/work-log-2026-08-10.md)
- [历史整合设计](docs/plans/2026-08-10-go2-navigation-web-integration-design.md)

## 当前验证边界

本分支已完成本地代码、契约测试、前端构建和 fixture 验证阶段；尚未执行 Jetson service cutover 和实机运动。现场 staging、零运动门禁、低速闭环和回滚演练必须按 Task 15 获得新的明确授权，并由现场操作员持有急停。
