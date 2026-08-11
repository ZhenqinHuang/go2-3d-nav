# 项目安排

更新日期：2026-08-11

## 目标

在 Unitree Go2 + Jetson Orin NX + Livox MID360 + RealSense D435 上，建立可复现、可审计的三维初定位与局部规划链路。项目按“先数据、再离线、后影子规划、最后才开放控制”的顺序推进。

## 阶段和退出条件

| 阶段 | 状态 | 退出条件 |
|---|---|---|
| P0：依赖和 Foxy 构建 | 完成 | 固定 commit、补丁和构建 manifest；干净 staging 可重复构建 |
| P1：代表性静止传感器 bag | 完成 | 12 topics、QoS、时序、频率、SQLite、静止性和清理全部通过 |
| P2：受控运动数据 | 待执行 | 动作数据、外参目标数据、20-case 和 SCAN 场景 bag 均有 manifest/hash/双备份 |
| P3：两组安装外参 | 待执行 | `body/base_link -> livox` 与 `body/base_link -> D435` 通过 held-out 验证；bag validator 显示 `fusion_complete=true` |
| P4：真实 20-case 初定位 | 待执行 | 至少 19/20 成功，成功项误差 ≤0.20 m、≤5°，阈值事前冻结 |
| P5：SCAN 影子性能 | 待执行 | 同一代表性 bag 三次回放；结构化 planning telemetry、p95、drop/backlog 和资源门禁通过 |
| P6：双视图可视化 | 待设计 | Global/Local RViz2 配置可复用，不接控制器 |
| P7：低速实机规划验证 | 未开放 | P2–P6 全部通过，安全负责人批准，SCAN 输出仍先与执行链隔离 |

## 工作流隔离

- `capture`：只负责传感器、bag、完整性和证据，不负责运动控制。
- `calibration`：读取冻结的 raw bag，输出外参及 held-out 报告，不改原始数据。
- `registration`：读取地图和 case PCD，输出初定位 JSONL，不向机器人发消息。
- `scan-shadow`：只回放 bag 并发布 `/go2_3d_shadow/*`，不得连接 motion sender/gateway。
- `visualization`：只订阅 PointCloud2、Path、Marker、TF，不发布控制 topic。

## 明确不做

- 不把 PCT 或 SCAN 的 smoke 结果描述为生产级导航。
- 不在 GitHub 保存现场地图、bag、标定照片、token 或编译产物。
- 不用临时猜测的 TF 让 validator 变绿。
- 不在数据不完整时降低速率、gap、定位误差或规划时延门限。

## 下一检查点

下一现场检查点是 [2026-08-12 受控运动数据采集](plans/2026-08-12-controlled-motion-data-collection.md)。当天的合格产物是可信数据集，不是自动导航演示。
