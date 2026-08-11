# 2026-08-12 受控运动数据采集 Implementation Plan

> **For Codex:** REQUIRED SUB-SKILL: Use `superpowers:executing-plans` to implement any missing capture tooling before the field session.

**Goal:** 在不连接三维规划执行链的前提下，一天内取得可用于安装外参、真实 20-case 初定位和 SCAN 离线影子回放的可信数据集。

**Architecture:** 运动由现有、已验证的人工控制链负责；采集工具只订阅并记录。静止基线、外参、动作、初定位和 SCAN 场景分别建目录，每个 run 都有独立 manifest、bag、日志和 hash，原始 bag 永不原地修改。

**Tech Stack:** ROS 2 Foxy、私有 patched rosbag2、Livox MID360、FAST-LIO2、RealSense D435、SQLite3、SHA-256。

---

## 0. 明天出发前必须完成

- [ ] 轮换已经出现在旧仓库历史中的 WebSocket token。
- [ ] 准备独立的 motion-capture wrapper，并在 Jetson 完成 `--preflight-init-only`。
- [ ] wrapper 只启动/观察传感器和 recorder，绝不发布速度、Sport API 或 UDP 控制。
- [ ] 不使用 `capture_stationary_full_sensors.sh` 录运动；该工具会把运动判为失败。
- [ ] 固定并记录本次 source commit、Livox/FAST/private rosbag2 build manifest 和 setup 路径。
- [ ] 准备至少 30 GB 可用空间和一块用于第二份备份的存储介质。
- [ ] 打印本文末尾的“现场速查表”和 case 清单。

如果 motion wrapper 没有通过初始化、录制、SIGINT flush、SQLite 和清理测试，明天只做静止基线与标定板静态采集，不做机器人运动。

## 1. 人员和场地

建议三人，不能少于两人：

1. 测试负责人：报 case、确认 manifest、决定继续或停止。
2. 控制操作员：持有唯一遥控器/控制租约，不操作 SSH。
3. 急停观察员：持续目视机器人，随时急停；两人配置时由测试负责人兼任，但记录工作必须暂停。

场地：

- 平整、防滑、至少 `5 m × 3 m`，清除人员、宠物、台阶、坑洞和悬空线缆。
- 用胶带标出原点、0.5 m、1.0 m、转向中心和 5 个初定位站位。
- 使用软质泡沫障碍；人员不得充当动态障碍。
- 标定板必须刚性、平整，同时能被 D435 和 LiDAR 观察。
- MID360、D435、Jetson、支架和线缆上电前检查无松动。
- 电量建议 ≥50%；CPU/SSD 温度异常、风扇异常或磁盘不足立即取消。

## 2. 安全硬门禁

### 2.1 控制隔离

- Nav2 和 SCAN controller 不启动。
- SCAN 若运行，只能在 `/go2_3d_shadow` namespace，任何 shadow velocity topic 都不得有执行 subscriber。
- 唯一运动来源是现有已验证的 manual → sender → gateway 链路或原厂遥控器。
- recorder、probe、visualization 均不得发布 `/cmd_vel`、`/go2/manual_cmd_vel` 或 Sport API。
- 开始前保存 node/topic/publisher 快照；结束后必须恢复同一基线。

### 2.2 零速与急停

机器人悬空或处于安全支撑状态时先完成：

1. 速度命令归零。
2. 触发急停并确认非零命令被拒绝。
3. 复位后再次归零。
4. 重复两次。

任一次状态不确定，取消全天运动。

### 2.3 立即停止条件

- 出现非授权控制 publisher/subscriber。
- 机器人运动方向与命令不一致、打滑、失衡或越过胶带边界。
- ACK/watchdog/控制租约/定位/TF 失效。
- MID360、FAST、D435 或 recorder 退出或断流。
- TF owner/GID 改变或出现重复目标 edge。
- 人员或硬障碍进入安全区。
- 磁盘不足、温度异常、急停观察员或测试负责人喊停。

停止顺序：控制归零 → 必要时急停 → 确认实际静止 → recorder PGID 发 SIGINT 并等待 flush → 停 D435/FAST/Livox → 检查进程和 ROS graph → 发布 failure manifest。禁止全局 `pkill`，禁止删除失败 bag。

## 3. 会话目录和命名

数据不放 Git 仓库。建议：

```text
/home/nvidia/Go2_Nav_ws_data/20260812_<site>_session01/
  session_manifest.yaml
  field_log.csv
  preflight/
  stationary/S00-r1/
  calibration/E01...E08/
  motion/M01-r1...M05-r2/
  localization/R01...R20/
  scan/S01...S03/
  photos/
  hashes.sha256
```

bag 名称只用 ASCII：

```text
go2-20260812-<category>-<case>-r<repeat>-<UTC>-<git7>
```

例：`go2-20260812-motion-M03-r1-021530Z-6759558`。

每次必须使用全新目录。成功目录后缀 `-success`，失败目录后缀 `-failure`；两者都不覆盖。

## 4. 每个 run 的固定文件

```text
run/
  run_manifest.yaml
  bag/<rosbag-output>/metadata.yaml
  bag/<rosbag-output>/*.db3
  evidence/topic-list.txt
  evidence/topic-info-*.txt
  evidence/node-list.txt
  evidence/process-before.txt
  evidence/process-after.txt
  evidence/device-identities.txt
  evidence/command.txt
  evidence/resource.txt
  logs/
  sha256.txt
```

`run_manifest.yaml` 至少记录：

- session/case/repeat/UTC；
- workspace commit、source sidecar、build manifest 和 patch SHA；
- MID360 与 D435 身份、profile、firmware、USB path；
- ROS_DOMAIN_ID、RMW、时间源；
- 地图 ID、地图 SHA、场景类别；
- 授权动作、速度/角速度上限、预计距离和时长；
- 12 个固定 topic 和可选控制 topic；
- recorder PID/PGID、开始/结束时间、退出码；
- first_error、raw_data_valid、fusion_complete；
- DB、metadata、日志和配置的 size/SHA-256。

## 5. 固定数据合同

所有正式 bag 均记录以下 12 个 topic：

```text
/livox/lidar
/livox/imu
/Odometry
/cloud_registered
/cloud_registered_body
/tf
/tf_static
/camera/color/image_raw
/camera/color/camera_info
/camera/depth/image_rect_raw
/camera/depth/camera_info
/camera/aligned_depth_to_color/image_raw
```

使用 ROS 控制时可额外记录：

```text
/cmd_vel
/go2/manual_cmd_vel
/api/sport/request
/odom
/scan
/localization
/map_to_odom
/initialpose
```

不存在的 topic 不要为了凑清单临时造 publisher。使用原厂遥控器时，在 `field_log.csv` 记录动作口令和时间，ROS bag 中控制 topic 缺失必须如实注明。

最低数据门限不因运动而放宽：

- Livox LiDAR ≥5 Hz，IMU ≥20 Hz；
- FAST-LIO2 Odometry/两路 cloud ≥5 Hz；
- D435 color/depth/aligned depth ≥10 Hz，最大 gap ≤0.25 s；
- `/tf` 中 `camera_init -> body` owner 唯一；
- D435 internal `/tf_static` owner 唯一；
- type、frame、QoS、GID 和 rosbag offered QoS metadata 非空；
- 无 recorder timestamp 回退、SQLite 损坏或 metadata 缺失。

静止位置/yaw drift 门限仅用于 S00，不能拿来判定运动 bag。

## 6. 开场静止基线 S00

使用已经验证的静止采集器录 20 秒：

- 机器人和标定板均静止。
- 复现 12-topic、设备身份、QoS、TF owner、频率和清理门禁。
- 位置漂移 <0.1 m，yaw 漂移 <0.1 rad。
- S00 不通过，不进入任何运动。

## 7. 外参原始数据 E01–E08

每段 15 秒，机器人全程静止，移动标定板：

| Case | 标定板位置 | 用途 |
|---|---|---|
| E01 | 正前方约 0.8 m | 近距离 |
| E02 | 正前方约 1.5 m | 中距离 |
| E03 | 正前方约 2.5 m | 远距离 |
| E04 | 左侧约 30°、1.5 m | 左视角 |
| E05 | 右侧约 30°、1.5 m | 右视角 |
| E06 | 双传感器共同视野内的高/低位 | 高度约束 |
| E07 | 重复 E01 | 重复性 |
| E08 | 重复 E05 | held-out 验证 |

采集时不发布猜测的 `body -> lidar` 或 `body -> camera` TF。

标定目标：

- `body/base_link -> livox_frame/livox_lidar`
- `body/base_link -> camera_link/d435i_link`

传感器间几何可以由共同标定板约束；机器人 body 原点仍需要 CAD、URDF 或物理测量作为独立基准。

建议事前冻结的验收目标：重复求解平移差 ≤20 mm、旋转差 ≤1°，held-out 平面点到面 RMSE ≤30 mm，视觉重投影 p95 ≤5 px。不能看完结果再放宽。

## 8. 低速动作 M01–M05

每段前后静止 5 秒；每次单独 bag：

| Case | 动作 | 上限 | 次数 |
|---|---|---|---:|
| M01 | 前进 0.5 m | 0.08 m/s | 2 |
| M02 | 后退 0.5 m | 0.08 m/s | 2 |
| M03 | 左30°→右60°→左30°归零 | 0.12 rad/s | 2 |
| M04 | 前进0.5 m→左转30°→前进0.5 m | 0.08 m/s、0.12 rad/s | 2 |
| M05 | 约1 m缓弧线路 | 同上 | 2；前四项全通过后才做 |

首轮不超过 1 m，不做奔跑、姿态切换、楼梯、坡道或坑边测试。

每段核验：方向正确、速度未越界、控制释放后归零、ACK/watchdog 新鲜、所有传感器连续、recorder 正常关闭。

## 9. 真实 20-case 初定位

设置 5 个有明确地面标记的位置，每个位置采 4 个朝向：`0°/90°/180°/270°`，共 20 case。位置应覆盖：

1. 开放区域但有非对称结构；
2. 墙角；
3. 门口/过渡区；
4. 长走廊或相似结构；
5. T 形交叉口或地图边缘。

每个 case：

1. 用人工控制到标记处并完全停止。
2. 等待 3 秒。
3. 拍摄站位和朝向照片，照片文件名包含 case id。
4. 记录 12–15 秒 raw bag。
5. 从中间固定 5–8 秒离线生成 `source_<case>.pcd`。
6. 用卷尺/激光测距和地面朝向线记录 map-frame 真值；不得用配准结果回填真值。

真值建议不确定度 ≤0.05 m、≤1°；超出则标记 `truth-insufficient`，不计入 19/20。

离线结果每 case 至少记录：source/target SHA、KISS coarse 状态/耗时/fitness/inlier ratio、small_gicp 状态/耗时/fitness、估计位姿、平移/yaw 误差和 reject reason。

验收：至少 19/20 成功；成功项 ≤0.20 m、≤5°。失败 case 保留，不删除、不换坐标、不改阈值。

## 10. SCAN 场景数据 S01–S03

每段约 60 秒，仍由人工低速控制，SCAN 不接执行链：

- `S01-clear`：无遮挡短路线。
- `S02-static-block`：软泡沫障碍静态阻塞，机器人保持安全距离。
- `S03-dynamic-soft`：泡沫板小车缓慢横穿，人员不进入路线。

先完成 raw bag；机器人归零、控制锁定后再离线 shadow replay。

同一冻结 `S01` bag 回放三次，每次 warmup 5 秒、steady ≥60 秒、cooldown 5 秒。额外保存 `/clock`、`/go2_3d_shadow/initial_path`、`planning/bspline`、`planning/data_display`、execution freeze、node/topic owner 和 `tegrastats`。

当前 SCAN telemetry 还缺 `cycle_id/outcome/planning_duration/drop/backlog`。未补结构化事件前，planning p95 必须标记 `NOT-MEASURABLE`，不能用 B-spline 消息到达时间冒充。

建议 telemetry 字段：

```text
run_id, cycle_id, monotonic_elapsed_s, input_stamp, trajectory_id,
init_ms, search_ms, optimize_ms, refine_ms, planning_duration_ms,
deadline_miss, outcome
```

正式 SCAN 门禁：三次运行均 ≥30 个规划事件，planning p95 ≤200 ms，deadline miss=0，无 OOM、drop 或 backlog，shadow 控制 topic 无执行 subscriber。

## 11. 每个 run 的关闭和验收

1. 动作结束，控制归零并确认机器人静止。
2. recorder PGID 发 SIGINT，等待正常退出；不要先 TERM/KILL。
3. 检查 `metadata.yaml` 和所有 `relative_file_paths`。
4. 对每个 DB 执行：

   ```bash
   sqlite3 bag.db3 'PRAGMA quick_check;'
   ```

5. 运行 topic/type/QoS/frame/time/rate validator。
6. 保存进程/ROS graph after 快照，确认无 capture 残留。
7. 生成 hash：

   ```bash
   find run -type f ! -name sha256.txt -print0 \
     | sort -z | xargs -0 sha256sum > run/sha256.txt
   ```

8. success/failure 原子发布；失败仍保留全部 partial evidence。

## 12. 备份

至少两份，建议三份：Jetson 原始目录、开发机、外置 SSD。

```bash
rsync -a --partial --info=progress2 \
  /home/nvidia/Go2_Nav_ws_data/20260812_<site>_session01/ \
  <backup-host>:/data/go2/20260812_<site>_session01/
```

目标端进入 session 根目录执行 `sha256sum -c hashes.sha256`。两份 hash 完全一致前，不删除 Jetson 数据。GitHub 只提交脱敏摘要、工具和验证报告，不提交 bag、PCD、照片或现场日志。

## 13. 建议时间表

| 时间 | 工作 |
|---|---|
| 09:00–09:30 | 场地、设备、急停、磁盘、身份和 S00 preflight |
| 09:30–10:00 | S00 + E01–E08 |
| 10:00–10:45 | M01–M05；任一首错即停止该阶段 |
| 10:45–11:30 | S01–S03 raw 场景 bag |
| 13:30–15:30 | R01–R20 初定位数据和真值照片 |
| 15:30–16:30 | SQLite、validator、hash、双备份 |
| 16:30–17:00 | 只做数据清点，不在现场临时调算法 |

## 14. 现场速查表

每次只问八件事：

1. case id 和新目录对吗？
2. 控制源唯一、急停可用吗？
3. 12 个固定 topic 和设备身份齐吗？
4. recorder 已确认订阅并开始了吗？
5. 操作员复述动作和速度上限了吗？
6. 动作结束是否先归零、再 SIGINT recorder？
7. SQLite/metadata/validator 是否通过？
8. hash 和第二份备份是否完成？

当天成功标准是得到可信、可复算的数据集。外参没有通过 held-out 验证、20-case 没达到 19/20、SCAN telemetry 没有结构化之前，继续保持 `fusion_complete=false`，不开放三维规划控制。
