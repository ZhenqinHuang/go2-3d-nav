# Go2 PCT + SCAN 生产 Web 控制台设计

日期：2026-08-12
状态：已确认，等待按 TDD 实施
目标分支：`Web-console`
基线提交：`89c2547b6e6bf2918aeb1961d13a1b1d5caca891`

## 1. 决策摘要

本版本不重新开发控制台。它以 `codex/go2-nav-web-integration` 的最新本地实现为基线，保留已经验证的登录、会话、CSRF、单操作员控制租约、手动速度、站立/趴下、急停、遥测、建图、任务记录、只读 rosbridge 和 Jetson→Go2 安全运动链。

导航后端只保留三维路线：

```text
FAST-LIO2 现场建图
  -> Jetson 本机生成 PCT Tomogram
  -> 操作员选择目标
  -> PCT 生成三维全局路径预览
  -> 操作员确认该预览
  -> SCAN navi_mode=3 生成局部轨迹
  -> SCAN closed-loop controller
  -> 现有 /cmd_vel 仲裁、UDP sender、内载 gateway 和双端 watchdog
  -> Go2
```

2D Nav2、NavFn、DWB、RPP、二维 costmap、`NavigateToPose` 和二维地图编辑不进入新生产运行链。旧实现由 Git 历史、备份 tag 和离线 bundle 保留。

现场建图结束后，系统自动在同一台 Jetson 上生成和校验 Tomogram。成功后自动进入 `NAV_READY`，但保持零速度；只有持有控制租约的操作员选择目标、查看路线预览并明确确认后，机器人才能运动。

## 2. 已确认事实与证据边界

- PCT 已在当前 Jetson 的本地兼容环境中实际调用 `Tomogram.point2map` 和 `TomogramPlanner`，Building/MID360 五组 smoke 坐标回归已通过。
- PCT 固定上游提交为 `35cd73fd82bcd51bc538429294af7646b2a09815`。上游声明 CUDA ≥11.7；Jetson 当前 CUDA 11.4.19，因此应冻结和审计现有可运行环境，而不是重新选择计算平台。
- SCAN ROS 2 源固定为 `103bce48bd9de783511d20e286c5e6299b79e47a`，已有 Foxy API/PCL 导出兼容补丁；`navi_mode=3` 能接收 `nav_msgs/Path` 形式的 `initial_path`。
- SCAN 包含 planner、B-spline 输出和 Go2 平面闭环控制器。现有可行性 launch 故意只启动 planner；生产 launch 需要显式加入 closed-loop controller 和现有安全门禁。
- 当前仓库基线仍运行 Nav2。本文描述的是待实现目标，不把 smoke、shadow 或设计结论写成已经完成的三维自主导航能力。

## 3. 目标与非目标

### 3.1 目标

- 机器人现场建图后，无需工作站，在 Jetson 上自动生成 Tomogram。
- Tomogram 和地图校验成功后自动启动三维定位与 SCAN，并进入静止的导航就绪态。
- 操作员在现有控制台中查看 Global View、Local View 和统一健康条，选择并确认目标后启动运动。
- PCT 全局路径与 SCAN 局部轨迹使用同一地图版本、TF 链和时间语义。
- 保留现有控制租约、急停、手动接管、UDP ACK 和 watchdog；不建设第二套底盘控制链。
- 断流、定位丢失、地图不匹配、路径无效、SCAN 失活或控制链异常时确定性停车。
- 提供无 ROS 的 fixture 模式、浏览器截图和回归测试。

### 3.2 非目标

- 不保留 2D Nav2 作为可切换生产后端。
- 不把 PCT/SCAN 改造成 Nav2 planner/controller 插件。
- 不让浏览器直接发布 ROS topic、调用 ROS action 或访问 Unitree Sport API。
- 不在首个生产版本加入楼梯通行、关节级步态、自动探索或永久动态地图更新。
- 不为未来 Humble 迁移提前建设跨发行版框架。
- D435i 融合作为后续增强；首个生产闭环以 MID360 为必需传感器。

## 4. 方案比较

| 方案 | 结论 |
|---|---|
| 重写静态 HTML/Canvas 控制台 | 放弃。会重复登录、控制、安全、地图和 Three.js 可视化能力 |
| 将 PCT/SCAN 包装为 Nav2 插件 | 放弃。改造面大，而且会继续携带不需要的 Nav2 lifecycle、costmap 和行为树 |
| 现有 React/Three.js 控制台 + 薄三维协调层 | 采用。前端和安全链复用最多，PCT/SCAN 保持清晰的算法边界 |

薄协调层继续放在 `Go2_web_console` 后端中，不新增常驻 Web 服务。需要 ROS 发布和订阅时扩展现有 `RosAdapter`；需要 CUDA/PCT 运算时启动隔离子进程，避免 CuPy、Open3D 或 PCT 原生库崩溃拖垮控制台。

## 5. 总体架构

```mermaid
flowchart LR
  WEB["现有 React/Three.js 控制台"] -->|"鉴权 REST；目标需确认"| API["aiohttp console server"]
  API --> MAP["MappingManager"]
  API --> NAV["3D NavigationManager"]
  WEB <-->|"只读 /ws/ros"| RO["allowlisted rosbridge proxy"]

  MID["MID360"] --> LIO["FAST-LIO2"]
  LIO -->|"PCD"| MAP
  MAP -->|"隔离子进程"| PCTB["PCT Tomogram build"]
  PCTB --> BUNDLE["immutable 3D map bundle"]
  BUNDLE --> ACTIVE["atomic active.json"]

  ACTIVE --> LOC["FAST-LIO localization"]
  ACTIVE --> PCTP["PCT route query"]
  NAV --> PCTP
  PCTP -->|"validated nav_msgs/Path"| SCAN["SCAN navi_mode=3"]
  LIO --> SCAN
  SCAN --> CTRL["SCAN closed-loop controller"]
  CTRL -->|"唯一导航 /cmd_vel publisher"| SENDER["现有外载仲裁与 UDP sender"]
  NAV -->|"goal + bundle 绑定的短 TTL 授权"| SENDER
  SENDER --> GATE["内载 gateway + watchdog"]
  GATE --> GO2["Unitree SportClient / Go2"]

  HEALTH["独立健康门禁"] --> NAV
  HEALTH --> SENDER
```

### 5.1 不变的控制边界

- 浏览器的 `/ws/ros` 只允许订阅、取消订阅和连接控制；不允许 `publish`、service、action 或参数写入。
- 手动控制、姿态、急停和导航命令继续走已鉴权且带 CSRF 的固定 HTTP API。
- Jetson 不直接调用 Unitree DDS 或 SportClient。正常链路仍是外载 sender → UDP `192.168.123.18:15000` → 内载 gateway → SportClient，ACK 回到 Jetson `:15001`。
- SCAN controller 只发布标准 `geometry_msgs/msg/Twist`。它不知道 UDP、SportClient、Web 会话或密码。
- 现有 sender 对导航 `/cmd_vel` 增加独立、默认关闭的授权门：只有协调层持续提供绑定 `goal_id` 与 active bundle SHA 的短 TTL 心跳时才接受非零导航速度。协调层、SCAN 或通信重启后授权自动消失；手动控制和急停优先级不变。
- 导航与手动控制互斥。手动接管先取消/冻结 SCAN、确认导航速度归零，再允许手动速度。
- 急停不等待 PCT 或 SCAN；它沿现有高优先级路径锁存并归零。

## 6. 状态机与用户操作

### 6.1 状态

```text
IDLE
  -> MAPPING
  -> SAVING_MAP
  -> BUILDING_TOMOGRAM
  -> ACTIVATING_MAP
  -> STARTING_3D_STACK
  -> NAV_READY
  -> PREVIEWING
  -> GOAL_DRAFT（有效路线预览，仍保持零速）
  -> CONFIRMING
  -> NAVIGATING
  -> ARRIVED

任意运行态 -> CANCELLING -> NAV_READY
任意运行态 -> SAFE_STOP / FAULT
```

`NAV_READY` 的含义是定位、PCT、SCAN、TF 和控制链均通过门禁，同时当前导航速度为零。它不等于机器人会自动运动。

### 6.2 现场流程

1. 操作员登录、取得控制租约并开始建图。
2. 使用现有手动控制链带机器人完成环境采集。
3. 点击“结束建图并生成 Tomogram”。该操作不可重复并发。
4. 后端保存 PCD，在新 staging 目录调用 Jetson 现有 PCT 环境。
5. PCT 输出完成后，后端验证 PCD、Tomogram、元数据、原生依赖清单和所有 SHA-256。
6. 完整 bundle 通过校验后才更新 `active.json`；失败时保留上一版 active bundle。
7. 后端启动 FAST-LIO 定位与 SCAN，等待所有健康检查，进入 `NAV_READY`。
8. 操作员在 Global View 点击目标；后端在 SCAN 保持冻结、sender 导航授权关闭的条件下调用 PCT，生成只读预览。
9. 预览通过验证后返回带有效期的 `route_id`、route SHA、bundle SHA 和目标摘要；前端显示路线和阻塞原因。
10. 操作员确认该预览。后端验证 `route_id`、route SHA、bundle SHA、目标和当前状态仍完全一致。
11. 在发布路径和解冻前，后端再次原子检查控制租约、地图 SHA、定位、SCAN、ACK、急停、零速与状态世代；规划期间任一状态变化都会使预览失效。
12. 后端发布已验证路径、开启短 TTL sender 导航授权并解冻 SCAN。
13. SCAN 产生局部 B-spline 和速度，现有 sender/gateway 执行；协调层持续刷新授权心跳。
14. 到达、取消、手动接管、授权心跳中断或健康异常时，sender 独立拒绝非零导航速度，协调层同时 freeze 并更新状态。

## 7. 三维地图事务

二维 `PGM/YAML` 不再是新版本的 active 地图。采用不可变版本目录和一个原子指针文件：

```text
maps/
  bundles/
    <bundle_id>/
      MID360.pcd
      tomogram.pickle
      tomogram_metadata.json
      pct_native_manifest.json
      global_preview.json
      bundle_manifest.json
      generation.log
  active.json
  archive/
```

`bundle_manifest.json` 至少绑定：

- schema 版本和 bundle ID；
- PCD 字节数与 SHA-256；
- Tomogram 字节数、SHA-256、shape、resolution、center、slice 高度；
- PCT commit、Jetson CUDA/Python/CuPy/Open3D 版本和原生库闭包 hash；
- MID360 安装外参 hash、frame `map` 和生成时间；
- 全局预览文件 hash。

生成过程只写 staging。成功顺序固定为：生成全部产物 → 独立校验 → `fsync` 文件与 staging 目录 → 将 staging 原子移动到 `bundles/<bundle_id>` → `fsync` bundles 目录 → 临时写入、`fsync` 并原子替换 `active.json` → `fsync` maps 目录。任何异常都不能修改原 active 指针；启动时重新验证 active 指针和全部 hash，不能仅依赖原子 rename 推断断电持久性。

`global_preview.json` 是有点数上限的可视化派生物，不参与规划。浏览器不解析 `pickle`，也不执行 PCT 代码。

## 8. PCT 运行边界

现有 offline driver 同时生成 Tomogram 和执行一次路线查询。生产实现将共享逻辑分成两个 CLI 动作：

- `build`：读取 PCD，生成一次 Tomogram、元数据和依赖证据；
- `plan`：只读取已经绑定到 active bundle 的 Tomogram，根据当前位姿和目标草稿生成只读路线预览；确认阶段复用这份 hash 绑定结果，不重新规划另一条路线。

两者都在独立子进程中运行，使用固定 `/home/nvidia/PCT_planner` 和受控 `LD_LIBRARY_PATH`。后端为进程设置超时、独立日志、输出目录和取消信号；不启动 ROS 1 master，不在源 PCT 目录写运行产物。

路线必须满足：

- `Nx3`、全部有限值、至少两个点；
- 起点与当前定位误差在门限内，终点与请求目标误差在门限内；
- 最大相邻点距离、总长度、高度范围和地图边界合法；
- route、Tomogram、PCD 和 active bundle SHA 完全一致；
- 不可达必须显式返回 `unreachable`，不能发布空路径冒充成功。

通过后由后端把路线转换成带当前时间戳、`frame_id=map` 的 `nav_msgs/Path`。每个目标使用唯一 `goal_id`，旧目标的迟到结果直接丢弃。

## 9. SCAN 生产接线

生产 launch 固定：

- `fsm.navi_mode: 3`；
- `/Odometry` 和点云输入来自已验证的 FAST-LIO 链；
- `initial_path` 接收 PCT 的 `nav_msgs/Path`；
- 启动 `scan_planner_node` 和 `closed_loop_controller`；
- planner 输出 `planning/bspline`；
- controller 输出 `/cmd_vel`，但只有在生产门禁已解锁时允许非零值；
- `planning/go2_execution_frozen` 为高优先级冻结输入。

生产 launch 启动前必须证明：

- Nav2 进程、lifecycle 节点和 `/navigate_to_pose` action 均不存在；
- `/cmd_vel` 没有其他导航 publisher；
- 手动控制仍只发布 `/go2/manual_cmd_vel`；
- sender/gateway ACK 新鲜，急停未锁存；
- `map -> odom -> base_link` 只有唯一 owner 且时间新鲜。

SCAN 无新路径、B-spline 过期、里程计或点云过期时，协调层先发布 freeze，再要求现有 sender 将导航源归零。只有新目标再次通过完整门禁才能解冻。

## 10. Web/API 设计

### 10.1 复用的能力

继续保留：登录、会话、CSRF、控制租约、手动控制、姿态、急停、系统日志和任务记录。现有固定 API 风格不变，避免重新开发运动控制。

### 10.2 导航 API 语义

现有 URL 可以保留以减少前端改动，但其后端语义改为 PCT/SCAN：

| API | 新语义 |
|---|---|
| `GET /api/navigation/system/status` | 返回三维状态机、active bundle、PCT/SCAN/定位/控制健康 |
| `POST /api/navigation/system/start` | 启动 active 3D bundle 的定位和 SCAN，不启动 Nav2 |
| `POST /api/navigation/system/stop` | freeze、归零并停止协调层拥有的三维进程 |
| `POST /api/navigation/goal/preview` | 在 SCAN 冻结且 sender 未授权时运行 PCT，返回有期限且绑定 route/bundle SHA 的只读预览 |
| `POST /api/navigation/goal` | 确认指定 `route_id`；复检全部门禁后把同一条有效路径交给 SCAN |
| `POST /api/navigation/waypoints` | 按顺序执行多个 PCT 目标，每个目标单独确认或按已确认任务清单执行 |
| `POST /api/navigation/cancel` | 使当前 goal ID 失效、freeze SCAN 并归零 |

后端不得再创建或调用 `NavigateToPose`/`NavigateThroughPoses` action client。

### 10.3 可视化数据

`/ws/ros` 继续只读，并只开放固定 telemetry：机器人位姿、局部点云、PCT 路径、SCAN B-spline、执行冻结和诊断状态。每个可视对象包含时间戳、frame、active bundle SHA 和有效期；过期或版本不匹配时立即从画面清除。

## 11. 界面设计

前端继续使用 React 19、TypeScript、Vite 和 Three.js。复用现有 `MapView`、点云、路径、机器人和 TF 图层，不再建设独立 Canvas 渲染器。

```text
+------------------------------+------------------------------+
| Global View                  | Local View                   |
| active PCD preview           | rolling local point cloud    |
| PCT route + goal + robot     | SCAN B-spline + footprint    |
| selectable Tomogram layer    | obstacle/safety envelope     |
+------------------------------+------------------------------+
| localization | PCT | SCAN | MID360 | map | lease | ACK | E-stop |
+-----------------------------------------------------------------+
| mapping / generation progress | route summary | task log         |
+-----------------------------------------------------------------+
```

- Global View 只加载有限点数的静态 preview，避免在 Jetson 浏览器链路上传输完整 PCD。
- Local View 使用有限点数和有限时间窗口；断流时清空，不冻结最后一帧冒充实时数据。
- 第一次点击生成 `GOAL_DRAFT` 并请求 plan-only 预览，显示坐标、层、PCT 路线和阻塞原因；确认按钮提交绑定该路线与地图 hash 的 `route_id`，不会重新解释一个未预览的新目标。
- `NAV_READY`、`NAVIGATING`、`SAFE_STOP` 和 `FAULT` 使用文字与颜色双重编码。
- `?fixture=1` 使用固定数据驱动完整 UI，绝不连接 ROS 或调用 mutation API，用于开发、截图和浏览器回归。

## 12. 健康与失败策略

健康条至少显示：

- active bundle 与 Tomogram hash；
- FAST-LIO 点云和里程计新鲜度；
- `map -> odom -> base_link` 可用性和唯一 owner；
- PCT 进程状态、最近耗时和最后错误；
- SCAN planner、B-spline、controller 与 freeze 状态；
- sender 导航授权目标、剩余 TTL 和最后心跳；
- `/cmd_vel` publisher 唯一性；
- 控制租约、急停、UDP sender、ACK 和双端 watchdog。

以下情况 fail closed：

- 建图保存或 Tomogram 生成失败：保留旧 active bundle，停在 `FAULT`；
- active bundle 文件/hash/frame 不匹配：拒绝启动定位和 SCAN；
- PCT 路径不可达或验证失败：保持 `NAV_READY`、sender 未授权和零速；
- 预览后控制租约、地图、定位、SCAN、ACK、急停或状态世代变化：使 `route_id` 失效，不发布路径、不解冻；
- 导航中定位、点云、B-spline 或 ACK 过期：进入 `SAFE_STOP`；
- sender 导航授权心跳过期、协调层或 SCAN 重启：sender 独立拒绝非零 `/cmd_vel`，不依赖 freeze 消息成功送达；
- 手动接管：取消当前 goal，freeze SCAN，确认零速后切换手动源；
- Web 会话或租约过期：禁止新目标；是否继续当前导航由既有策略显式决定，默认取消并停车；
- 后端进程异常退出：清除 ready，归零并显示具体 owner/进程错误。

## 13. 备份、部署与回退

实施前基线已经保存为：

- 注释 tag：`backup/web-console-base-20260812`；
- 完整 bundle：`D:\Github\backups\go2-3d-nav-web-console-base-20260812.bundle`；
- bundle SHA-256：`2e37f9012fcf172ebb4746730f317f99daa05755ba53c6cfc854097a55149c9c`。

开发只在独立 worktree 和 `Web-console` 分支进行。代码完成后先复制到 Jetson staging 目录，不覆盖 active workspace，不自动 enable/restart systemd。现场切换前另外备份 Jetson 当前源码、PCT/SCAN 本地 diff、依赖清单、地图和 service unit。

回退顺序是：急停/归零 → 停止三维协调层拥有的进程 → 恢复上一 staging release 或基线 bundle → 校验 sender/gateway 和地图 → 仅在人工确认后恢复服务。旧 Nav2 只作为代码备份，不作为运行时自动回退后端。

## 14. TDD 与验收

### 14.1 自动测试

- Python：map bundle 事务、PCT 子进程、状态机、API 鉴权、取消竞态和 fail-closed。
- ROS 契约：topic/type/frame/QoS、SCAN `navi_mode=3`、controller 接线、Nav2 缺席和 `/cmd_vel` 唯一 owner。
- 前端：fixture、目标二次确认、状态标签、stale 清除、API 合同和无直接 ROS 写操作。
- 构建：pytest、Vitest、ESLint、TypeScript/Vite、ROS 2 Foxy colcon。

### 14.2 Jetson 分级验收

1. 同一 PCD 重复生成 Tomogram，产物和 manifest 可验证。
2. active bundle 原子切换和故障回退。
3. PCT `4 reachable + 1 unreachable`，结果与 bundle hash 绑定。
4. SCAN 三次固定 bag 回放，planning p95、deadline、内存和输出一致性达标。
5. 零运动启动：SCAN controller 冻结，所有非零输出被阻断。
6. 低速闭环：围栏/安全绳/软障碍环境，逐项验证取消、手动接管、急停和断流。
7. 现场组合路线：确认目标后运行，碰撞次数为零，故障进入安全停止。

本项目不是“只做 shadow”。shadow 和零运动是正式上线前的门禁；最终交付包含经授权的 SCAN 闭环运动链。任何尚未完成的实机门禁必须在日志中明确标记，不能用软件测试替代。

## 15. 许可

- 控制台前端继承 CC BY-NC-SA 4.0；本项目已确认为非商业科研用途。
- PCT Planner 为 GPLv2；分发衍生代码和部署包时保留许可证、来源和修改说明。
- SCAN-Planner 为 Apache-2.0；保留 LICENSE、NOTICE、固定 commit 和 Foxy 补丁记录。
