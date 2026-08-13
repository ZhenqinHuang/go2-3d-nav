# 系统架构

## 三维数据流

```text
MID360S -> FAST-LIO2
  -> /Odometry -> odom_tf_bridge -> /odom + odom->base_link
  -> /cloud_registered -> FAST-LIO localization -> map->odom
  -> saved PCD -> PCT Tomogram -> immutable bundle + active.json
  -> PCT route preview -> confirmed /go2_3d_nav/initial_path
  -> SCAN planner + closed-loop controller -> /cmd_vel
```

唯一完整 TF 链是 `map -> odom -> base_link`。三维定位拥有 `map -> odom`，odom bridge 拥有 `odom -> base_link`。

## 运动安全边界

```text
SCAN /cmd_vel             Web fixed manual API
      \                       /
       Jetson sender: lease + route/bundle binding + short TTL
          + localization + unique publisher + ACK + e-stop gates
                         -> UDP
       internal gateway: protocol + limits + watchdog + e-stop
                         -> Unitree SportClient -> Go2
```

SCAN 启动时必须冻结。PCT 预览不产生运动；确认请求必须绑定同一 `route_id`、route hash 和 bundle hash。任一健康信号失效时，Web 协调器和 sender 各自都能撤销授权并归零。

## Web 信任边界

- 浏览器通过认证、CSRF 保护的固定 HTTP endpoint 发起建图、预览、确认、取消、手动控制、姿态和急停。
- rosbridge 只允许订阅固定遥测 topic；拒绝 advertise、publish、service call 和写 topic。
- fixture 模式不连接 ROS、WebSocket 或后端，不产生任何请求。

## 模块职责

| 目录 | 职责 |
|---|---|
| `src/Go2_bringup` | 操作入口、启动顺序、健康检查和安全停止 |
| `src/Go2_navigation` | SCAN production launch/config 和 Foxy 兼容资产 |
| `src/Go2_Slam` | FAST-LIO2 建图约定 |
| `src/Go2_localization` | 三维定位和 TF |
| `src/Go2_control_gateway` | 外载 sender、短 TTL 授权、UDP ACK 和内载 gateway |
| `src/Go2_web_console` | 认证控制台、PCT/SCAN 协调和 3D Global/Local View |
| `src/Go2_web_bridge` | 可选只读遥测和 TTS，不属于安全运动主链 |

详细状态机和门禁见 [生产设计](plans/2026-08-12-pct-scan-production-web-console-design.md)。
