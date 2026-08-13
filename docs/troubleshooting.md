# 故障排查

| Web 状态/症状 | 检查与处理 |
|---|---|
| `waiting_network` | 检查 `eth0`/`eth1` 地址和到 gateway、Go2、MID360S 的固定路由 |
| `waiting_gateway_ack` / `stale_ack` | 检查 sender service、UDP 15000/15001、ACK 年龄；不要绕过 gateway |
| `waiting_localization` / `localization_stale` | 校验 active PCD、`/map_to_odom` 和 `map -> odom -> base_link` |
| `scan_stale` | 检查 `/scan_planner`、`/closed_loop_controller`、点云输入和 freeze telemetry |
| `duplicate_cmd_vel_publisher` | `ros2 topic info /cmd_vel` 必须恰好一个 SCAN 发布者；停止未知发布者后重检 |
| `estop_latched` | 排除原因后重新运行健康检查，再由租约持有者显式复位 |
| `map_changed` | 取消目标并重新加载 active bundle；旧预览不可确认 |
| `pct_timeout` / `goal_unreachable` | 保持冻结，检查 Tomogram、目标高度和 PCT 日志后重新预览 |

## Tomogram 生成失败

检查页面阶段和 `generation.log`。PCD、PCT runtime audit、原生 closure 或 metadata 任一不一致都会拒绝激活；不要手工覆盖 `active.json`。修复后重新建图，旧 active bundle 可继续用于诊断。

## 确认按钮不可用

确认控制租约仍有效，route/bundle hash 未变化，预览未超过 15 秒，机器人速度为零，SCAN 冻结，ACK/定位/TF/点云均新鲜。不要通过延长 TTL 绕过过期预览。

## 机器人未停

先按急停，再执行 `bash scripts/stop_all.sh`。检查 sender 状态中的授权、active source、ACK 和 publisher count，以及内载 gateway watchdog 是否归零。不要切换到外载直连 DDS 掩盖故障。

## 回滚

按 [部署文档](deployment.md) 恢复保存的 release 指针、unit 文件和 active map pointer。回滚后先运行 base/runtime 检查，不自动启动导航或发送目标。

## 时间异常

日志为 1970、时间戳倒退或 TF extrapolation 大量出现时，先修复 NTP/系统时间。时间无效时禁止生成、激活或规划地图。
