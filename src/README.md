# Source packages

| Layer | Package | Responsibility |
|---|---|---|
| Bringup | `Go2_bringup` | Stable PCT/SCAN start, check and stop entry points |
| Mapping | `Go2_Slam` | FAST-LIO2 integration and point-cloud capture |
| Localization | `Go2_localization` | 3D registration and `map -> odom -> base_link` |
| Planning | `Go2_navigation/go2_3d_nav_bringup` | Frozen-by-default SCAN production launch |
| Motion safety | `Go2_control_gateway` | Sender authorization, UDP ACK, watchdog and e-stop |
| Operator UI | `Go2_web_console` | Authenticated PCT/SCAN workflow and 3D views |
| Optional | `Go2_web_bridge` | Read-only odometry telemetry and TTS |
| Time | `Go2_time_sync` | NTP/PTP helpers |

The active production path is three-dimensional only. Historical experiments remain documented in Git history and do not belong in runtime manifests or launch files.
