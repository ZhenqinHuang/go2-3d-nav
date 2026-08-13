# PCT/SCAN ROS interface

The browser receives only allowlisted telemetry through the loopback read-only proxy. All writes are fixed backend operations with authentication, CSRF protection, lease checks and safety gates.

## Read-only telemetry

| Topic | Purpose |
|---|---|
| `/Odometry`, `/odom` | Robot pose and velocity |
| `/cloud_registered` | Global point cloud |
| `/go2_3d_nav/planning/bspline` | Local SCAN trajectory |
| `/go2_3d_nav/execution_frozen` | Freeze state |
| `/go2_cmd_vel_gateway/status` | ACK, e-stop, source and authorization status |

## Fixed backend writes

| Backend operation | ROS boundary |
|---|---|
| Confirm exact PCT preview | `/go2_3d_nav/initial_path` plus short-TTL sender authorization |
| Cancel/safe stop | freeze, revoke authorization and zero velocity |
| Manual control | fixed `/go2/manual_cmd_vel` publisher |
| Posture/e-stop | fixed gateway services |

No browser-supplied topic, service, action or message type reaches ROS.
