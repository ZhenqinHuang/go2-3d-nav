# 2026-08-12：传感器基线与 Unitree 候选里程计

状态：基线与只读桥接已验证；机体外参尚未求解。

## S00 静止传感器基线

- 私有 rosbag 约 21 秒，12 个话题、6749 条消息。
- MID360 点云约 10 Hz、IMU 约 200 Hz；FAST-LIO 约 10 Hz；D435 RGB/深度约 15 Hz。
- 静止时 FAST-LIO 位置漂移约 2.4 cm、偏航变化约 0.005 rad。
- 控制话题未见新消息；采集后无相关残留进程。

该数据只用于连通性和静止噪声基线，不能替代外参或运动精度真值。

## `/utlidar/robot_pose` 只读桥接

桥接为：

```text
/utlidar/robot_pose (geometry_msgs/PoseStamped, frame=odom)
  -> /unitree/odom (nav_msgs/Odometry,
                    unitree_odom -> unitree_base_link)
```

默认不广播 TF，不发布控制或传感器消息。

75 秒人工低速动作验证：

- 输入 1404 条 PoseStamped、输出 1401 条 Odometry，均约 18.71 Hz；最大输入间隔 69.6 ms。
- 1401 条共同样本的时间戳、位置、姿态逐值一致；桥接中位延迟 1.59 ms。
- 前进 `+0.578 m`，后退回位 `0.653 m`，左转 `+47.90°`，右转回正 `-58.42°`。
- 最终相对起点残差 `0.125 m`、`-5.23°`，符合人工遥控的非精确回位。
- 控制请求仅在对应动作阶段出现；桥接不发布控制、TF 或传感器消息，结束后无 bridge、observer、ROS daemon 或传感器进程残留。

结论：该机器人侧 PoseStamped 可作为 MID360 ↔ Go2 低速 Hand-Eye 采集的独立候选参考轨迹。它不是认证的 body odom ground truth：原始消息没有 child frame、速度或协方差，`unitree_base_link` 是桥接配置名称。最终机体外参仍须通过多段运动的残差、可观测性和重复性验收。
