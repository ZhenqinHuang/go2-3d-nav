# odom_tf_bridge

This package converts FAST-LIO body odometry into the canonical Go2 base frame and owns `odom -> base_link`.

- Input: `/Odometry`
- Output: `/odom`
- TF owner: `odom -> base_link`
- Downstream: 3D localization, PCT route start state, SCAN body pose and the safety sender

`map -> odom` remains owned by the localization package. No other node may broadcast either edge.
