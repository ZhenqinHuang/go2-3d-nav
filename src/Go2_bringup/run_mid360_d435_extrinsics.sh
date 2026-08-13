#!/usr/bin/env bash
# Selected from static targetless calibration runs 03 and 05; candidate only.
set -euo pipefail

exec ros2 run tf2_ros static_transform_publisher \
  --x 0.045700790148901674 --y 0.03613705675018517 --z -0.011662466838044712 \
  --qx -0.44575884877479766 --qy 0.46208056813306425 \
  --qz -0.5419046766283893 --qw 0.5423282389301451 \
  --frame-id livox_frame --child-frame-id camera_color_optical_frame
