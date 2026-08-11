# Livox ROS Driver 2 Foxy staging patch

Source: `https://github.com/Livox-SDK/livox_ros_driver2.git` at exact commit
`13eb05e4e6dd7a765b934d0c5fd6236676a57b49`.

`0001-mid360s-network.patch` contains the only intentional deployed-network
change: the MID360s sensor address changes from the upstream
`192.168.1.12` to `192.168.1.158`; the already-correct Jetson host address
remains `192.168.1.5`. No port, frame, topic, launch or driver behavior is
changed.

The upstream Foxy recipe sources `/opt/ros/foxy/setup.sh` and builds with
`ROS_EDITION=ROS2`; `DISTRO_ROS` stays empty so the Foxy message-generation
branch is used. The staging builder materializes `package.xml` from
`package_ROS2.xml` and `launch/` from `launch_ROS2/`, matching the official
wrapper without running its destructive cleanup steps.

The build requires the existing Livox-SDK2 development files
`/usr/local/lib/liblivox_lidar_sdk_shared.so`, `livox_lidar_api.h` and
`livox_lidar_def.h`. Their resolved paths, sizes and SHA-256 identities are
recorded before and after the build, and the driver runtime closure is recorded
from `ldd`. ROS 2 generates a lightweight `livox_ros_driver2_node` loader, so
the builder records its closure separately from the component resource
`livox_ros::DriverNode;lib/liblivox_ros_driver2.so`. The SDK binding is required
on the component library; its resource, binary SHA-256 and ELF `NEEDED` set are
also checked before and after the FAST-LIO build.

The builder clones, patches and builds everything below its private staging run
directory. It never reads or sources the active workspace, installs packages,
starts a ROS node, or changes network state.
