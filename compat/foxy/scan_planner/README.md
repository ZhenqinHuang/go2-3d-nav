# SCAN-Planner ROS 2 Foxy compatibility patch

Source commit: `103bce48bd9de783511d20e286c5e6299b79e47a` from `xiaoqi371317/SCAN-Planner-Ros2`.

The compatibility patches contain only API differences reproduced on ROS 2 Foxy:

- Foxy installs `tf2_geometry_msgs/tf2_geometry_msgs.h` and `tf2/utils.h`; the pinned source uses the Humble-style `tf2_geometry_msgs.hpp` and `utils.hpp` names.
- Foxy `rclcpp::create_subscription` rejects the five FSM callbacks declared as a reference to `ConstSharedPtr`; the existing Jetson experiment proved that passing `SharedPtr` by value compiles.
- The clean staging build reproduced the same reference-to-`ConstSharedPtr` failure in four `plan_env` callbacks. `0002-foxy-plan-env-callbacks.patch` removes only the references and preserves const messages.
- `plan_env` links PCL but does not export it, so downstream packages cannot resolve PCL's `FLANN::FLANN` target on Ubuntu 20.04. `0003-export-pcl-dependency.patch` adds PCL only to the existing ament export list.

The patches deliberately do not change `initial_path`, `/cmd_vel`, launch files, frames, planner parameters or behavior.

Remove this patch after migration when the target ROS distribution provides the `.hpp` headers and accepts the upstream callback declarations, or when the pinned upstream adds an equivalent Foxy compatibility branch. Before removal, verify a clean build and the SCAN shadow tests.
