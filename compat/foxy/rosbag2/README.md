# Foxy rosbag2 capture overlay

The Jetson Foxy package `rosbag2_transport` 0.3.11 can discover a topic from a
DataReader before it discovers the corresponding DataWriter. In that case it
creates the bag topic once with an empty `offered_qos_profiles` value and never
updates the metadata. This is the race documented by upstream issue
`ros2/rosbag2#967`.

Foxy defines `rclcpp::TopicEndpointInfo` in
`rclcpp/node_interfaces/node_graph_interface.hpp`; the patch uses that header
instead of the standalone header introduced in later ROS 2 distributions.

`0001-wait-for-publisher-qos.patch` is applied only to upstream tag `0.3.11`
(commit `77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7`). The recorder defers
`create_topic` and subscription until its own graph cache contains at least one
publisher endpoint, then uses that one endpoint snapshot both for serialized
metadata and subscription QoS selection. The included upstream integration
test fixes the reader-first case.

Build the overlay only from an exported
`/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*` workspace:

```bash
scripts/3d_nav/build_rosbag2_capture_staging.sh \
  --source-provenance /absolute/path/to/source-provenance.json
```

The builder clones the fixed upstream commit into its private run directory,
applies the fixed-hash patch, builds only `rosbag2_transport` against
`/opt/ros/foxy`, and publishes a new success or failure artifact atomically.
It never installs packages or writes to `/opt/ros/foxy` or an active workspace.

The stationary capture tool requires the resulting `install/local_setup.bash`.
Only the two `ros2 bag record` processes source this overlay. Capture does not
begin until each recorder reports that every explicitly requested topic has
been subscribed; a bounded timeout is a hard failure.
