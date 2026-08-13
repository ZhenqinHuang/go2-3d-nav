"""Read-only export helpers for MID360-D435 calibration captures."""

from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader, Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore


LIVOX_TOPIC = "/livox/lidar"
POINT_TOPIC = "/livox/points"
IMAGE_TOPIC = "/camera/color/image_raw"
CAMERA_INFO_TOPIC = "/camera/color/camera_info"
LIVOX_MSGTYPE = "livox_ros_driver2/msg/CustomMsg"
POINT_MSGTYPE = "sensor_msgs/msg/PointCloud2"
REQUIRED_TOPICS = {LIVOX_TOPIC, IMAGE_TOPIC, CAMERA_INFO_TOPIC}

CUSTOM_POINT_MSG = """uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
CUSTOM_MSG = """std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8 rsvd0
uint8 rsvd1
uint8 rsvd2
livox_ros_driver2/CustomPoint[] points
"""


def validate_capture_manifest(manifest):
    runs = manifest.get("runs", [])
    if not runs:
        raise ValueError("at least one paired run is required")
    for run in runs:
        if not run.get("livox_bag") or not run.get("d435_bag"):
            raise ValueError("paired Livox and D435 bags are required")
    return manifest


def _typestore():
    typestore = get_typestore(Stores.ROS2_FOXY)
    typestore.register(get_types_from_msg(CUSTOM_POINT_MSG, "livox_ros_driver2/msg/CustomPoint"))
    typestore.register(get_types_from_msg(CUSTOM_MSG, LIVOX_MSGTYPE))
    return typestore


def _pointcloud(message, typestore):
    header_type = typestore.types["std_msgs/msg/Header"]
    time_type = typestore.types["builtin_interfaces/msg/Time"]
    field_type = typestore.types["sensor_msgs/msg/PointField"]
    cloud_type = typestore.types[POINT_MSGTYPE]
    data = np.empty((len(message.points), 4), dtype=np.float32)
    data[:, 0] = [point.x for point in message.points]
    data[:, 1] = [point.y for point in message.points]
    data[:, 2] = [point.z for point in message.points]
    data[:, 3] = [point.reflectivity for point in message.points]
    stamp = message.header.stamp
    header = header_type(time_type(stamp.sec, stamp.nanosec), message.header.frame_id)
    fields = [
        field_type("x", 0, field_type.FLOAT32, 1),
        field_type("y", 4, field_type.FLOAT32, 1),
        field_type("z", 8, field_type.FLOAT32, 1),
        field_type("intensity", 12, field_type.FLOAT32, 1),
    ]
    return cloud_type(header, 1, len(message.points), fields, False, 16, 16 * len(message.points), data.view(np.uint8).reshape(-1), True)


def export_pair(livox_bag, d435_bag, output_bag):
    """Create one standard PointCloud2/Image/CameraInfo ROS2 bag without mutating inputs."""
    livox_bag, d435_bag, output_bag = map(Path, (livox_bag, d435_bag, output_bag))
    if not livox_bag.is_dir() or not d435_bag.is_dir():
        raise ValueError("missing required topic")
    typestore = _typestore()
    with Reader(livox_bag) as livox_reader, Reader(d435_bag) as d435_reader:
        livox_connections = [connection for connection in livox_reader.connections if connection.topic == LIVOX_TOPIC and connection.msgtype == LIVOX_MSGTYPE]
        d435_connections = [connection for connection in d435_reader.connections if connection.topic in {IMAGE_TOPIC, CAMERA_INFO_TOPIC}]
        topics = {connection.topic for connection in livox_connections + d435_connections}
        if not REQUIRED_TOPICS <= topics:
            raise ValueError("missing required topic")
        if output_bag.exists():
            raise ValueError("output bag already exists")
        with Writer(output_bag, version=9) as writer:
            point_connection = writer.add_connection(POINT_TOPIC, POINT_MSGTYPE, typestore=typestore)
            output_connections = {
                connection.topic: writer.add_connection(connection.topic, connection.msgtype, typestore=typestore)
                for connection in d435_connections
            }
            events = []
            for connection, timestamp, raw in livox_reader.messages(connections=livox_connections):
                events.append((timestamp, "livox", connection, raw))
            for connection, timestamp, raw in d435_reader.messages(connections=d435_connections):
                events.append((timestamp, "d435", connection, raw))
            for timestamp, kind, connection, raw in sorted(events, key=lambda event: event[0]):
                if kind == "livox":
                    message = typestore.deserialize_cdr(raw, connection.msgtype)
                    writer.write(point_connection, timestamp, typestore.serialize_cdr(_pointcloud(message, typestore), POINT_MSGTYPE))
                else:
                    writer.write(output_connections[connection.topic], timestamp, raw)
    return output_bag
