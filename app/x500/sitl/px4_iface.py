"""PX4 v1.17 uXRCE-DDS interface helpers shared by the SITL scripts (SITL only; never pointed at hardware).

Pure functions here are importable without ROS (unit-tested on the host). The ROS-dependent helpers import
rclpy / px4_msgs lazily and run inside the nmpc-jazzy-px4 container.

Topic naming (PX4 v1.17, src/modules/uxrce_dds_client/utilities.hpp: generate_topic_name): a message with
MESSAGE_VERSION > 0 is published on "<topic>_v<N>", e.g. /fmu/out/vehicle_status_v1. Version 0 keeps the
plain name (/fmu/out/vehicle_odometry). topic_for() derives the name from the message class.
"""

from __future__ import annotations

import math

# VehicleCommand / VehicleStatus constants used here (msg/versioned/*.msg, v1.17.0).
CMD_DO_SET_MODE = 176
CMD_COMPONENT_ARM_DISARM = 400
CMD_NAV_LAND = 21
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0      # DO_SET_MODE param2 (param1 = 1: custom mode)
NAV_STATE_OFFBOARD = 14
ARMING_STATE_DISARMED = 1
ARMING_STATE_ARMED = 2


def topic_for(base: str, msg_version: int) -> str:
    """The DDS/ROS topic PX4 uses for `base` given the message's MESSAGE_VERSION."""
    return f"{base}_v{int(msg_version)}" if int(msg_version) != 0 else base


def msg_topic(base: str, msg_cls) -> str:
    return topic_for(base, getattr(msg_cls, "MESSAGE_VERSION", 0))


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_q_ned(q) -> float:
    """Yaw (rad, NED, about +z down) from a PX4 quaternion [w, x, y, z] (body FRD -> NED)."""
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def px4_qos():
    """The QoS PX4's px4_ros_com examples use for /fmu topics (best effort, transient local, depth 1)."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


def vehicle_command(msg_cls, command: int, ts_us: int, param1: float = 0.0, param2: float = 0.0,
                    target_system: int = 1, target_component: int = 1):
    """target_system/component: the vehicle's own (vehicle_status.system_id/component_id; go-step4-readiness 3.1)."""
    m = msg_cls()
    m.timestamp = int(ts_us)
    m.command = int(command)
    m.param1 = float(param1)
    m.param2 = float(param2)
    m.target_system = int(target_system)
    m.target_component = int(target_component)
    m.source_system = 1
    m.source_component = 1
    m.from_external = True
    return m
