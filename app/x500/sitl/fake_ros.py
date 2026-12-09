"""A stand-in for rclpy and the message packages, so that arena_node.py runs unchanged without ROS (2026-12-06,
go-node-speed-hilk section 3.1: the profiling replay feeds recorded inputs through the node's own code path).

install(driver) puts modules named rclpy, rclpy.node, rclpy.parameter, rclpy.qos, px4_msgs(.msg), geometry_msgs(.msg),
nav_msgs(.msg), std_msgs(.msg) into sys.modules. Only what arena_node.py and px4_iface.py use exists:
  Node: create_subscription / create_publisher / create_timer register with the driver; get_clock().now() is the
        driver's clock; get_logger().info prints (or not: driver.quiet)
  rclpy.spin_once(node, timeout_sec) calls driver.spin_once(node): the driver delivers the next recorded event
  messages: attribute bags; the px4_msgs classes carry the MESSAGE_VERSION the real ones have (topic names)
No DDS, no executor, no message (de)serialization: those costs of the real node are not in a replay.
"""

from __future__ import annotations

import sys
import types


class Msg:
    """An attribute bag standing in for a ROS message."""
    MESSAGE_VERSION = 0

    def __init__(self, **kw):
        self.__dict__.update(kw)


def _msg_module(name: str, classes: dict) -> types.ModuleType:
    pkg, msg = types.ModuleType(name), types.ModuleType(name + ".msg")
    for cname, version in classes.items():
        setattr(msg, cname, type(cname, (Msg,), {"MESSAGE_VERSION": version}))
    pkg.msg = msg
    return pkg, msg


def install(driver) -> None:
    rclpy = types.ModuleType("rclpy")
    node_m, param_m, qos_m = (types.ModuleType(f"rclpy.{n}") for n in ("node", "parameter", "qos"))

    class _Time:
        def __init__(self, ns):
            self.nanoseconds = ns

    class _Clock:
        def now(self):
            return _Time(driver.now_ns())

    class _Logger:
        def info(self, msg):
            if not driver.quiet:
                print(f"[replay] {msg}", flush=True)
        warning = error = info

    import numpy as np

    def _f32(v, k):
        v = np.full(k, np.nan) if v is None else np.asarray(v, dtype=np.float64).reshape(-1)
        return np.asarray(v, dtype=np.float32).astype(np.float64)

    class PubLog:
        """The captured rows in a preallocated float64 buffer (not GC-tracked, unlike a list of lists: the capture
        must not move the node's garbage-collector thresholds, which test_gc_pause_runs_no_full_collection checks)."""
        def __init__(self, width: int = 17):
            self.buf, self.n = np.empty((4096, width)), 0

        def append(self, row):
            if self.n == len(self.buf):
                self.buf = np.concatenate([self.buf, np.empty_like(self.buf)])
            self.buf[self.n] = row
            self.n += 1

        def rows(self) -> np.ndarray:
            return self.buf[:self.n].copy()
    driver.PubLog = PubLog

    class _Pub:
        """(2026-12-07, go-callbacks-vehicle-bench 2) every published TrajectorySetpoint and OffboardControlMode is
        captured field by field, at publish time and as the real message would hold it (float32 fields cast to
        float32), into driver.pub_log: [kind (1 = setpoint, 2 = offboard mode), replay time, fields...]."""
        def __init__(self, cls, topic):
            self.cls, self.topic, self.n = cls, topic, 0

        def publish(self, m):
            self.n += 1
            log = getattr(driver, "pub_log", None)
            if log is None:
                return
            name = self.cls.__name__
            if name == "TrajectorySetpoint":
                g = lambda f, k: _f32(getattr(m, f, None), k)                       # noqa: E731
                log.append([1.0, driver.t, float(getattr(m, "timestamp", 0)), *g("position", 3), *g("velocity", 3),
                            *g("acceleration", 3), *g("jerk", 3), *g("yaw", 1), *g("yawspeed", 1)])
            elif name == "OffboardControlMode":
                b = [float(bool(getattr(m, f, False))) for f in ("position", "velocity", "acceleration", "attitude",
                                                                  "body_rate", "thrust_and_torque", "direct_actuator")]
                log.append([2.0, driver.t, float(getattr(m, "timestamp", 0)), *b, *([np.nan] * 7)])

    class Node:
        def __init__(self, name, parameter_overrides=None, **_):
            self.name = name

        def create_subscription(self, cls, topic, cb, qos, **_):
            driver.subs[cls.__name__] = cb
            return (cls, topic)

        def create_publisher(self, cls, topic, qos):
            return _Pub(cls, topic)

        def create_timer(self, period, cb):
            driver.timers.append((float(period), cb))
            return cb

        def get_clock(self):
            return _Clock()

        def get_logger(self):
            return _Logger()

        def destroy_node(self):
            pass

        def destroy_subscription(self, s):
            pass

    class Parameter:
        class Type:
            BOOL = 1

        def __init__(self, name, type_=None, value=None):
            self.name, self.value = name, value

    class _Enum:
        RELIABLE = BEST_EFFORT = VOLATILE = TRANSIENT_LOCAL = KEEP_LAST = KEEP_ALL = 0

    class QoSProfile:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    node_m.Node = Node
    param_m.Parameter = Parameter
    qos_m.QoSProfile = QoSProfile
    qos_m.ReliabilityPolicy = qos_m.DurabilityPolicy = qos_m.HistoryPolicy = _Enum
    qos_m.qos_profile_sensor_data = QoSProfile(depth=5)
    rclpy.node, rclpy.parameter, rclpy.qos = node_m, param_m, qos_m
    rclpy.init = lambda args=None, **_: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: None
    rclpy.spin_once = lambda node, timeout_sec=None: driver.spin_once(node)
    mods = {"rclpy": rclpy, "rclpy.node": node_m, "rclpy.parameter": param_m, "rclpy.qos": qos_m}
    for name, classes in (
            ("px4_msgs", {"VehicleOdometry": 0, "VehicleStatus": 1, "VehicleLandDetected": 0, "FailsafeFlags": 0,
                          "VehicleLocalPosition": 1, "TimesyncStatus": 0, "OffboardControlMode": 0,
                          "TrajectorySetpoint": 0, "VehicleCommand": 0}),
            ("geometry_msgs", {"PoseStamped": 0}), ("nav_msgs", {"Odometry": 0}),
            ("std_msgs", {"Float64MultiArray": 0})):
        pkg, msg = _msg_module(name, classes)
        mods[name], mods[name + ".msg"] = pkg, msg
    sys.modules.update(mods)
