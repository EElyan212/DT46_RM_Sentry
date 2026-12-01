"""轴对齐 / 过洞驱动节点。

职责（只做底盘速度生成，不再判断“是否已经穿完洞”）：
  1. CROSS 模式：先横向对齐中心线，对齐稳定后沿进入方向持续前进；
  2. RETREAT 模式：沿进入方向的反方向后退，同时做有限幅度的横向纠偏；
  3. 收到 /axis_align/enable=false 立即停止并发布零速度。

是否出洞、何时停止由 hole_behavior 根据 /hole/status 判断，
hole_behavior 会先置 /hole/block=true 再关闭本节点。

本节点直接发布 /cmd_vel（cmd_vel_topic），串口节点只订阅 /cmd_vel，
因此同一时刻必须保证只有 Nav2 或 axis_align 其中一方在发布速度。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Duration, Time
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener

from rm_application.axis_align.centerline_math import (
    lateral_velocity,
    map_velocity_to_base,
    quaternion_to_yaw,
    signed_distance_to_line,
    slew_limit,
)


MODE_NONE = 0
MODE_CROSS = 1
MODE_RETREAT = 2


class AxisAlignNode(Node):
    def __init__(self, **kwargs):
        super().__init__("axis_align_node", **kwargs)

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("aligned_topic", "/axis_align/aligned")
        self.declare_parameter("enable_topic", "/axis_align/enable")
        self.declare_parameter("mode_topic", "/axis_align/mode")
        self.declare_parameter(
            "entry_direction_topic", "/axis_align/entry_direction"
        )
        self.declare_parameter("fault_topic", "/axis_align/fault")
        self.declare_parameter("start_enabled", False)
        self.declare_parameter("command_grace_time", 0.5)

        self.declare_parameter("centerline_point", [0.0, 0.0])
        self.declare_parameter("centerline_yaw", 0.0)

        self.declare_parameter("deadband_lat", 0.02)
        self.declare_parameter("settle_time", 0.3)
        self.declare_parameter("kp_lat", 1.0)
        self.declare_parameter("min_speed", 0.02)
        self.declare_parameter("max_speed", 0.15)
        self.declare_parameter("max_accel", 0.5)
        self.declare_parameter("tf_timeout", 0.2)

        self.declare_parameter("pass_enable", False)
        self.declare_parameter("pass_speed", 0.05)
        self.declare_parameter("pass_max_lat_error", 0.15)
        self.declare_parameter("pass_use_centerline_yaw", True)
        self.declare_parameter("pass_hold_lateral", True)

        self.declare_parameter("retreat_speed", 0.10)
        self.declare_parameter("retreat_max_lat_error", 0.10)

        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.control_rate = max(
            float(self.get_parameter("control_rate").value), 1.0
        )
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.aligned_topic = self.get_parameter("aligned_topic").value
        self.enable_topic = self.get_parameter("enable_topic").value
        self.mode_topic = self.get_parameter("mode_topic").value
        self.entry_direction_topic = self.get_parameter(
            "entry_direction_topic"
        ).value
        self.fault_topic = self.get_parameter("fault_topic").value
        self.start_enabled = bool(
            self.get_parameter("start_enabled").value
        )
        self.command_grace_time = max(
            float(self.get_parameter("command_grace_time").value), 0.0
        )

        point = list(self.get_parameter("centerline_point").value)
        if len(point) != 2:
            raise ValueError(
                "centerline_point must contain exactly [x, y]"
            )

        self.centerline_point = (float(point[0]), float(point[1]))
        self.centerline_yaw = float(
            self.get_parameter("centerline_yaw").value
        )

        self.deadband_lat = max(
            float(self.get_parameter("deadband_lat").value), 0.0
        )
        self.settle_time = max(
            float(self.get_parameter("settle_time").value), 0.0
        )
        self.kp_lat = float(self.get_parameter("kp_lat").value)
        self.min_speed = max(
            float(self.get_parameter("min_speed").value), 0.0
        )
        self.max_speed = max(
            float(self.get_parameter("max_speed").value),
            self.min_speed,
        )
        self.max_accel = max(
            float(self.get_parameter("max_accel").value), 0.0
        )
        self.tf_timeout = max(
            float(self.get_parameter("tf_timeout").value), 0.0
        )
        self.pass_enable = bool(
            self.get_parameter("pass_enable").value
        )
        self.pass_speed = max(
            float(self.get_parameter("pass_speed").value), 0.0
        )
        self.pass_max_lat_error = max(
            float(self.get_parameter("pass_max_lat_error").value), 0.0
        )
        self.pass_use_centerline_yaw = bool(
            self.get_parameter("pass_use_centerline_yaw").value
        )
        self.pass_hold_lateral = bool(
            self.get_parameter("pass_hold_lateral").value
        )
        self.retreat_speed = max(
            float(self.get_parameter("retreat_speed").value), 0.0
        )
        self.retreat_max_lat_error = max(
            float(self.get_parameter("retreat_max_lat_error").value), 0.0
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_publisher = self.create_publisher(
            Twist, self.cmd_vel_topic, 10
        )

        aligned_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.aligned_publisher = self.create_publisher(
            Bool, self.aligned_topic, aligned_qos
        )
        self.aligned_publisher.publish(Bool(data=False))

        # 模式和方向由 hole_behavior 下发，使用 TRANSIENT_LOCAL，
        # 保证即使 enable 先到，本节点也能拿到最近一次的模式/方向。
        command_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.fault_publisher = self.create_publisher(
            String, self.fault_topic, 10
        )

        self.create_subscription(
            Bool, self.enable_topic, self.enable_callback, 10
        )
        self.create_subscription(
            Int32,
            self.mode_topic,
            self.mode_callback,
            command_qos,
        )
        self.create_subscription(
            Int32,
            self.entry_direction_topic,
            self.entry_direction_callback,
            command_qos,
        )

        self.last_control_time = time.monotonic()
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.inside_deadband_since = None
        self.aligned = False
        self.last_tf_warn_time = 0.0
        self.mode = "ALIGN"
        self.pass_direction = None

        self.enabled = False
        self.pending_enable = False
        self.pending_since = None
        self.mode_request = MODE_NONE
        self.entry_direction = 0

        self.timer = self.create_timer(
            1.0 / self.control_rate, self.control_loop
        )

        if self.start_enabled:
            self.pending_enable = True
            self.pending_since = time.monotonic()

        self.get_logger().info(
            "axis_align_node started: "
            f"point=({self.centerline_point[0]:.3f}, "
            f"{self.centerline_point[1]:.3f}), "
            f"yaw={self.centerline_yaw:.3f} rad, "
            f"pass_speed={self.pass_speed:.3f} m/s, "
            f"retreat_speed={self.retreat_speed:.3f} m/s, "
            f"cmd_vel={self.cmd_vel_topic}"
        )

    # ------------------------------------------------------------------
    # 控制主循环
    # ------------------------------------------------------------------
    def control_loop(self):
        now = time.monotonic()
        dt = max(now - self.last_control_time, 1e-3)
        self.last_control_time = now

        if not self.enabled:
            self.try_start(now)
            return

        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.stop()
            self.set_aligned(False)
            return

        robot_x, robot_y, robot_yaw = robot_pose
        error = signed_distance_to_line(
            robot_x,
            robot_y,
            self.centerline_point,
            self.centerline_yaw,
        )

        if self.mode == "DONE":
            self.command_velocity(0.0, 0.0, dt)
            return

        if self.mode == "RETREAT":
            self.update_retreat(robot_yaw, error, dt)
            return

        if self.mode == "PASS":
            self.update_pass(robot_yaw, error, dt)
            return

        if abs(error) <= self.deadband_lat:
            if self.inside_deadband_since is None:
                self.inside_deadband_since = now

            if now - self.inside_deadband_since >= self.settle_time:
                self.set_aligned(True)

                if self.should_start_pass():
                    self.start_pass()
                    self.command_velocity(0.0, 0.0, dt)
                    return

            self.command_velocity(0.0, 0.0, dt)
            return

        self.inside_deadband_since = None
        self.set_aligned(False)

        vx_base, vy_base = self.compute_lateral_command(
            error,
            robot_yaw,
        )
        self.command_velocity(vx_base, vy_base, dt)

    def try_start(self, now):
        if not self.pending_enable:
            return

        if self.pending_since is None:
            self.pending_since = now

        if not self.command_ready():
            if now - self.pending_since > self.command_grace_time:
                if self.entry_direction not in (-1, 1):
                    self.report_fault("INVALID_DIRECTION")
                else:
                    self.report_fault("INVALID_MODE")
                self.pending_enable = False
                self.pending_since = None
            return

        self.start_align()

    def command_ready(self):
        if self.entry_direction not in (-1, 1):
            return False
        return self.mode_request in (MODE_CROSS, MODE_RETREAT)

    def compute_lateral_command(self, error, robot_yaw):
        v_n = lateral_velocity(
            error,
            self.kp_lat,
            self.deadband_lat,
            self.min_speed,
            self.max_speed,
        )

        nx = -math.sin(self.centerline_yaw)
        ny = math.cos(self.centerline_yaw)

        vx_map = v_n * nx
        vy_map = v_n * ny

        return map_velocity_to_base(vx_map, vy_map, robot_yaw)

    # ------------------------------------------------------------------
    # CROSS：对齐后持续前进，不再自己判断走了多远
    # ------------------------------------------------------------------
    def should_start_pass(self):
        return self.pass_enable and self.pass_speed > 0.0

    def start_pass(self):
        self.mode = "PASS"
        if self.pass_use_centerline_yaw:
            pass_yaw = self.centerline_yaw
        else:
            pass_yaw = self.entry_direction * math.pi * 0.5
        self.pass_direction = (
            math.cos(pass_yaw),
            math.sin(pass_yaw),
        )
        self.get_logger().info(
            "centerline pass started: "
            f"entry_direction={self.entry_direction}, "
            f"yaw={pass_yaw:.3f} rad, "
            f"speed={self.pass_speed:.3f} m/s"
        )

    def update_pass(self, robot_yaw, error, dt):
        if (
            self.pass_hold_lateral
            and abs(error) > self.pass_max_lat_error
        ):
            self.abort_with_fault("LATERAL_ERROR")
            return

        if self.pass_hold_lateral:
            vx_lat, vy_lat = self.compute_lateral_command(
                error,
                robot_yaw,
            )
        else:
            vx_lat = 0.0
            vy_lat = 0.0

        vx_fwd, vy_fwd = map_velocity_to_base(
            self.pass_direction[0] * self.pass_speed,
            self.pass_direction[1] * self.pass_speed,
            robot_yaw,
        )

        self.command_velocity(
            vx_lat + vx_fwd,
            vy_lat + vy_fwd,
            dt,
        )

    # ------------------------------------------------------------------
    # RETREAT：沿进入方向的反方向后退
    # ------------------------------------------------------------------
    def update_retreat(self, robot_yaw, error, dt):
        if abs(error) > self.retreat_max_lat_error:
            self.abort_with_fault("LATERAL_ERROR")
            return

        vx_lat, vy_lat = self.compute_lateral_command(error, robot_yaw)

        # 进入方向 +y 时向 -y 后退，进入方向 -y 时向 +y 后退
        retreat_map_y = -float(self.entry_direction) * self.retreat_speed
        vx_fwd, vy_fwd = map_velocity_to_base(
            0.0,
            retreat_map_y,
            robot_yaw,
        )

        self.command_velocity(
            vx_lat + vx_fwd,
            vy_lat + vy_fwd,
            dt,
        )

    def abort_with_fault(self, reason):
        self.mode = "DONE"
        self.inside_deadband_since = None
        self.stop()
        self.set_aligned(False)
        self.report_fault(reason)
        self.get_logger().warn(
            f"axis_align aborted: {reason}"
        )

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                Duration(seconds=self.tf_timeout),
            )
        except Exception as exc:
            now = time.monotonic()
            if now - self.last_tf_warn_time > 2.0:
                self.get_logger().warn(f"TF lookup failed: {exc}")
                self.last_tf_warn_time = now
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        return (
            translation.x,
            translation.y,
            quaternion_to_yaw(
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w,
            ),
        )

    def command_velocity(self, target_vx, target_vy, dt):
        max_delta = self.max_accel * dt

        vx = slew_limit(self.last_vx, target_vx, max_delta)
        vy = slew_limit(self.last_vy, target_vy, max_delta)

        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        self.cmd_publisher.publish(cmd)

        self.last_vx = vx
        self.last_vy = vy

    # ------------------------------------------------------------------
    # 订阅回调
    # ------------------------------------------------------------------
    def enable_callback(self, msg):
        if msg.data:
            if not self.pending_enable:
                self.pending_enable = True
                self.pending_since = time.monotonic()
        else:
            self.pending_enable = False
            self.pending_since = None
            self.stop_align()

    def mode_callback(self, msg):
        self.mode_request = int(msg.data)

    def entry_direction_callback(self, msg):
        self.entry_direction = int(msg.data)

    def report_fault(self, reason):
        self.fault_publisher.publish(String(data=str(reason)))

    # ------------------------------------------------------------------
    # 启停
    # ------------------------------------------------------------------
    def start_align(self):
        if self.enabled:
            return

        self.enabled = True
        self.pending_enable = True
        self.mode = "ALIGN"
        self.inside_deadband_since = None
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_control_time = time.monotonic()
        self.set_aligned(False)
        self.report_fault("")

        if self.mode_request == MODE_RETREAT:
            self.mode = "RETREAT"
            self.get_logger().info(
                "axis_align enabled: RETREAT, "
                f"entry_direction={self.entry_direction}, "
                f"retreat_speed={self.retreat_speed:.3f} m/s"
            )
        else:
            self.get_logger().info(
                "axis_align enabled: CROSS, "
                f"entry_direction={self.entry_direction}"
            )

    def stop_align(self):
        if not self.enabled:
            self.mode = "ALIGN"
            return
        self.enabled = False
        self.mode = "ALIGN"
        self.inside_deadband_since = None
        self.stop()
        self.set_aligned(False)
        self.get_logger().info("axis_align disabled")

    def set_aligned(self, aligned):
        if self.aligned == aligned:
            return

        self.aligned = aligned
        self.aligned_publisher.publish(Bool(data=aligned))

        if aligned:
            self.get_logger().info("centerline alignment reached")
        else:
            self.get_logger().info("centerline alignment lost")

    def stop(self):
        cmd = Twist()
        self.cmd_publisher.publish(cmd)
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.inside_deadband_since = None


def main(args=None):
    rclpy.init(args=args)
    node = AxisAlignNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_align()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
