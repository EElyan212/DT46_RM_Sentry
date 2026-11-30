# 过洞检测节点：只回答“是否在洞里”“路径是否经过洞”“入洞方向”。
#
# 距离、接近洞口等判断已经删除：
#   - 过洞不再因为“接近洞口”自动启动；
#   - 出洞后也不再累计行驶距离；
#   - 是否开始过洞完全由行为树调用 /hole/pass Action 决定。
#
# 发布 /hole/status，字段定义见 rm_interfaces/msg/HoleStatus.msg。

import math

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from rm_interfaces.msg import HoleStatus
from tf2_ros import Buffer, TransformListener, TransformException

from rm_application.hole_geometry import (
    first_entry_y_sign,
    path_intersects_rect,
    point_in_rect,
)


class HoleDetector(Node):
    def __init__(self):
        super().__init__("hole_detector")

        self.declare_parameter("enabled", True)
        self.declare_parameter("hole_x_min", 0.0)
        self.declare_parameter("hole_x_max", 0.0)
        self.declare_parameter("hole_y_min", 0.0)
        self.declare_parameter("hole_y_max", 0.0)
        self.declare_parameter("path_timeout", 2.0)
        self.declare_parameter("inside_debounce_time", 0.5)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("status_topic", "/hole/status")

        self.enabled = bool(self.get_parameter("enabled").value)
        self.x_min = float(self.get_parameter("hole_x_min").value)
        self.x_max = float(self.get_parameter("hole_x_max").value)
        self.y_min = float(self.get_parameter("hole_y_min").value)
        self.y_max = float(self.get_parameter("hole_y_max").value)
        self.path_timeout = float(
            self.get_parameter("path_timeout").value
        )
        self.inside_debounce_time = float(
            self.get_parameter("inside_debounce_time").value
        )
        self.publish_rate = float(
            self.get_parameter("publish_rate").value
        )
        self.map_frame = self.get_parameter("map_frame").value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.plan_topic = self.get_parameter("plan_topic").value
        self.status_topic = self.get_parameter("status_topic").value

        self.rect = (self.x_min, self.x_max, self.y_min, self.y_max)
        self.rect_valid = (
            math.isfinite(self.x_min)
            and math.isfinite(self.x_max)
            and math.isfinite(self.y_min)
            and math.isfinite(self.y_max)
            and self.x_min < self.x_max
            and self.y_min < self.y_max
        )

        if not self.rect_valid:
            self.get_logger().warn(
                "洞区域参数无效，hole_detector 将保持禁用状态"
            )
            self.enabled = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_path = None
        self.latest_path_time = None
        self.path_intersects = False
        self.entry_y_sign = 0
        self.last_state = None
        self.inside_state = False
        self.inside_candidate = None
        self.inside_candidate_since = None

        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.path_subscription = self.create_subscription(
            Path,
            self.plan_topic,
            self.path_callback,
            path_qos,
        )
        self.status_publisher = self.create_publisher(
            HoleStatus,
            self.status_topic,
            10,
        )

        period = 1.0 / max(self.publish_rate, 0.1)
        self.timer = self.create_timer(period, self.timer_callback)

        self.get_logger().info(
            f"hole_detector 已启动，区域=({self.x_min:.2f}, "
            f"{self.x_max:.2f}, {self.y_min:.2f}, {self.y_max:.2f})"
        )

    def path_callback(self, msg):
        if not self.enabled:
            return

        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warn(
                f"忽略非 {self.map_frame} 坐标系的全局路径: "
                f"{msg.header.frame_id}",
                throttle_duration_sec=5.0,
            )
            return

        points = []
        for pose in msg.poses:
            x = float(pose.pose.position.x)
            y = float(pose.pose.position.y)
            if math.isfinite(x) and math.isfinite(y):
                points.append((x, y))

        if not points:
            self.latest_path = None
            self.latest_path_time = None
            self.path_intersects = False
            self.entry_y_sign = 0
            return

        self.latest_path = points
        self.path_intersects = path_intersects_rect(points, self.rect)
        self.entry_y_sign = first_entry_y_sign(points, self.rect)
        self.latest_path_time = self.get_clock().now()

    def timer_callback(self):
        status = HoleStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = self.map_frame
        status.enabled = self.enabled
        status.path_valid = False
        status.path_intersects = False
        status.inside = False
        status.entry_y_sign = self.entry_y_sign

        if not self.enabled:
            self.status_publisher.publish(status)
            return

        robot_position = self.get_robot_position()
        if robot_position is None:
            self.get_logger().warn(
                f"无法获取 {self.map_frame}->{self.robot_frame} 变换，"
                f"请检查 TF/里程计是否发布",
                throttle_duration_sec=5.0,
            )
            self.finalize_status(status)
            return

        # 是否在洞内只依赖 TF 与矩形，不依赖全局路径，
        # 这样静止放在洞里也能检测到。
        robot_x, robot_y = robot_position
        raw_inside = point_in_rect(
            robot_x,
            robot_y,
            self.x_min,
            self.x_max,
            self.y_min,
            self.y_max,
        )
        status.inside = self.update_inside(raw_inside)

        if self.latest_path is None or self.latest_path_time is None:
            self.get_logger().info(
                f"尚未收到全局路径 {self.plan_topic}，"
                f"暂只判断是否在洞内",
                throttle_duration_sec=5.0,
            )
            status.path_intersects = status.inside
            self.finalize_status(status)
            return

        path_age = (
            self.get_clock().now() - self.latest_path_time
        ).nanoseconds / 1e9
        if path_age > self.path_timeout:
            self.get_logger().warn(
                f"全局路径已超时 {path_age:.1f}s（阈值 "
                f"{self.path_timeout:.1f}s），等待新路径，"
                f"暂只判断是否在洞内",
                throttle_duration_sec=5.0,
            )
            status.path_intersects = status.inside
            self.finalize_status(status)
            return

        status.path_valid = True
        status.path_intersects = bool(
            self.path_intersects or status.inside
        )
        self.finalize_status(status)

    def finalize_status(self, status):
        self.log_transition(status)
        self.status_publisher.publish(status)

    def update_inside(self, raw_inside):
        # 只有进出洞状态持续时间满足条件才会更新状态，
        # 避免洞口边界处定位抖动导致状态反复跳变。
        if raw_inside == self.inside_state:
            self.inside_candidate = None
            self.inside_candidate_since = None
            return self.inside_state

        now = self.get_clock().now()
        if (
            self.inside_candidate != raw_inside
            or self.inside_candidate_since is None
        ):
            self.inside_candidate = raw_inside
            self.inside_candidate_since = now
            return self.inside_state

        elapsed = (
            now - self.inside_candidate_since
        ).nanoseconds / 1e9
        if elapsed >= self.inside_debounce_time:
            self.inside_state = raw_inside
            self.inside_candidate = None
            self.inside_candidate_since = None

        return self.inside_state

    def get_robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                Time(),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        return float(translation.x), float(translation.y)

    def log_transition(self, status):
        current = (
            bool(status.path_valid),
            bool(status.path_intersects),
            bool(status.inside),
        )

        previous = self.last_state
        self.last_state = current

        if previous is None:
            if current[2]:
                self.get_logger().info("机器人已在洞区域内")
            elif current[1]:
                self.get_logger().info("全局路径经过洞区域")
            return

        if previous == current:
            return

        if current[2] and not previous[2]:
            self.get_logger().info("机器人已进入洞区域")
        elif previous[2] and not current[2]:
            self.get_logger().info("机器人已离开洞区域")
        elif current[1] and not previous[1]:
            self.get_logger().info("全局路径经过洞区域")
        elif previous[1] and not current[1] and not current[2]:
            self.get_logger().info("全局路径已不再经过洞区域")


def main(args=None):
    rclpy.init(args=args)
    node = HoleDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
