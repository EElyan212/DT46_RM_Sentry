# 过洞检测节点：只回答“是否在洞里”。
#
# 全局路径相交、距离、接近洞口等判断已经删除：
#   - 过洞不再因为“接近洞口”自动启动；
#   - 是否开始过洞完全由行为树调用 /hole/pass Action 决定。
#
# 发布 /hole/status，字段定义见 rm_interfaces/msg/HoleStatus.msg。

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rm_interfaces.msg import HoleStatus
from tf2_ros import Buffer, TransformListener, TransformException

from rm_application.hole_geometry import point_in_rect


class HoleDetector(Node):
    def __init__(self):
        super().__init__("hole_detector")

        self.declare_parameter("enabled", True)
        self.declare_parameter("hole_x_min", 0.0)
        self.declare_parameter("hole_x_max", 0.0)
        self.declare_parameter("hole_y_min", 0.0)
        self.declare_parameter("hole_y_max", 0.0)
        self.declare_parameter("inside_debounce_time", 0.5)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("status_topic", "/hole/status")

        self.enabled = bool(self.get_parameter("enabled").value)
        self.x_min = float(self.get_parameter("hole_x_min").value)
        self.x_max = float(self.get_parameter("hole_x_max").value)
        self.y_min = float(self.get_parameter("hole_y_min").value)
        self.y_max = float(self.get_parameter("hole_y_max").value)
        self.inside_debounce_time = float(
            self.get_parameter("inside_debounce_time").value
        )
        self.publish_rate = float(
            self.get_parameter("publish_rate").value
        )
        self.map_frame = self.get_parameter("map_frame").value
        self.robot_frame = self.get_parameter("robot_frame").value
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

        self.last_inside = None
        self.inside_state = False
        self.inside_candidate = None
        self.inside_candidate_since = None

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

    def timer_callback(self):
        status = HoleStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = self.map_frame
        status.enabled = self.enabled
        status.inside = False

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
        current = bool(status.inside)

        previous = self.last_inside
        self.last_inside = current

        if previous is None:
            if current:
                self.get_logger().info("机器人已在洞区域内")
            return

        if previous == current:
            return

        if current:
            self.get_logger().info("机器人已进入洞区域")
        else:
            self.get_logger().info("机器人已离开洞区域")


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
