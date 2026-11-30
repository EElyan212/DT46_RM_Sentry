"""过洞节点：HolePass Action Server + 阻塞式过洞状态机。

接口字段和调用时序见 rm_interfaces/action/HolePass.action 的详细注释。

核心约定：
  1. 只有收到 CMD_START 才开始过洞，不再根据 /hole/status 自动启动；
  2. 进入方向由本节点在 START 时用 TF 位姿 + 洞矩形按 y 轴判断；
  3. 入洞必须等到电控回传 gimbal_state=0 才使能 axis_align；
  4. 出洞瞬间立即 /hole/block=true，然后 cliss_mode=1，
     必须等到 gimbal_state=1 才算过洞完成；
  5. 同一时间只允许一个过洞任务；同一 task_id 不会重复执行。

线程模型：
  MultiThreadedExecutor(num_threads=2)
    - 线程 A：execute_callback 中阻塞运行状态机；
    - 线程 B：处理 Goal/取消、订阅回调和定时发布。
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Duration, Time
from rm_interfaces.action import HolePass
from rm_interfaces.msg import HoleGimbalStatus, HoleStatus
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener


# 进入方向：+1 表示沿 +y 穿洞（机器人从 -y 侧进入），
#           -1 表示沿 -y 穿洞（机器人从 +y 侧进入）。
DIR_UNKNOWN = 0
DIR_POS_Y = 1
DIR_NEG_Y = -1

# 阶段 / 位置 / 状态常量直接复用 Action 定义，避免两套编号不一致。
# 注意：常量统一声明在 Result 段（HolePass.Result.*），Feedback 段只保留字段，
# 原因见 HolePass.action 中 Feedback 段的说明。
PHASE_IDLE = HolePass.Result.PHASE_IDLE
PHASE_WAIT_GIMBAL = HolePass.Result.PHASE_WAIT_GIMBAL
PHASE_ENTERING = HolePass.Result.PHASE_ENTERING
PHASE_INSIDE = HolePass.Result.PHASE_INSIDE
PHASE_EXIT_TRAVEL = HolePass.Result.PHASE_EXIT_TRAVEL
PHASE_WAIT_EXIT_GIMBAL = HolePass.Result.PHASE_WAIT_EXIT_GIMBAL
PHASE_DONE = HolePass.Result.PHASE_DONE
PHASE_RETREATING = HolePass.Result.PHASE_RETREATING

POS_UNKNOWN = HolePass.Result.POS_UNKNOWN
POS_ENTRY_SAFE = HolePass.Result.POS_ENTRY_SAFE
POS_INSIDE = HolePass.Result.POS_INSIDE
POS_EXIT_SAFE = HolePass.Result.POS_EXIT_SAFE

STATUS_RUNNING = HolePass.Result.STATUS_RUNNING
STATUS_SUCCEEDED = HolePass.Result.STATUS_SUCCEEDED
STATUS_FAILED = HolePass.Result.STATUS_FAILED
STATUS_CANCELED = HolePass.Result.STATUS_CANCELED

# axis_align 模式，与 axis_align_node.py 中的 MODE_* 保持一致。
MODE_CROSS = 1
MODE_RETREAT = 2


# ======================================================================
# 纯函数：便于离线测试，不依赖 ROS
# ======================================================================
def determine_entry_direction(
    robot_y,
    hole_y_min,
    hole_y_max,
    inside,
):
    """按 y 轴判断进入方向。

    返回 (entry_direction, failure_reason)：
      - 机器人位于 +y 侧（robot_y > y_max）：向 -y 穿洞，返回 -1；
      - 机器人位于 -y 侧（robot_y < y_min）：向 +y 穿洞，返回 +1；
      - 已经在洞内：拒绝，ALREADY_INSIDE；
      - y 落在洞范围内但不在洞内（洞口侧面）：兜底拒绝，
        INVALID_START_POSE。正常行为树只在洞前交接点调用，不会出现。
    """
    if inside:
        return DIR_UNKNOWN, "ALREADY_INSIDE"

    if robot_y > hole_y_max:
        return DIR_NEG_Y, ""

    if robot_y < hole_y_min:
        return DIR_POS_Y, ""

    return DIR_UNKNOWN, "INVALID_START_POSE"


def classify_position(
    robot_xy,
    inside,
    entry_direction,
    hole_y_min,
    hole_y_max,
):
    """把机器人位置归入 POS_*，不计算任何距离。"""
    if inside:
        return POS_INSIDE

    if robot_xy is None:
        return POS_UNKNOWN

    if entry_direction == DIR_POS_Y:
        # 从 -y 侧进入，出口在 +y 侧
        if robot_xy[1] > hole_y_max:
            return POS_EXIT_SAFE
        if robot_xy[1] < hole_y_min:
            return POS_ENTRY_SAFE
        return POS_UNKNOWN

    if entry_direction == DIR_NEG_Y:
        # 从 +y 侧进入，出口在 -y 侧
        if robot_xy[1] < hole_y_min:
            return POS_EXIT_SAFE
        if robot_xy[1] > hole_y_max:
            return POS_ENTRY_SAFE
        return POS_UNKNOWN

    return POS_UNKNOWN


def is_normal_exit(robot_y, entry_direction, hole_y_min, hole_y_max):
    """出洞位置是否在入口方向的相反侧（即正常出口侧）。"""
    if entry_direction == DIR_POS_Y:
        return robot_y > hole_y_max
    if entry_direction == DIR_NEG_Y:
        return robot_y < hole_y_min
    return False


def is_on_entry_side(robot_y, entry_direction, hole_y_min, hole_y_max):
    """机器人是否已经回到入口侧、洞外。"""
    if entry_direction == DIR_POS_Y:
        return robot_y < hole_y_min
    if entry_direction == DIR_NEG_Y:
        return robot_y > hole_y_max
    return False


def can_handover_for(position):
    """只有停在入口侧或出口侧洞外，才允许把控制权交回导航。"""
    return position in (POS_ENTRY_SAFE, POS_EXIT_SAFE)


class HoleBehavior(Node):
    def __init__(self):
        super().__init__("hole_behavior")

        self._declare_parameters()
        self._load_parameters()
        self._init_state()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.io_cb_group = MutuallyExclusiveCallbackGroup()
        self.action_cb_group = ReentrantCallbackGroup()

        self._init_publishers()
        self._init_subscriptions()

        period = 1.0 / max(self.control_rate, 1.0)
        self.io_timer = self.create_timer(
            period,
            self.io_timer_callback,
            callback_group=self.io_cb_group,
        )

        self.action_server = ActionServer(
            self,
            HolePass,
            self.action_name,
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.action_cb_group,
        )

        self.get_logger().info(
            f"hole_behavior 已启动，Action={self.action_name}，"
            f"洞矩形=({self.hole_x_min:.2f}, {self.hole_x_max:.2f}, "
            f"{self.hole_y_min:.2f}, {self.hole_y_max:.2f})"
        )

    # ------------------------------------------------------------------
    # 初始化
    # ------------------------------------------------------------------
    def _declare_parameters(self):
        self.declare_parameter("action_name", "/hole/pass")
        self.declare_parameter("hole_status_topic", "/hole/status")
        self.declare_parameter("hole_block_topic", "/hole/block")
        self.declare_parameter(
            "gimbal_status_topic", "/hole/gimbal_state"
        )
        self.declare_parameter("cliss_mode_topic", "/gimbal/cliss_mode")
        self.declare_parameter(
            "axis_align_enable_topic", "/axis_align/enable"
        )
        self.declare_parameter("axis_align_mode_topic", "/axis_align/mode")
        self.declare_parameter(
            "axis_align_entry_direction_topic",
            "/axis_align/entry_direction",
        )
        self.declare_parameter(
            "axis_align_fault_topic", "/axis_align/fault"
        )

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("tf_timeout", 0.2)

        # 洞矩形必须与 hole_detector 保持一致，用于判断进入方向和出洞侧。
        self.declare_parameter("hole_x_min", 0.0)
        self.declare_parameter("hole_x_max", 0.0)
        self.declare_parameter("hole_y_min", 0.0)
        self.declare_parameter("hole_y_max", 0.0)

        self.declare_parameter("status_timeout", 1.0)
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("gimbal_state_timeout", 3.0)
        self.declare_parameter("exit_gimbal_state_timeout", 3.0)
        self.declare_parameter("entry_timeout", 15.0)
        self.declare_parameter("retreat_timeout", 20.0)
        self.declare_parameter("motion_stall_timeout", 5.0)
        self.declare_parameter("motion_stall_distance", 0.02)
        self.declare_parameter("cancel_wait_timeout", 3.0)

        self.declare_parameter("cliss_mode_entry", 0)
        self.declare_parameter("cliss_mode_exit", 1)

        # 调试用：串口云台状态未接入时，按延迟模拟 state 回传。
        self.declare_parameter("simulate_gimbal_state", False)
        self.declare_parameter("simulate_gimbal_delay", 1.0)

    def _load_parameters(self):
        self.action_name = self.get_parameter("action_name").value
        self.hole_status_topic = self.get_parameter(
            "hole_status_topic"
        ).value
        self.hole_block_topic = self.get_parameter(
            "hole_block_topic"
        ).value
        self.gimbal_status_topic = self.get_parameter(
            "gimbal_status_topic"
        ).value
        self.cliss_mode_topic = self.get_parameter(
            "cliss_mode_topic"
        ).value
        self.axis_align_enable_topic = self.get_parameter(
            "axis_align_enable_topic"
        ).value
        self.axis_align_mode_topic = self.get_parameter(
            "axis_align_mode_topic"
        ).value
        self.axis_align_entry_direction_topic = self.get_parameter(
            "axis_align_entry_direction_topic"
        ).value
        self.axis_align_fault_topic = self.get_parameter(
            "axis_align_fault_topic"
        ).value

        self.map_frame = self.get_parameter("map_frame").value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.tf_timeout = max(
            float(self.get_parameter("tf_timeout").value), 0.0
        )

        self.hole_x_min = float(self.get_parameter("hole_x_min").value)
        self.hole_x_max = float(self.get_parameter("hole_x_max").value)
        self.hole_y_min = float(self.get_parameter("hole_y_min").value)
        self.hole_y_max = float(self.get_parameter("hole_y_max").value)

        self.status_timeout = max(
            float(self.get_parameter("status_timeout").value), 0.0
        )
        self.control_rate = max(
            float(self.get_parameter("control_rate").value), 1.0
        )
        self.gimbal_state_timeout = max(
            float(self.get_parameter("gimbal_state_timeout").value), 0.0
        )
        self.exit_gimbal_state_timeout = max(
            float(
                self.get_parameter(
                    "exit_gimbal_state_timeout"
                ).value
            ),
            0.0,
        )
        self.entry_timeout = max(
            float(self.get_parameter("entry_timeout").value), 0.0
        )
        self.retreat_timeout = max(
            float(self.get_parameter("retreat_timeout").value), 0.0
        )
        self.motion_stall_timeout = max(
            float(self.get_parameter("motion_stall_timeout").value), 0.0
        )
        self.motion_stall_distance = max(
            float(self.get_parameter("motion_stall_distance").value), 0.0
        )
        self.cancel_wait_timeout = max(
            float(self.get_parameter("cancel_wait_timeout").value), 0.0
        )

        self.cliss_mode_entry = int(
            self.get_parameter("cliss_mode_entry").value
        )
        self.cliss_mode_exit = int(
            self.get_parameter("cliss_mode_exit").value
        )
        self.simulate_gimbal_state = bool(
            self.get_parameter("simulate_gimbal_state").value
        )
        self.simulate_gimbal_delay = max(
            float(self.get_parameter("simulate_gimbal_delay").value), 0.0
        )

    def _init_state(self):
        self._lock = threading.Lock()
        self._control_period = 1.0 / max(self.control_rate, 1.0)

        self.block = False
        self.cliss_mode = self.cliss_mode_exit
        self._cliss_mode_time = time.monotonic()

        self.latest_status = None
        self.latest_status_time = None

        self.gimbal_state = -1
        self._gimbal_state_time = None

        self._axis_fault = ""
        self._axis_fault_time = None
        self._axis_mode = MODE_CROSS
        self._axis_direction = DIR_UNKNOWN
        self._axis_enable = False

        self._active_task_id = None
        self._active_direction = DIR_UNKNOWN
        self._active_phase = PHASE_IDLE
        self._cancel_event = threading.Event()
        self._task_finished = threading.Event()
        self._task_finished.set()

        self._task_directions = {}
        self._direction_order = []
        self._completed = {}
        self._completed_order = []
        self._max_cached_tasks = 50

    def _init_publishers(self):
        self.block_publisher = self.create_publisher(
            Bool, self.hole_block_topic, 10
        )
        self.cliss_mode_publisher = self.create_publisher(
            Int32, self.cliss_mode_topic, 10
        )
        self.axis_enable_publisher = self.create_publisher(
            Bool, self.axis_align_enable_topic, 10
        )

        command_qos = self._transient_local_qos()
        self.axis_mode_publisher = self.create_publisher(
            Int32, self.axis_align_mode_topic, command_qos
        )
        self.axis_direction_publisher = self.create_publisher(
            Int32,
            self.axis_align_entry_direction_topic,
            command_qos,
        )

    def _init_subscriptions(self):
        self.create_subscription(
            HoleStatus,
            self.hole_status_topic,
            self.status_callback,
            10,
            callback_group=self.io_cb_group,
        )
        self.create_subscription(
            HoleGimbalStatus,
            self.gimbal_status_topic,
            self.gimbal_status_callback,
            10,
            callback_group=self.io_cb_group,
        )
        self.create_subscription(
            String,
            self.axis_align_fault_topic,
            self.axis_fault_callback,
            10,
            callback_group=self.io_cb_group,
        )

    def _transient_local_qos(self):
        return QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

    # ------------------------------------------------------------------
    # 订阅回调（线程 B）
    # ------------------------------------------------------------------
    def status_callback(self, msg):
        self.latest_status = msg
        self.latest_status_time = self.get_clock().now()

    def gimbal_status_callback(self, msg):
        state = int(msg.state) if msg.valid else -1
        with self._lock:
            self.gimbal_state = state
            self._gimbal_state_time = time.monotonic()

    def axis_fault_callback(self, msg):
        reason = str(msg.data).strip()
        with self._lock:
            self._axis_fault = reason
            self._axis_fault_time = time.monotonic()

    def io_timer_callback(self):
        """周期性重发安全门和云台指令，保证串口看门狗不超时。"""
        with self._lock:
            self.block_publisher.publish(Bool(data=self.block))
            self.cliss_mode_publisher.publish(
                Int32(data=self.cliss_mode)
            )
            self.axis_mode_publisher.publish(
                Int32(data=self._axis_mode)
            )
            self.axis_direction_publisher.publish(
                Int32(data=self._axis_direction)
            )
            self.axis_enable_publisher.publish(
                Bool(data=self._axis_enable)
            )

    # ------------------------------------------------------------------
    # Action 回调
    # ------------------------------------------------------------------
    def goal_callback(self, goal_request):
        # 不在 goal_callback 里拒绝，保证调用方总能拿到带 failure_reason
        # 的 Result，而不是一个没有解释的拒绝。
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self._cancel_event.set()
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        command = int(goal_handle.request.command)

        if command == HolePass.Goal.CMD_START:
            return self._run_start(goal_handle)

        if command == HolePass.Goal.CMD_RETREAT:
            return self._run_retreat(goal_handle)

        if command == HolePass.Goal.CMD_CANCEL:
            return self._run_cancel(goal_handle)

        return self._reject(
            goal_handle,
            str(goal_handle.request.task_id),
            "INVALID_GOAL",
            POS_UNKNOWN,
            True,
        )

    # ------------------------------------------------------------------
    # CMD_START
    # ------------------------------------------------------------------
    def _run_start(self, goal_handle):
        task_id = str(goal_handle.request.task_id).strip()

        if not task_id:
            return self._reject(
                goal_handle, task_id, "INVALID_GOAL",
                POS_UNKNOWN, True,
            )

        cached = self._cached_result(task_id)
        if cached is not None:
            return self._replay_cached(goal_handle, cached)

        with self._lock:
            busy = self._active_task_id is not None
        if busy:
            return self._reject(
                goal_handle, task_id, "BUSY", POS_UNKNOWN, True,
            )

        status = self._fresh_status()
        if status is None:
            return self._reject(
                goal_handle, task_id, "STATUS_TIMEOUT",
                POS_UNKNOWN, True,
            )

        if not status.enabled:
            return self._reject(
                goal_handle, task_id, "HOLE_DISABLED",
                POS_UNKNOWN, True,
            )

        robot_xy = self._lookup_robot_xy()
        if robot_xy is None:
            return self._reject(
                goal_handle, task_id, "LOCALIZATION_LOST",
                POS_UNKNOWN, False,
            )

        direction, reason = determine_entry_direction(
            robot_xy[1],
            self.hole_y_min,
            self.hole_y_max,
            bool(status.inside),
        )
        if direction == DIR_UNKNOWN:
            position = (
                POS_INSIDE
                if reason == "ALREADY_INSIDE"
                else POS_UNKNOWN
            )
            handover = can_handover_for(position)
            return self._reject(
                goal_handle, task_id, reason, position, handover,
            )

        if not self._begin_task(task_id, direction):
            return self._reject(
                goal_handle, task_id, "BUSY", POS_UNKNOWN, True,
            )

        self._remember_direction(task_id, direction)

        try:
            return self._run_crossing(goal_handle, task_id, direction)
        finally:
            self._end_task()

    def _run_crossing(self, goal_handle, task_id, direction):
        # 1) 阻塞底盘，请求入洞云台姿态，等待 gimbal_state=0
        self._set_block(True)
        self._set_cliss_mode(self.cliss_mode_entry)
        self._set_phase(PHASE_WAIT_GIMBAL)

        result = self._wait_gimbal(
            goal_handle, task_id, direction,
            PHASE_WAIT_GIMBAL,
            target=0,
            timeout=self.gimbal_state_timeout,
            timeout_reason="GIMBAL_TIMEOUT",
            timeout_position=POS_ENTRY_SAFE,
            timeout_handover=True,
            cancel_position=POS_ENTRY_SAFE,
            cancel_handover=True,
        )
        if result is not None:
            return result

        # 2) 确认入洞姿态后才允许使能 axis_align，等待真正进入洞内
        self._set_phase(PHASE_ENTERING)
        # 云台已到位，解除安全门，让 axis_align 的 /cmd_vel 真正生效
        self._set_block(False)
        self._start_axis_align(MODE_CROSS, direction)
        deadline = time.monotonic() + self.entry_timeout

        while True:
            if self._cancel_requested(goal_handle):
                position = self._current_position(
                    direction, POS_ENTRY_SAFE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_CANCELED,
                    PHASE_ENTERING, "CANCELED", position,
                    can_handover_for(position), direction=direction,
                )

            fault = self._take_axis_fault()
            if fault:
                position = self._current_position(
                    direction, POS_ENTRY_SAFE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_ENTERING, fault, position,
                    can_handover_for(position), direction=direction,
                )

            status = self._fresh_status()
            if status is None:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_ENTERING, "STATUS_TIMEOUT",
                    POS_UNKNOWN, False, direction=direction,
                )

            if status.inside:
                break

            if time.monotonic() > deadline:
                position = self._current_position(
                    direction, POS_ENTRY_SAFE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_ENTERING, "ALIGN_TIMEOUT", position,
                    can_handover_for(position), direction=direction,
                )

            self._publish_feedback(
                goal_handle, task_id, STATUS_RUNNING, PHASE_ENTERING,
                "", self._current_position(direction, POS_ENTRY_SAFE),
                False, direction,
            )
            self._sleep_control()

        # 3) 已进入洞内，保持 cliss_mode=0，等待 inside 由 true 变 false
        self._set_phase(PHASE_INSIDE)
        self.get_logger().info(
            f"task {task_id} 已进入洞内，"
            f"entry_direction={direction}"
        )

        last_move_pose = self._lookup_robot_xy()
        last_move_time = time.monotonic()
        pose_lost_since = None

        while True:
            if self._cancel_requested(goal_handle):
                return self._finish_task(
                    goal_handle, task_id, STATUS_CANCELED,
                    PHASE_INSIDE, "CANCELED", POS_INSIDE, False,
                    direction=direction,
                )

            fault = self._take_axis_fault()
            if fault:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_INSIDE, fault, POS_INSIDE, False,
                    direction=direction,
                )

            status = self._fresh_status()
            if status is None:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_INSIDE, "STATUS_TIMEOUT", POS_INSIDE, False,
                    direction=direction,
                )

            if not status.inside:
                break

            now = time.monotonic()
            pose = self._lookup_robot_xy()
            if pose is None:
                if pose_lost_since is None:
                    pose_lost_since = now
                elif now - pose_lost_since > self.status_timeout:
                    return self._finish_task(
                        goal_handle, task_id, STATUS_FAILED,
                        PHASE_INSIDE, "LOCALIZATION_LOST",
                        POS_INSIDE, False, direction=direction,
                    )
            else:
                pose_lost_since = None
                if last_move_pose is not None:
                    moved = math.hypot(
                        pose[0] - last_move_pose[0],
                        pose[1] - last_move_pose[1],
                    )
                    if moved >= self.motion_stall_distance:
                        last_move_pose = pose
                        last_move_time = now
                else:
                    last_move_pose = pose
                    last_move_time = now

            if now - last_move_time > self.motion_stall_timeout:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_INSIDE, "MOTION_STALLED", POS_INSIDE, False,
                    direction=direction,
                )

            self._publish_feedback(
                goal_handle, task_id, STATUS_RUNNING, PHASE_INSIDE,
                "", POS_INSIDE, False, direction,
            )
            self._sleep_control()

        # 4) 检测到出洞：立即停车，判断是从出口侧还是入口侧出来的
        self._set_phase(PHASE_EXIT_TRAVEL)
        self._stop_axis_align()
        self._set_block(True)

        pose = self._lookup_robot_xy()
        if pose is None:
            return self._finish_task(
                goal_handle, task_id, STATUS_FAILED,
                PHASE_EXIT_TRAVEL, "LOCALIZATION_LOST",
                POS_UNKNOWN, False, direction=direction,
            )

        if not is_normal_exit(
            pose[1], direction, self.hole_y_min, self.hole_y_max
        ):
            position = classify_position(
                pose, False, direction,
                self.hole_y_min, self.hole_y_max,
            )
            self.get_logger().warn(
                f"task {task_id} 从入口侧退出，"
                f"y={pose[1]:.2f}"
            )
            return self._finish_task(
                goal_handle, task_id, STATUS_FAILED,
                PHASE_EXIT_TRAVEL, "EXIT_ON_ENTRY_SIDE",
                position, can_handover_for(position),
                direction=direction,
            )

        # 5) 正常出口侧：请求出洞/正常云台姿态，等待 gimbal_state=1
        self._set_cliss_mode(self.cliss_mode_exit)
        self._set_phase(PHASE_WAIT_EXIT_GIMBAL)

        result = self._wait_gimbal(
            goal_handle, task_id, direction,
            PHASE_WAIT_EXIT_GIMBAL,
            target=1,
            timeout=self.exit_gimbal_state_timeout,
            timeout_reason="EXIT_GIMBAL_TIMEOUT",
            timeout_position=POS_EXIT_SAFE,
            timeout_handover=True,
            cancel_position=POS_EXIT_SAFE,
            cancel_handover=True,
        )
        if result is not None:
            return result

        self._set_phase(PHASE_DONE)
        self.get_logger().info(f"task {task_id} 过洞完成")
        return self._finish_task(
            goal_handle, task_id, STATUS_SUCCEEDED,
            PHASE_DONE, "", POS_EXIT_SAFE, True,
            crossing=True, direction=direction,
        )

    # ------------------------------------------------------------------
    # CMD_RETREAT
    # ------------------------------------------------------------------
    def _run_retreat(self, goal_handle):
        task_id = str(goal_handle.request.task_id).strip()
        related = str(goal_handle.request.related_task_id).strip()

        if not task_id:
            return self._reject(
                goal_handle, task_id, "INVALID_GOAL",
                POS_UNKNOWN, True,
            )

        cached = self._cached_result(task_id)
        if cached is not None:
            return self._replay_cached(goal_handle, cached)

        if not related:
            return self._reject(
                goal_handle, task_id, "TASK_NOT_FOUND",
                POS_UNKNOWN, True,
            )

        direction = self._direction_of(related)
        if direction == DIR_UNKNOWN:
            return self._reject(
                goal_handle, task_id, "TASK_NOT_FOUND",
                POS_UNKNOWN, True,
            )

        with self._lock:
            busy = self._active_task_id is not None
        if busy:
            return self._reject(
                goal_handle, task_id, "BUSY", POS_UNKNOWN, True,
            )

        if not self._begin_task(task_id, direction):
            return self._reject(
                goal_handle, task_id, "BUSY", POS_UNKNOWN, True,
            )

        self._remember_direction(task_id, direction)

        try:
            return self._run_retreating(
                goal_handle, task_id, direction,
            )
        finally:
            self._end_task()

    def _run_retreating(self, goal_handle, task_id, direction):
        self._set_block(True)
        self._set_phase(PHASE_RETREATING)
        # 后退同样需要先解除安全门，否则 axis_align 发布的 /cmd_vel 会被清零
        self._set_block(False)
        self._start_axis_align(MODE_RETREAT, direction)
        self.get_logger().info(
            f"task {task_id} 开始后退，entry_direction={direction}"
        )

        deadline = time.monotonic() + self.retreat_timeout
        pose_lost_since = None

        while True:
            if self._cancel_requested(goal_handle):
                position = self._current_position(
                    direction, POS_INSIDE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_CANCELED,
                    PHASE_RETREATING, "CANCELED", position,
                    can_handover_for(position), direction=direction,
                )

            fault = self._take_axis_fault()
            if fault:
                position = self._current_position(
                    direction, POS_INSIDE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_RETREATING, fault, position,
                    can_handover_for(position), direction=direction,
                )

            status = self._fresh_status()
            if status is None:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_RETREATING, "STATUS_TIMEOUT",
                    self._current_position(direction, POS_INSIDE),
                    False, direction=direction,
                )

            now = time.monotonic()
            pose = self._lookup_robot_xy()
            if pose is None:
                if pose_lost_since is None:
                    pose_lost_since = now
                elif now - pose_lost_since > self.status_timeout:
                    return self._finish_task(
                        goal_handle, task_id, STATUS_FAILED,
                        PHASE_RETREATING, "LOCALIZATION_LOST",
                        POS_UNKNOWN, False, direction=direction,
                    )
            else:
                pose_lost_since = None
                if not status.inside and is_on_entry_side(
                    pose[1], direction,
                    self.hole_y_min, self.hole_y_max,
                ):
                    break

            if now > deadline:
                position = self._current_position(
                    direction, POS_INSIDE
                )
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    PHASE_RETREATING, "RETREAT_TIMEOUT", position,
                    can_handover_for(position), direction=direction,
                )

            self._publish_feedback(
                goal_handle, task_id, STATUS_RUNNING,
                PHASE_RETREATING, "",
                self._current_position(direction, POS_INSIDE),
                False, direction,
            )
            self._sleep_control()

        # 已回到入口侧，恢复云台到正常姿态，等待 gimbal_state=1
        self._stop_axis_align()
        self._set_block(True)
        self._set_cliss_mode(self.cliss_mode_exit)
        self._set_phase(PHASE_WAIT_EXIT_GIMBAL)

        result = self._wait_gimbal(
            goal_handle, task_id, direction,
            PHASE_WAIT_EXIT_GIMBAL,
            target=1,
            timeout=self.exit_gimbal_state_timeout,
            timeout_reason="EXIT_GIMBAL_TIMEOUT",
            timeout_position=POS_ENTRY_SAFE,
            timeout_handover=True,
            cancel_position=POS_ENTRY_SAFE,
            cancel_handover=True,
        )
        if result is not None:
            return result

        self._set_phase(PHASE_DONE)
        self.get_logger().info(f"task {task_id} 已退回入口侧")
        return self._finish_task(
            goal_handle, task_id, STATUS_SUCCEEDED,
            PHASE_DONE, "", POS_ENTRY_SAFE, True,
            crossing=False, direction=direction,
        )

    # ------------------------------------------------------------------
    # CMD_CANCEL
    # ------------------------------------------------------------------
    def _run_cancel(self, goal_handle):
        task_id = str(goal_handle.request.task_id).strip()
        related = str(goal_handle.request.related_task_id).strip()

        if not task_id:
            return self._reject(
                goal_handle, task_id, "INVALID_GOAL",
                POS_UNKNOWN, True,
            )

        with self._lock:
            active = self._active_task_id

        if active is not None and active == related:
            self._cancel_event.set()
            self._task_finished.wait(
                timeout=self.cancel_wait_timeout
            )

        snapshot = self._cached_result(related)
        if snapshot is None:
            return self._reject(
                goal_handle, task_id, "TASK_NOT_FOUND",
                POS_UNKNOWN, True,
            )

        # CANCEL 命令本身成功执行，因此 Action 层使用 succeed()；
        # 但 Result.status 表示“被取消任务”的最终状态，为 CANCELED。
        return self._complete(
            goal_handle,
            task_id,
            STATUS_CANCELED,
            snapshot["phase"],
            "CANCELED",
            snapshot["current_position"],
            snapshot["can_handover"],
            False,
            snapshot["entry_direction"],
            "succeed",
        )

    # ------------------------------------------------------------------
    # 云台状态等待
    # ------------------------------------------------------------------
    def _wait_gimbal(
        self,
        goal_handle,
        task_id,
        direction,
        phase,
        target,
        timeout,
        timeout_reason,
        timeout_position,
        timeout_handover,
        cancel_position,
        cancel_handover,
    ):
        """等待 gimbal_state == target。

        返回 None 表示等到；否则返回已经构造好的失败/取消 Result。
        """
        deadline = time.monotonic() + max(timeout, 0.0)

        while True:
            if self._cancel_requested(goal_handle):
                return self._finish_task(
                    goal_handle, task_id, STATUS_CANCELED,
                    phase, "CANCELED", cancel_position,
                    cancel_handover, direction=direction,
                )

            if self._gimbal_ready(target):
                self.get_logger().info(
                    f"task {task_id} 收到 gimbal_state={target}"
                )
                return None

            if time.monotonic() > deadline:
                return self._finish_task(
                    goal_handle, task_id, STATUS_FAILED,
                    phase, timeout_reason, timeout_position,
                    timeout_handover, direction=direction,
                )

            self._publish_feedback(
                goal_handle, task_id, STATUS_RUNNING, phase, "",
                self._current_position(
                    direction, timeout_position
                ),
                False, direction,
            )
            self._sleep_control()

    def _gimbal_ready(self, target):
        if self.simulate_gimbal_state:
            elapsed = time.monotonic() - self._cliss_mode_time
            return elapsed >= self.simulate_gimbal_delay

        with self._lock:
            state = self.gimbal_state
            stamp = self._gimbal_state_time

        if stamp is None:
            return False

        if time.monotonic() - stamp > self.status_timeout:
            return False

        return state == target

    # ------------------------------------------------------------------
    # 控制输出
    # ------------------------------------------------------------------
    def _set_block(self, blocked):
        blocked = bool(blocked)
        with self._lock:
            changed = blocked != self.block
            self.block = blocked
            # 在锁内发布，避免定时器把旧状态发在本次状态之后
            self.block_publisher.publish(Bool(data=blocked))

        if changed:
            if blocked:
                self.get_logger().info("已关闭底盘速度输出")
            else:
                self.get_logger().info("已恢复底盘速度输出")

    def _set_cliss_mode(self, mode):
        mode = int(mode)
        with self._lock:
            changed = mode != self.cliss_mode
            self.cliss_mode = mode
            self._cliss_mode_time = time.monotonic()
            self.cliss_mode_publisher.publish(Int32(data=mode))

        if changed:
            self.get_logger().info(f"cliss_mode -> {mode}")

    def _start_axis_align(self, mode, direction):
        with self._lock:
            self._axis_fault = ""
            self._axis_fault_time = None
            self._axis_mode = int(mode)
            self._axis_direction = int(direction)
            self._axis_enable = True
            self.axis_mode_publisher.publish(Int32(data=int(mode)))
            self.axis_direction_publisher.publish(
                Int32(data=int(direction))
            )
            self.axis_enable_publisher.publish(Bool(data=True))

    def _stop_axis_align(self):
        with self._lock:
            self._axis_enable = False
            self.axis_enable_publisher.publish(Bool(data=False))

    def _set_phase(self, phase):
        with self._lock:
            self._active_phase = int(phase)

    # ------------------------------------------------------------------
    # 任务生命周期与结果
    # ------------------------------------------------------------------
    def _begin_task(self, task_id, direction):
        with self._lock:
            if self._active_task_id is not None:
                return False
            self._active_task_id = task_id
            self._active_direction = int(direction)
            self._active_phase = PHASE_IDLE
            self._cancel_event.clear()
            self._task_finished.clear()
            return True

    def _end_task(self):
        with self._lock:
            self._active_task_id = None
            self._active_direction = DIR_UNKNOWN
            self._active_phase = PHASE_IDLE
        self._task_finished.set()

    def _finish_task(
        self,
        goal_handle,
        task_id,
        status,
        phase,
        reason,
        position,
        handover,
        crossing=False,
        direction=DIR_UNKNOWN,
    ):
        """结束一个已经注册的过洞任务：收油门、发布最终结果并缓存。"""
        self._stop_axis_align()
        self._set_block(not handover)
        return self._complete(
            goal_handle, task_id, status, phase, reason,
            position, handover, crossing, direction, None,
        )

    def _reject(
        self,
        goal_handle,
        task_id,
        reason,
        position,
        handover,
        direction=DIR_UNKNOWN,
    ):
        """拒绝一个尚未开始的任务，不触碰正在运行任务的底盘控制。"""
        return self._complete(
            goal_handle, task_id, STATUS_FAILED, PHASE_IDLE,
            reason, position, handover, False, direction, None,
            cache=False,
        )

    def _complete(
        self,
        goal_handle,
        task_id,
        status,
        phase,
        reason,
        position,
        handover,
        crossing,
        direction,
        goal_state,
        cache=True,
    ):
        result = HolePass.Result()
        result.task_id = task_id
        result.status = int(status)
        result.phase = int(phase)
        result.failure_reason = reason
        result.current_position = int(position)
        result.can_handover = bool(handover)
        result.crossing_completed = bool(crossing)
        result.cliss_mode = int(self.cliss_mode)
        result.gimbal_state = int(self.gimbal_state)
        result.entry_direction = int(direction)

        self._publish_feedback(
            goal_handle, task_id, status, phase, reason,
            position, handover, direction,
        )

        if goal_state == "succeed":
            goal_handle.succeed()
        elif goal_state == "abort":
            goal_handle.abort()
        elif goal_state == "canceled":
            goal_handle.canceled()
        elif status == STATUS_SUCCEEDED:
            goal_handle.succeed()
        elif status == STATUS_CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()

        if cache:
            self._cache_result(result)

        return result

    def _publish_feedback(
        self,
        goal_handle,
        task_id,
        status,
        phase,
        reason,
        position,
        handover,
        direction,
    ):
        feedback = HolePass.Feedback()
        feedback.task_id = task_id
        feedback.status = int(status)
        feedback.phase = int(phase)
        feedback.failure_reason = reason
        feedback.current_position = int(position)
        feedback.can_handover = bool(handover)
        feedback.cliss_mode = int(self.cliss_mode)
        feedback.gimbal_state = int(self.gimbal_state)
        feedback.entry_direction = int(direction)

        try:
            goal_handle.publish_feedback(feedback)
        except Exception:
            pass

    def _cache_result(self, result):
        if not result.task_id:
            return

        snapshot = {
            "task_id": result.task_id,
            "status": int(result.status),
            "phase": int(result.phase),
            "failure_reason": result.failure_reason,
            "current_position": int(result.current_position),
            "can_handover": bool(result.can_handover),
            "crossing_completed": bool(result.crossing_completed),
            "cliss_mode": int(result.cliss_mode),
            "gimbal_state": int(result.gimbal_state),
            "entry_direction": int(result.entry_direction),
        }

        with self._lock:
            self._completed[result.task_id] = snapshot
            self._completed_order.append(result.task_id)
            while len(self._completed_order) > self._max_cached_tasks:
                oldest = self._completed_order.pop(0)
                self._completed.pop(oldest, None)

    def _cached_result(self, task_id):
        if not task_id:
            return None
        with self._lock:
            snapshot = self._completed.get(task_id)
        if snapshot is None:
            return None
        return dict(snapshot)

    def _replay_cached(self, goal_handle, snapshot):
        result = HolePass.Result()
        for key, value in snapshot.items():
            setattr(result, key, value)

        status = int(result.status)
        if status == STATUS_SUCCEEDED:
            goal_handle.succeed()
        elif status == STATUS_CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()

        return result

    def _remember_direction(self, task_id, direction):
        with self._lock:
            self._task_directions[task_id] = int(direction)
            self._direction_order.append(task_id)
            while len(self._direction_order) > self._max_cached_tasks:
                oldest = self._direction_order.pop(0)
                self._task_directions.pop(oldest, None)

    def _direction_of(self, task_id):
        if not task_id:
            return DIR_UNKNOWN
        with self._lock:
            return int(
                self._task_directions.get(task_id, DIR_UNKNOWN)
            )

    # ------------------------------------------------------------------
    # 查询辅助
    # ------------------------------------------------------------------
    def _fresh_status(self):
        if (
            self.latest_status is None
            or self.latest_status_time is None
        ):
            return None

        age = (
            self.get_clock().now() - self.latest_status_time
        ).nanoseconds / 1e9
        if age > self.status_timeout:
            return None

        return self.latest_status

    def _lookup_robot_xy(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                Time(),
                Duration(seconds=self.tf_timeout),
            )
        except Exception:
            return None

        translation = transform.transform.translation
        return float(translation.x), float(translation.y)

    def _current_position(self, direction, fallback):
        status = self._fresh_status()
        if status is not None and status.inside:
            return POS_INSIDE

        pose = self._lookup_robot_xy()
        position = classify_position(
            pose, False, direction,
            self.hole_y_min, self.hole_y_max,
        )
        if position == POS_UNKNOWN:
            return fallback
        return position

    def _cancel_requested(self, goal_handle):
        if self._cancel_event.is_set():
            return True
        try:
            return bool(goal_handle.is_cancel_requested)
        except Exception:
            return False

    def _take_axis_fault(self):
        with self._lock:
            reason = self._axis_fault
            stamp = self._axis_fault_time

        if not reason or stamp is None:
            return ""

        if time.monotonic() - stamp > self.status_timeout:
            return ""

        return reason

    def _sleep_control(self):
        time.sleep(self._control_period)

    # ------------------------------------------------------------------
    # 退出清理
    # ------------------------------------------------------------------
    def shutdown_cleanup(self):
        self._stop_axis_align()
        self._set_cliss_mode(self.cliss_mode_exit)
        self._set_block(False)


def main(args=None):
    rclpy.init(args=args)
    node = HoleBehavior()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown_cleanup()
        except Exception:
            pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
