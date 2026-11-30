import time
from uuid import uuid4
from action_msgs.msg import GoalStatus
from collections import deque
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)
from rm_interfaces.msg import (
    Decision,
    EnemyCenter,
    TacticalModeCommand,
)
from std_msgs.msg import Int32
from rclpy.action import ActionClient
from rm_interfaces.action import Chase, HolePass
from rm_application.behavior_tree.nav_zone import (
    NavigationResult,
    PatrolRegion,
    TacticalMode,
)
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException

class RosInterface:
    """行为树与 ROS 系统之间的统一通信接口。"""

    def __init__(self, node, blackboard):
        self.node = node
        self.blackboard = blackboard
        # 保存最近收到的血量样本：接收时间、哨兵血量、比赛阶段
        # 只记录数据，掉血速率由评分条件计算
        self.hp_samples = deque(maxlen=256)

        # 声明占点和补给点的 map 坐标
        # 启动时加载的 YAML 会覆盖默认值
        self.node.declare_parameter(
            "center",
            [4.86, -2.39],
        )
        self.node.declare_parameter(
            "home",
            [-0.233, 0.833],
        )

        # 声明三个巡逻子区域和最小巡逻距离
        self.node.declare_parameter(
            "patrol_home_area",
            [0.0, 0.0, 0.0, 0.0],
        )
        self.node.declare_parameter(
            "patrol_center_area",
            [0.0, 0.0, 0.0, 0.0],
        )
        self.node.declare_parameter(
            "patrol_enemy_area",
            [0.0, 0.0, 0.0, 0.0],
        )
        self.node.declare_parameter(
            "patrol_min_goal_distance",
            0.5,
        )

        # 声明补给区有效范围，YAML 会覆盖这些默认值
        self.node.declare_parameter("resupply_x_min", 0.0)
        self.node.declare_parameter("resupply_x_max", 0.0)
        self.node.declare_parameter("resupply_y_min", 0.0)
        self.node.declare_parameter("resupply_y_max", 0.0)

        # 声明占点恢复参数
        self.node.declare_parameter("occupy_recovery_min_goal_distance", 0.5)
        self.node.declare_parameter("occupy_recovery_sample_attempts", 20)
        self.node.declare_parameter("occupy_recovery_max_retries", 3)
        self.node.declare_parameter("occupy_recovery_wait_seconds", 0.5)

        # 声明巡逻恢复参数
        self.node.declare_parameter("patrol_recovery_min_goal_distance", 0.5)
        self.node.declare_parameter("patrol_recovery_sample_attempts", 20)
        self.node.declare_parameter("patrol_recovery_max_retries", 2)
        self.node.declare_parameter("patrol_recovery_wait_seconds", 0.5)

        # 声明回血恢复参数
        self.node.declare_parameter("resupply_recovery_min_goal_distance", 0.2)
        self.node.declare_parameter("resupply_recovery_sample_attempts", 20)
        self.node.declare_parameter("resupply_recovery_max_retries", 2)
        self.node.declare_parameter("resupply_recovery_wait_seconds", 0.5)

        # 声明追击恢复参数
        self.node.declare_parameter("chase_recovery_max_retries", 1)
        self.node.declare_parameter("chase_recovery_wait_seconds", 0.5)

        # 保存占点和补给点坐标
        self.center_position = self.node.get_parameter(
            "center"
        ).value
        self.home_position = self.node.get_parameter(
            "home"
        ).value

        # 保存三个巡逻子区域和最小巡逻距离
        self.patrol_home_area = self.node.get_parameter(
            "patrol_home_area"
        ).value
        self.patrol_center_area = self.node.get_parameter(
            "patrol_center_area"
        ).value
        self.patrol_enemy_area = self.node.get_parameter(
            "patrol_enemy_area"
        ).value
        self.patrol_min_goal_distance = self.node.get_parameter(
            "patrol_min_goal_distance"
        ).value

        # 读取补给区有效范围
        self.resupply_x_min = self.node.get_parameter(
            "resupply_x_min"
        ).value
        self.resupply_x_max = self.node.get_parameter(
            "resupply_x_max"
        ).value
        self.resupply_y_min = self.node.get_parameter(
            "resupply_y_min"
        ).value
        self.resupply_y_max = self.node.get_parameter(
            "resupply_y_max"
        ).value

        # 读取占点恢复参数
        self.occupy_recovery_min_goal_distance = self.node.get_parameter(
            "occupy_recovery_min_goal_distance"
        ).value
        self.occupy_recovery_sample_attempts = self.node.get_parameter(
            "occupy_recovery_sample_attempts"
        ).value
        self.occupy_recovery_max_retries = self.node.get_parameter(
            "occupy_recovery_max_retries"
        ).value
        self.occupy_recovery_wait_seconds = self.node.get_parameter(
            "occupy_recovery_wait_seconds"
        ).value

        # 读取巡逻恢复参数
        self.patrol_recovery_min_goal_distance = self.node.get_parameter(
            "patrol_recovery_min_goal_distance"
        ).value
        self.patrol_recovery_sample_attempts = self.node.get_parameter(
            "patrol_recovery_sample_attempts"
        ).value
        self.patrol_recovery_max_retries = self.node.get_parameter(
            "patrol_recovery_max_retries"
        ).value
        self.patrol_recovery_wait_seconds = self.node.get_parameter(
            "patrol_recovery_wait_seconds"
        ).value

        # 读取回血恢复参数
        self.resupply_recovery_min_goal_distance = self.node.get_parameter(
            "resupply_recovery_min_goal_distance"
        ).value
        self.resupply_recovery_sample_attempts = self.node.get_parameter(
            "resupply_recovery_sample_attempts"
        ).value
        self.resupply_recovery_max_retries = self.node.get_parameter(
            "resupply_recovery_max_retries"
        ).value
        self.resupply_recovery_wait_seconds = self.node.get_parameter(
            "resupply_recovery_wait_seconds"
        ).value

        # 读取追击恢复参数
        self.chase_recovery_max_retries = self.node.get_parameter(
            "chase_recovery_max_retries"
        ).value
        self.chase_recovery_wait_seconds = self.node.get_parameter(
            "chase_recovery_wait_seconds"
        ).value

        # 建立巡逻区域名称与矩形边界的对应关系
        self.patrol_areas = {
            PatrolRegion.HOME: self.patrol_home_area,
            PatrolRegion.CENTER: self.patrol_center_area,
            PatrolRegion.ENEMY: self.patrol_enemy_area,
        }

        # 占点和回补给共用的 Nav2 导航接口
        self.navigator = BasicNavigator(
            node_name="behavior_tree_navigator"
        )

        # 记录当前 Nav2 导航属于哪个行为
        self.navigation_owner = None
        # 已请求取消，但尚未确认旧导航结束
        self.navigation_cancel_pending = False

        # 保存各行为最近尝试的导航目标
        # 导航失败后，恢复选点需要避开这个位置
        self.last_navigation_targets = {
            "occupy": None,
            "resupply": None,
            "patrol": None,
        }

        # 接收裁判系统和下位机提供的决策数据
        self.decision_subscription = self.node.create_subscription(
            Decision,
            "/nav/decision",
            self.decision_callback,
            10,
        )

        # 接收 RQT 发布的手动战术模式选择
        self.tactical_mode_subscription = (
            self.node.create_subscription(
                TacticalModeCommand,
                "/behavior_tree/tactical_mode",
                self.tactical_mode_callback,
                10,
            )
        )

        # 发布小陀螺模式，由 serial_node 转发给下位机
        self.gimbal_mode_publisher = self.node.create_publisher(
            Int32,
            "/gimbal_mode",
            1,
        )
        # 调用现有追击功能提供的 /tracker/chase Action
        self.chase_action_client = ActionClient(
            self.node,
            Chase,
            "/tracker/chase",
        )

        # 调用现有过洞功能提供的 /hole/pass Action
        self.hole_action_client = ActionClient(
            self.node,
            HolePass,
            "/hole/pass",
        )

        # 保存本次过洞请求的编号和句柄
        self.hole_task_id = None
        self.hole_goal_pending = False
        self.hole_goal_handle = None

        # 保存过洞执行状态、进度反馈和最终结果
        self.hole_state = NavigationResult.IDLE
        self.hole_feedback = None
        self.hole_result = None
        self.hole_failure_reason = ""

        # 保存追击请求句柄和最终结果
        self.chase_goal_handle = None
        self.chase_result = None

        # 请求已经发出，但服务端还没有返回 GoalHandle
        self.chase_goal_pending = False

        # 在 GoalHandle 返回前是否已经要求停止追击
        self.chase_cancel_pending = False
    
        # 尚未收到敌人数据
        self.latest_enemy = None

        # 最后一次有效跟踪到敌人的时间
        self.last_enemy_tracked_time = None

        # 缓存 TF 数据，用于查询哨兵的地图位置
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self.node,
        )

        # 与自瞄发布端使用兼容的通信配置
        enemy_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )

        # 订阅自瞄提供的敌人坐标和跟踪状态
        self.enemy_subscription = self.node.create_subscription(
            EnemyCenter,
            "/tracker/enemy_datas",
            self.enemy_callback,
            enemy_qos,
        )

    def decision_callback(self, msg):
        # 记录真实收到的样本，不把黑板默认血量当成历史数据
        self.hp_samples.append((
            time.monotonic(),
            msg.self_sentry_hp,
            msg.match_progress,
        ))

        # 保存比赛阶段和哨兵血量
        self.blackboard.match_progress = msg.match_progress
        self.blackboard.self_hp = msg.self_sentry_hp

        # 接收统一命名后的重装血量
        self.blackboard.heavy_hp = msg.self_heavy_hp
        self.blackboard.infantry_hp = msg.self_infantry_hp
        self.blackboard.remain_bullet = msg.remain_bullet

    def get_hp_samples(self):
        # 返回快照，评分过程不直接修改通信层的缓存
        return tuple(self.hp_samples)
        
    def tactical_mode_callback(self, msg):
        # 自动模式由评分节点更新战术，忽略手动选择消息
        if self.node.tactical_mode_source != "manual":
            return

        # 收集消息中被勾选的战术模式
        selected_modes = []

        if msg.defense:
            selected_modes.append(TacticalMode.DEFENSE)

        if msg.neutral:
            selected_modes.append(TacticalMode.NEUTRAL)

        if msg.pressure:
            selected_modes.append(TacticalMode.PRESSURE)

        # 必须且只能勾选一个模式
        if len(selected_modes) != 1:
            self.node.get_logger().warning(
                "战术模式消息无效：必须且只能勾选一个模式"
            )
            return

        selected_mode = selected_modes[0]

        # 重复收到当前模式时不重复处理
        if selected_mode == self.blackboard.tactical_mode:
            return

        # 使用统一接口修改共享黑板
        self.node.set_tactical_mode(selected_mode)

        self.node.get_logger().info(
            f"战术模式切换为：{selected_mode.value}"
        )


    def enemy_callback(self, msg):
        # 保存最新收到的敌人数据
        self.latest_enemy = msg

        # 只在有效跟踪敌人时更新时间
        if msg.tracked:
            self.last_enemy_tracked_time = (
                self.node.get_clock().now()
            )
            
    def is_enemy_within_lost_grace(self, grace_time):
        # 从最近一次有效跟踪计时，决定是否继续保留追击任务
        if self.last_enemy_tracked_time is None:
            return False

        elapsed = (
            self.node.get_clock().now()
            - self.last_enemy_tracked_time
        ).nanoseconds / 1e9

        return 0.0 <= elapsed <= float(grace_time)

    def is_enemy_tracked(self, vision_timeout):
        # 明确丢失时立即无效；消息断流时由共用超时判断
        if (
            self.latest_enemy is None
            or not self.latest_enemy.tracked
            or self.last_enemy_tracked_time is None
        ):
            return False

        elapsed = (
            self.node.get_clock().now()
            - self.last_enemy_tracked_time
        ).nanoseconds / 1e9

        return 0.0 <= elapsed <= float(vision_timeout)

    def get_patrol_area(self, patrol_region):
        # 返回当前巡逻子区域的矩形范围
        return self.patrol_areas.get(patrol_region)

    def get_resupply_area(self):
        # 返回回血备用点允许使用的矩形范围
        return [
            self.resupply_x_min, self.resupply_x_max,
            self.resupply_y_min, self.resupply_y_max,
        ]

    def get_robot_position(self):
        # 获取底盘在地图中的位置
        try:
            transform = self.tf_buffer.lookup_transform(
                "map",
                "base_footprint",
                Time(),
            )
        except TransformException:
            # 尚未获得有效定位
            return None

        position = transform.transform.translation
        return position.x, position.y

    def create_navigation_pose(self, position):
        # 创建 map 坐标系下的导航目标
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.node.get_clock().now().to_msg()

        pose.pose.position.x = float(position[0])
        pose.pose.position.y = float(position[1])
        pose.pose.position.z = 0.0

        # 暂时不要求底盘到达后朝向特定方向
        pose.pose.orientation.w = 1.0

        return pose

    def start_occupy(self, target_position=None):
        # 未提供备用点时，使用原来的默认占点目标
        if target_position is None:
            target_position = self.center_position

        # 保存本次实际尝试的目标，恢复时避开这个位置
        target_position = tuple(target_position)
        self.last_navigation_targets["occupy"] = target_position

        # 把占点坐标包装成 Nav2 目标消息
        target_pose = self.create_navigation_pose(
            target_position
        )

        # 向 Nav2 发送占点目标
        # 即使目标被拒绝，也保留刚刚尝试的坐标
        if not self.navigator.goToPose(target_pose):
            return False

        # 当前导航任务属于占点
        self.navigation_owner = "occupy"
        return True

    def start_resupply(self, target_position=None):
        # 未提供备用点时，使用原来的默认补给目标
        if target_position is None:
            target_position = self.home_position

        # 保存本次实际尝试的目标，恢复时避开这个位置
        target_position = tuple(target_position)
        self.last_navigation_targets["resupply"] = target_position

        # 把补给坐标包装成 Nav2 目标消息
        target_pose = self.create_navigation_pose(
            target_position
        )

        # 向 Nav2 发送补给目标
        # 即使目标被拒绝，也保留刚刚尝试的坐标
        if not self.navigator.goToPose(target_pose):
            return False

        # 当前导航任务属于回补给
        self.navigation_owner = "resupply"
        return True

    def start_patrol(self, target_position):
        # 接收巡逻行为已经选好的坐标
        if target_position is None:
            return False

        # 保存本次尝试的巡逻目标
        target_position = tuple(target_position)
        self.last_navigation_targets["patrol"] = target_position

        # 把巡逻坐标包装成 Nav2 目标消息
        target_pose = self.create_navigation_pose(
            target_position
        )

        # 向 Nav2 发送巡逻目标
        if not self.navigator.goToPose(target_pose):
            return False

        # 当前导航任务属于巡逻
        self.navigation_owner = "patrol"
        return True
    
    def get_last_navigation_target(self, owner):
        # 返回指定行为最近尝试的目标坐标
        # 尚未尝试过时返回 None
        return self.last_navigation_targets.get(owner)

    def get_navigation_result(self, owner):
        # 当前没有属于该行为的导航目标
        if self.navigation_owner != owner:
            return NavigationResult.IDLE

        # Nav2 仍在执行当前目标
        if not self.navigator.isTaskComplete():
            return NavigationResult.RUNNING

        result = self.navigator.getResult()
        self.navigation_owner = None
        self.navigation_cancel_pending = False

        if result == TaskResult.SUCCEEDED:
            return NavigationResult.SUCCEEDED

        if result == TaskResult.CANCELED:
            return NavigationResult.CANCELED

        return NavigationResult.FAILED

    def get_occupy_result(self):
        # 查询当前占点目标的导航结果
        return self.get_navigation_result("occupy")

    def get_resupply_result(self):
        # 查询当前回补给目标的导航结果
        return self.get_navigation_result("resupply")


    def get_patrol_result(self):
        # 查询当前巡逻目标的导航结果
        return self.get_navigation_result("patrol")

    def stop_navigation(self, owner):
        # 只允许当前导航所属的行为取消它
        if self.navigation_owner != owner:
            return

        # 同一次取消只请求一次，后续通过查询确认是否结束
        if self.navigation_cancel_pending:
            return

        self.navigation_cancel_pending = True
        self.navigator.cancelTask()

        # 此时只请求了取消，保留 owner，直到确认旧任务结束

    def is_navigation_stopped(self):
        # 没有尚未释放的普通导航任务
        if self.navigation_owner is None:
            return True

        # 当前导航没有被要求取消，仍由原行为负责读取结果
        if not self.navigation_cancel_pending:
            return False

        # 取消请求发出后，继续检查旧导航是否真正结束
        if not self.navigator.isTaskComplete():
            return False

        # 旧任务可能已取消，也可能恰好成功或失败
        # 这些终态都表示旧导航已经结束，可以释放归属
        self.navigator.getResult()
        self.navigation_owner = None
        self.navigation_cancel_pending = False
        return True
    def stop_occupy(self):
        # 只取消属于占点的导航
        self.stop_navigation("occupy")

    def stop_resupply(self):
        # 只取消属于回补给的导航
        self.stop_navigation("resupply")
    
    def stop_patrol(self):
        # 只取消属于巡逻的导航
        self.stop_navigation("patrol")
    
    def wait_until_navigation_active(self):
        # 等待 Nav2 完成启动
        self.navigator.waitUntilNav2Active()

    def destroy(self):
        # 销毁通信接口内部使用的 Nav2 节点
        self.navigator.destroy_node()

    def start_spin(self):
        # 1 表示开启小陀螺
        self.gimbal_mode_publisher.publish(
            Int32(data=1)
        )
        self.node.get_logger().info("已开启小陀螺")
        return True

    def stop_spin(self):
        # 0 表示关闭小陀螺
        self.gimbal_mode_publisher.publish(
            Int32(data=0)
        )
        self.node.get_logger().info("已关闭小陀螺")
    
    def start_hole_pass(self):
        # 上一次过洞请求尚未明确结束时，不重复发送
        if self.hole_goal_pending or self.hole_goal_handle is not None:
            return False

        # 为本次调用生成编号，并清空上一次的反馈和结果
        self.hole_task_id = f"hole-{uuid4().hex}"
        self.hole_feedback = None
        self.hole_result = None
        self.hole_failure_reason = ""

        # 过洞服务尚未启动时，不能开始过洞
        if not self.hole_action_client.server_is_ready():
            self._fail_hole("过洞 Action 服务尚未就绪")
            return False

        # 创建完整过洞请求，普通开始命令不关联其他任务
        goal = HolePass.Goal()
        goal.command = HolePass.Goal.CMD_START
        goal.task_id = self.hole_task_id
        goal.related_task_id = ""

        # 记录请求正在等待接受，后续由回调更新执行结果
        self.hole_state = NavigationResult.RUNNING
        self.hole_goal_pending = True

        # 异步发送请求，不阻塞行为树
        try:
            future = self.hole_action_client.send_goal_async(
                goal,
                feedback_callback=self.hole_feedback_callback,
            )
            future.add_done_callback(self.hole_goal_response_callback)
        except Exception as error:
            # 尚未取得明确答复，保留等待状态，防止重复发起过洞
            self._fail_hole(f"发送过洞请求异常：{error}")
            return False

        # 这里只表示请求已经发出，不表示过洞成功
        return True

    def hole_goal_response_callback(self, future):
        # 获取过洞服务对开始请求的答复
        try:
            handle = future.result()
        except Exception as error:
            self._fail_hole(f"读取过洞请求答复异常：{error}")
            return

        # 服务端已经答复，不再等待请求接受
        self.hole_goal_pending = False

        # 服务端拒绝请求时，保存失败结果
        if not handle.accepted:
            self._fail_hole("过洞请求被拒绝")
            return

        # 保存请求句柄，直到取得本次调用的最终结果
        self.hole_goal_handle = handle

        # 异步等待过洞结束
        try:
            future = handle.get_result_async()
            future.add_done_callback(self.hole_result_callback)
        except Exception as error:
            # 结果未知时保留句柄，不能认定控制权已经释放
            self._fail_hole(f"等待过洞结果异常：{error}")

    def hole_feedback_callback(self, message):
        # 只保存本次任务的运行进度，不据此判断最终成功
        feedback = message.feedback
        if feedback.task_id == self.hole_task_id:
            self.hole_feedback = feedback

    def hole_result_callback(self, future):
        # 获取过洞 Action 的最终结果
        try:
            response = future.result()
            result = response.result
        except Exception as error:
            self._fail_hole(f"读取过洞结果异常：{error}")
            return

        # 任务编号必须与本次请求一致
        if result.task_id != self.hole_task_id:
            self._fail_hole("过洞结果的任务编号不匹配")
            return

        # 保存完整结果，供后续读取失败原因、位置和交接条件
        self.hole_result = result
        self.hole_goal_handle = None

        # 确认正常穿洞成功，并且允许把控制权交回导航
        succeeded = (
            response.status == GoalStatus.STATUS_SUCCEEDED
            and result.status == HolePass.Result.STATUS_SUCCEEDED
            and result.crossing_completed
            and result.can_handover
        )
        if succeeded:
            self.hole_state = NavigationResult.SUCCEEDED
        else:
            self._fail_hole(
                result.failure_reason or "过洞未满足成功交接条件"
            )

    def _fail_hole(self, reason):
        # 保存失败状态和原因，不在通信层执行恢复动作
        self.hole_state = NavigationResult.FAILED
        self.hole_failure_reason = reason
        self.node.get_logger().error(reason)

    def get_hole_result(self):
        # 只查询当前过洞状态，不重复发送开始命令
        return self.hole_state

    def start_chase(self):
        # 追击服务尚未启动时，暂时不能开始追击
        if not self.chase_action_client.server_is_ready():
            self.node.get_logger().warn(
                "追击 Action 服务尚未就绪"
            )
            return False

        # 创建追击请求
        goal = Chase.Goal()

        # 0.0 表示由目标计算端使用配置的默认偏移距离
        goal.offset_distance = 0.0

        # 上一次追击请求还没有结束时，不重复发送
        if (
            self.chase_goal_pending
            or self.chase_goal_handle is not None
        ):
            self.node.get_logger().warn(
                "上一追击请求尚未结束"
            )
            return False

        # 清空上一次追击状态
        self.chase_result = None
        self.chase_cancel_pending = False

        # 从现在开始等待服务端返回 GoalHandle
        self.chase_goal_pending = True

        # 异步发送请求
        send_future = self.chase_action_client.send_goal_async(goal)
        send_future.add_done_callback(
            self.chase_goal_response_callback
        )

        # 表示请求已成功发出
        return True

    def chase_goal_response_callback(self, future):
        # 服务端已经答复，不再等待 GoalHandle
        self.chase_goal_pending = False

        # 获取追击服务对请求的答复
        try:
            goal_handle = future.result()
        except Exception as error:
            self.node.get_logger().error(
                f"发送追击请求失败: {error}"
            )
            self.chase_result = False
            self.chase_cancel_pending = False
            return

        # 服务端拒绝请求
        if not goal_handle.accepted:
            self.node.get_logger().warn(
                "追击请求被拒绝"
            )
            self.chase_result = False
            self.chase_cancel_pending = False
            return

        # 保存请求句柄，之后取消追击时使用
        self.chase_goal_handle = goal_handle
        self.node.get_logger().info(
            "追击请求已接受"
        )

        # 异步等待追击结束
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            self.chase_result_callback
        )

        # 等待 GoalHandle 时已经要求停止，现在立即取消
        if self.chase_cancel_pending:
            goal_handle.cancel_goal_async()
            self.node.get_logger().info(
                "追击请求刚被接受，立即请求取消"
            )
    
    def chase_result_callback(self, future):
        # 获取 Chase Action 的最终结果
        try:
            result = future.result().result
            self.chase_result = bool(result.success)
            self.node.get_logger().info(
                f"追击结束: {result.message}"
            )
        except Exception as error:
            self.node.get_logger().error(
                f"获取追击结果失败: {error}"
            )
            self.chase_result = False

            # 读取结果异常，无法确认追击已经结束
            # 保留句柄，不能继续释放控制权
            return

        # 本次追击已经结束，清理运行状态
        self.chase_goal_handle = None
        self.chase_cancel_pending = False

    def is_chase_stopped(self):
        # 请求还在等待接受，或已经接受但尚未返回最终结果
        # 都不能认为追击已经结束
        return (
            not self.chase_goal_pending
            and self.chase_goal_handle is None
        )

    def get_chase_result(self):
        # None 表示仍在追击，True/False 表示已经结束
        return self.chase_result

    def stop_chase(self):
        # 无论是否拿到 GoalHandle，都先记录取消要求
        self.chase_cancel_pending = True

        # GoalHandle 尚未返回，等回调收到后再取消
        if self.chase_goal_handle is None:
            if self.chase_goal_pending:
                self.node.get_logger().info(
                    "追击请求仍在等待接受，已记录取消要求"
                )
            return

        # 已经拿到 GoalHandle，立即请求取消
        self.chase_goal_handle.cancel_goal_async()
        self.node.get_logger().info(
            "已请求停止追击"
        )
