import math
import time
from pathlib import Path

import rclpy
import py_trees
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from rm_application.behavior_tree.ros_interface import RosInterface
from rm_application.behavior_tree.blackboard import Blackboard
from rm_application.behavior_tree.chase_diagnostics import ChaseDiagnostics
from rm_application.behavior_tree.xml_loader import load_behavior_tree

class BehaviorTreeNode(Node):
    def __init__(self):
        super().__init__("behavior_tree_node")

        # 创建整棵行为树共用的唯一黑板
        self.blackboard = Blackboard(tactical_mode_since=time.monotonic())

        # 创建行为树与 ROS 系统之间的统一通信接口
        self.ros_interface = RosInterface(self,self.blackboard,)

        # 声明参数；启动时加载的 YAML 会覆盖默认值
        self.declare_parameter("control_zone_enabled", False)
        self.declare_parameter("control_zone_x_min", 0.0)
        self.declare_parameter("control_zone_x_max", 0.0)
        self.declare_parameter("control_zone_y_min", 0.0)
        self.declare_parameter("control_zone_y_max", 0.0)

        # 声明最大追击区域参数；YAML 中的配置会覆盖这些默认值
        self.declare_parameter("chase_boundary_enabled", False)
        self.declare_parameter("chase_boundary_x_min", 0.0)
        self.declare_parameter("chase_boundary_x_max", 0.0)
        self.declare_parameter("chase_boundary_y_min", 0.0)
        self.declare_parameter("chase_boundary_y_max", 0.0)
        # 视觉过期时间与追击节点共用，任务宽限单独配置
        self.declare_parameter("vision_timeout", 0.5)
        self.declare_parameter("target_lost_grace_time", 0.5)
        # 追击恢复耗尽后，多久允许再次选择追击，单位：秒
        self.declare_parameter("chase_failure_cooldown_seconds", 3.0)
        
        self.declare_parameter("hp_limit", 150)
        self.declare_parameter("hp_up", 400)

        # 独立控制巡逻，不改变追击、回点和回血条件
        self.declare_parameter("patrol_enabled", True)

        # 战术选择来源和模式切换防抖参数
        self.declare_parameter("tactical_mode_source", "manual")
        self.declare_parameter("tactical_confirm_seconds", 2.0)
        self.declare_parameter("tactical_min_hold_seconds", 0.0)

        # 保存参数，供后续控制区判断使用
        self.control_zone_enabled = self.get_parameter(
            "control_zone_enabled"
        ).value
        self.control_zone_x_min = self.get_parameter(
            "control_zone_x_min"
        ).value
        self.control_zone_x_max = self.get_parameter(
            "control_zone_x_max"
        ).value
        self.control_zone_y_min = self.get_parameter(
            "control_zone_y_min"
        ).value
        self.control_zone_y_max = self.get_parameter(
            "control_zone_y_max"
        ).value

        # 保存最大追击区域参数，供追击边界判断使用
        self.chase_boundary_enabled = self.get_parameter(
            "chase_boundary_enabled"
        ).value
        self.chase_boundary_x_min = self.get_parameter(
            "chase_boundary_x_min"
        ).value
        self.chase_boundary_x_max = self.get_parameter(
            "chase_boundary_x_max"
        ).value
        self.chase_boundary_y_min = self.get_parameter(
            "chase_boundary_y_min"
        ).value
        self.chase_boundary_y_max = self.get_parameter(
            "chase_boundary_y_max"
        ).value

        self.vision_timeout = float(
            self.get_parameter("vision_timeout").value
        )
        self.target_lost_grace_time = float(
            self.get_parameter("target_lost_grace_time").value
        )

        if not math.isfinite(self.vision_timeout) or self.vision_timeout <= 0.0:
            raise ValueError("视觉超时必须为有限正数")
        if (
            not math.isfinite(self.target_lost_grace_time)
            or self.target_lost_grace_time < 0.0
        ):
            raise ValueError("目标丢失宽限必须为有限非负数")

        # 读取回血阈值，供节点注册和行为判断使用
        self.hp_limit = self.get_parameter("hp_limit").value
        self.hp_up = self.get_parameter("hp_up").value

        self.patrol_min_goal_distance = (
            self.ros_interface.patrol_min_goal_distance
        )

        # 读取战术模式来源
        self.tactical_mode_source = str(
            self.get_parameter("tactical_mode_source").value
        ).strip().lower()

        # 只允许手动选择或自动评分两种来源
        if self.tactical_mode_source not in ("manual", "auto"):
            raise ValueError(
                "tactical_mode_source 只能填写 manual 或 auto"
            )

        # 读取候选确认时间和当前模式最短保持时间
        self.tactical_confirm_seconds = float(
            self.get_parameter("tactical_confirm_seconds").value
        )
        self.tactical_min_hold_seconds = float(
            self.get_parameter("tactical_min_hold_seconds").value
        )

        # 时间配置不能为负数
        if (
            self.tactical_confirm_seconds < 0.0
            or self.tactical_min_hold_seconds < 0.0
        ):
            raise ValueError("战术确认时间和最短保持时间不能为负数")

        # 统一声明和读取评分配置，后续调整比例只修改 YAML
        score_defaults = {
            "factors": [
                "self_hp", "heavy_hp", "infantry_hp",
                "remain_bullet", "damage_safety",
            ],
            "weights": [0.6, 0.0, 0.3, 0.0, 0.1],
            "maxima": [400.0, 0.0, 350.0, 750.0, 1.0],
            "damage_window_seconds": 2.0,
            "damage_full_rate": 50.0,
            "damage_input_timeout": 1.0,
            "defense_enter": 0.35,
            "defense_exit": 0.45,
            "pressure_exit": 0.65,
            "pressure_enter": 0.75,
        }
        self.tactical_score_config = {}
        for key, default in score_defaults.items():
            parameter_name = f"tactical_score_{key}"
            self.declare_parameter(parameter_name, default)
            self.tactical_score_config[key] = self.get_parameter(
                parameter_name
            ).value


        # 提供占点恢复参数，供节点注册表使用
        self.occupy_recovery_min_goal_distance = (
            self.ros_interface.occupy_recovery_min_goal_distance
        )
        self.occupy_recovery_sample_attempts = (
            self.ros_interface.occupy_recovery_sample_attempts
        )
        self.occupy_recovery_max_retries = (
            self.ros_interface.occupy_recovery_max_retries
        )
        self.occupy_recovery_wait_seconds = (
            self.ros_interface.occupy_recovery_wait_seconds
        )

        # 提供巡逻恢复参数，供节点注册表使用
        self.patrol_recovery_min_goal_distance = (
            self.ros_interface.patrol_recovery_min_goal_distance
        )
        self.patrol_recovery_sample_attempts = (
            self.ros_interface.patrol_recovery_sample_attempts
        )
        self.patrol_recovery_max_retries = (
            self.ros_interface.patrol_recovery_max_retries
        )
        self.patrol_recovery_wait_seconds = (
            self.ros_interface.patrol_recovery_wait_seconds
        )

        # 提供回血恢复参数，供节点注册表使用
        self.resupply_recovery_min_goal_distance = (
            self.ros_interface.resupply_recovery_min_goal_distance
        )
        self.resupply_recovery_sample_attempts = (
            self.ros_interface.resupply_recovery_sample_attempts
        )
        self.resupply_recovery_max_retries = (
            self.ros_interface.resupply_recovery_max_retries
        )
        self.resupply_recovery_wait_seconds = (
            self.ros_interface.resupply_recovery_wait_seconds
        )

        # 提供追击恢复参数，供节点注册表使用
        self.chase_recovery_max_retries = (
            self.ros_interface.chase_recovery_max_retries
        )
        self.chase_recovery_wait_seconds = (
            self.ros_interface.chase_recovery_wait_seconds
        )
        # 从 ROS 包安装目录加载主树，子树由 XML 内部引用
        tree_path = (
            Path(get_package_share_directory("rm_application"))
            / "tree"
            / "main_tree.xml"
        )
        self.behavior_tree = load_behavior_tree(self, tree_path)
        self.chase_diagnostics = ChaseDiagnostics(self)
        self.last_chase_diagnostic_error_at = float("-inf")

        # 每 0.1 秒运行一次行为树，即 10 Hz
        self.behavior_tree_timer = self.create_timer(
            0.1,
            self.tick_behavior_tree,
        )

    def tick_behavior_tree(self):
        # 执行完整一轮 tick，重新检查优先级和当前条件
        self.behavior_tree.tick_once()
        # 诊断只读本轮状态，打印异常不能中断行为树控制。
        try:
            self.chase_diagnostics.log_if_needed()
        except Exception as error:
            now = time.monotonic()
            if now - self.last_chase_diagnostic_error_at >= 1.0:
                self.get_logger().warn(f"未追击原因打印失败: {error}")
                self.last_chase_diagnostic_error_at = now
    
    def set_navigation_task(self, task):
        # 任务选择树把当前导航任务写入共享黑板
        self.blackboard.navigation_task = task

    def get_navigation_task(self):
        # 导航执行树从共享黑板读取当前导航任务
        return self.blackboard.navigation_task

    def is_chase_ready(self):
        # 冷却结束后，还需要由追击条件节点检查敌人和边界
        return time.monotonic() >= self.blackboard.chase_retry_after

    def is_patrol_enabled(self):
        # 每次读取当前参数，运行中关闭也能停止正在执行的巡逻
        return self.get_parameter("patrol_enabled").value

    def report_chase_exhausted(self):
        # 追击恢复耗尽时，暂时关闭追击资格
        cooldown_seconds = float(
            self.get_parameter(
                "chase_failure_cooldown_seconds"
            ).value
        )

        self.blackboard.chase_retry_after = (
            time.monotonic() + cooldown_seconds
        )

        self.get_logger().warn(
            "追击恢复耗尽，暂时禁止选择追击"
        )    
    
    def set_tactical_mode(self, tactical_mode):
        # 模式确实改变时才更新保持时间，重复设置不重新计时
        if tactical_mode != self.blackboard.tactical_mode:
            self.blackboard.tactical_mode = tactical_mode
            self.blackboard.tactical_mode_since = time.monotonic()

        # 手动选择或自动应用后，待应用候选均已失效
        self.blackboard.pending_tactical_mode = None

    def get_tactical_mode(self):
        return self.blackboard.tactical_mode

    def get_tactical_mode_since(self):
        return self.blackboard.tactical_mode_since

    def get_tactical_candidate(self):
        return self.blackboard.pending_tactical_mode

    def set_tactical_candidate(self, candidate):
        # 条件节点只发布待应用结果，不修改正式模式
        self.blackboard.pending_tactical_mode = candidate

    def get_tactical_inputs(self):
        # 提供本轮评分的数据和真实收到的血量历史
        return {
            "self_hp": self.blackboard.self_hp,
            "heavy_hp": self.blackboard.heavy_hp,
            "infantry_hp": self.blackboard.infantry_hp,
            "remain_bullet": self.blackboard.remain_bullet,
            "hp_samples": self.ros_interface.get_hp_samples(),
        }


    def set_patrol_region(self, patrol_region):
        # 战术选择树把巡逻区域写入共享黑板
        self.blackboard.patrol_region = patrol_region

    def get_patrol_region(self):
        # 巡逻行为从共享黑板读取当前巡逻区域
        return self.blackboard.patrol_region

    def start_occupy_tunnel_plan(self):
        # 使用原来的中心点作为最终目标，只请求过洞路径
        return self.ros_interface.start_tunnel_plan(
            self.ros_interface.center_position
        )

    def start_resupply_tunnel_plan(self):
        # 使用原来的补给点作为最终目标，只请求过洞路径
        return self.ros_interface.start_tunnel_plan(
            self.ros_interface.home_position
        )

    def get_tunnel_plan_result(self):
        # 从统一通信接口读取过洞路径的规划状态
        return self.ros_interface.get_tunnel_plan_result()

    def get_tunnel_entry_side(self):
        # 从统一通信接口读取规划确定的入口侧
        return self.ros_interface.get_tunnel_entry_side()

    def set_hole_entry_side(self, entry_side):
        # 把本次规划确定的入口侧写入共享黑板
        self.blackboard.hole_entry_side = entry_side

    def get_hole_entry_side(self):
        # 后续洞前导航从共享黑板读取入口侧
        return self.blackboard.hole_entry_side

    def start_hole_entry(self, entry_side):
        # 把前往指定侧交接点的请求交给统一通信接口
        return self.ros_interface.start_hole_entry(entry_side)

    def get_hole_entry_result(self):
        # 从统一通信接口读取洞前导航结果
        return self.ros_interface.get_hole_entry_result()

    def stop_hole_entry(self):
        # 把停止洞前导航的请求交给统一通信接口
        self.ros_interface.stop_hole_entry()

    def prepare_hole_pass(self):
        # 每次准备过洞时，重新等待姿态树发送关闭命令
        self.blackboard.hole_spin_stop_sent = False
        self.blackboard.hole_in_progress = True

    def is_hole_in_progress(self):
        # 供姿态树判断是否需要保持过洞姿态
        return self.blackboard.hole_in_progress

    def is_hole_spin_stop_sent(self):
        # 供过洞动作查询姿态交接是否完成
        return (
            self.blackboard.hole_in_progress
            and self.blackboard.hole_spin_stop_sent
        )

    def stop_spin_for_hole(self):
        # 由姿态树发送关闭命令，再记录本次交接完成
        self.stop_spin()
        self.blackboard.hole_spin_stop_sent = True

    def finish_hole_pass(self):
        # 正常过洞成功后，允许姿态树恢复正常控制
        self.blackboard.hole_in_progress = False
        self.blackboard.hole_spin_stop_sent = False

    def start_hole_pass(self):
        # 把开始完整过洞的请求交给统一通信接口
        return self.ros_interface.start_hole_pass()

    def get_hole_result(self):
        # 从统一通信接口读取当前过洞状态
        return self.ros_interface.get_hole_result()

    def start_occupy(self, target_position=None):
        # 把默认目标或选好的备用点交给统一通信接口
        return self.ros_interface.start_occupy(target_position)

    def start_resupply(self, target_position=None):
        # 把默认目标或选好的备用点交给统一通信接口
        return self.ros_interface.start_resupply(target_position)

    def get_occupy_result(self):
        # 从统一通信接口读取占点导航结果
        return self.ros_interface.get_occupy_result()

    def get_resupply_result(self):
        # 从统一通信接口读取回补给导航结果
        return self.ros_interface.get_resupply_result()


    def stop_occupy(self):
        # 把停止占点导航的请求交给统一通信接口
        self.ros_interface.stop_occupy()

    def stop_resupply(self):
        # 把停止回补给导航的请求交给统一通信接口
        self.ros_interface.stop_resupply()

    def get_patrol_area(self, patrol_region):
        return self.ros_interface.get_patrol_area(
            patrol_region
        )

    def get_resupply_area(self):
        # 读取 YAML 配置的补给区矩形范围
        return self.ros_interface.get_resupply_area()

    def start_patrol(self, target_position):
        # 只转发选好的坐标
        return self.ros_interface.start_patrol(
            target_position
        )

    def get_patrol_result(self):
        # 从统一通信接口读取当前巡逻目标的导航结果
        return self.ros_interface.get_patrol_result()

    def stop_patrol(self):
        # 把停止巡逻导航的请求交给统一通信接口
        self.ros_interface.stop_patrol()

    def get_last_navigation_target(self, owner):
        # 读取指定行为最近尝试的目标，供恢复选点避开失败点
        return self.ros_interface.get_last_navigation_target(
            owner
        )

    def is_navigation_stopped(self):
        # 普通 Nav2 导航必须已经结束并释放
        if not self.ros_interface.is_navigation_stopped():
            return False

        # 追击服务也必须已结束，才能启动新的平移任务
        return self.ros_interface.is_chase_stopped()

    def start_spin(self):
        # 把开启小陀螺的请求交给统一通信接口
        return self.ros_interface.start_spin()

    def stop_spin(self):
        # 把关闭小陀螺的请求交给统一通信接口
        self.ros_interface.stop_spin()
    
    def start_chase(self):
        # 把开始追击的请求交给统一通信接口
        return self.ros_interface.start_chase()

    def get_chase_result(self):
        # 从统一通信接口读取追击执行结果
        return self.ros_interface.get_chase_result()

    def stop_chase(self):
        # 把停止追击的请求交给统一通信接口
        self.ros_interface.stop_chase()

    def get_match_progress(self):
        # 裁判数据由通信接口写入黑板
        # 这里读取最新比赛阶段，供行为树判断比赛是否正在进行
        return self.blackboard.match_progress

    def get_hp(self):
        # 裁判数据由通信接口写入黑板
        # 这里读取最新哨兵血量，供行为树判断是否需要回补给
        return self.blackboard.self_hp
    
    def is_enemy_within_lost_grace(self):
        # 由通信接口判断目标是否仍在短暂丢失宽限时间内
        return self.ros_interface.is_enemy_within_lost_grace(
            self.target_lost_grace_time
        )

    def is_enemy_tracked(self):
        # 启动追击检查视觉时效，不使用任务丢失宽限
        return self.ros_interface.is_enemy_tracked(
            self.vision_timeout
        )
    
    def get_robot_position(self):
        # 从统一通信接口读取哨兵的地图位置
        return self.ros_interface.get_robot_position()

    def get_control_zone(self):
        # 提供控制区配置，边界判断由条件逻辑完成
        return {
            "enabled": self.control_zone_enabled,
            "x_min": self.control_zone_x_min,
            "x_max": self.control_zone_x_max,
            "y_min": self.control_zone_y_min,
            "y_max": self.control_zone_y_max,
        }
    def get_chase_boundary(self):
        # 提供最大追击区域配置，供追击边界判断使用
        return {
            "enabled": self.chase_boundary_enabled,
            "x_min": self.chase_boundary_x_min,
            "x_max": self.chase_boundary_x_max,
            "y_min": self.chase_boundary_y_min,
            "y_max": self.chase_boundary_y_max,
        }
    
def main(args=None):
    rclpy.init(args=args)

    node = BehaviorTreeNode()

    try:
        # 等待 Nav2 启动完成后再运行行为树
        node.ros_interface.wait_until_navigation_active()
        node.get_logger().info(
            "Nav2 已就绪，行为树开始运行"
        )

        # 处理订阅、Action 回调和行为树定时器
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info("行为树节点正在关闭")

    finally:
        # 打断整棵树，触发活动节点的取消与停止逻辑
        node.behavior_tree.stop(py_trees.common.Status.INVALID)

        # 销毁 BehaviorTreeNode 内部使用的 Nav2 节点
        node.ros_interface.destroy()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
