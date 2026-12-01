import random
import time
import py_trees
from py_trees.ports import BehaviourWithPorts
from rm_application.behavior_tree.nav_zone import (
    NavigationResult,
    TacticalMode,
)


# 把任务选择结果写入共享黑板
class SetNavigationTask(BehaviourWithPorts):
    # 通过 Python 回调写入任务，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(self, name, set_navigation_task, task, **kwargs):
        super().__init__(name=name, **kwargs)

        # 写入导航任务的方法和当前节点要设置的任务
        self.set_navigation_task = set_navigation_task
        self.task = task

    def update(self):
        self.set_navigation_task(self.task)
        return py_trees.common.Status.SUCCESS


# 把战术选择的巡逻区域写入共享黑板
class SetPatrolRegion(BehaviourWithPorts):
    # 通过 Python 回调写入巡逻区域，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        set_patrol_region,
        patrol_region,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 写入巡逻区域的方法和当前节点要设置的区域
        self.set_patrol_region = set_patrol_region
        self.patrol_region = patrol_region

    def update(self):
        self.set_patrol_region(self.patrol_region)
        return py_trees.common.Status.SUCCESS

# 应用条件节点已经确认的战术候选
class ApplyTacticalMode(BehaviourWithPorts):
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self, name, get_tactical_candidate, set_tactical_mode, **kwargs
    ):
        super().__init__(name=name, **kwargs)
        self.get_tactical_candidate = get_tactical_candidate
        self.set_tactical_mode = set_tactical_mode

    def update(self):
        candidate = self.get_tactical_candidate()
        if not isinstance(candidate, TacticalMode):
            return py_trees.common.Status.FAILURE

        # 统一写入模式、记录实际切换时间，并消费待应用候选
        self.set_tactical_mode(candidate)
        return py_trees.common.Status.SUCCESS

# 获取过洞路径，并保存本次任务的入口侧
class PrepareTunnelRoute(BehaviourWithPorts):
    # 通过 Python 回调请求规划，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        start_tunnel_plan,
        get_tunnel_plan_result,
        get_tunnel_entry_side,
        set_hole_entry_side,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 启动规划、查询结果和保存入口侧的方法
        self.start_tunnel_plan = start_tunnel_plan
        self.get_tunnel_plan_result = get_tunnel_plan_result
        self.get_tunnel_entry_side = get_tunnel_entry_side
        self.set_hole_entry_side = set_hole_entry_side

        # 本次是否已经发送规划请求
        self.started = False

        # 保存最终结果，避免每轮执行时重复规划
        self.finished_status = None

    def update(self):
        status = py_trees.common.Status

        # 本次动作结束后保留结果，新路线任务的复位后续统一管理
        if self.finished_status is not None:
            return self.finished_status

        # 第一次进入时，清理旧入口并发送一次规划请求
        if not self.started:
            self.set_hole_entry_side(None)

            if not self.start_tunnel_plan():
                self.finished_status = status.FAILURE
                return self.finished_status

            self.started = True

        # 规划尚未结束时，等待下一轮继续查询
        result = self.get_tunnel_plan_result()
        if result == NavigationResult.RUNNING:
            return status.RUNNING

        if result != NavigationResult.SUCCEEDED:
            self.finished_status = status.FAILURE
            return self.finished_status

        # 只有取得有效入口侧，才允许继续洞前导航
        entry_side = self.get_tunnel_entry_side()
        if entry_side not in ("A", "B"):
            self.finished_status = status.FAILURE
            return self.finished_status

        self.set_hole_entry_side(entry_side)
        self.finished_status = status.SUCCESS
        return self.finished_status


# 前往本次入洞侧的交接点
class GoToHoleEntry(BehaviourWithPorts):
    # 通过 Python 回调执行导航，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        start_hole_entry,
        get_hole_entry_result,
        stop_hole_entry,
        is_navigation_stopped,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 启动、查询和停止洞前导航的方法
        self.start_hole_entry = start_hole_entry
        self.get_hole_entry_result = get_hole_entry_result
        self.stop_hole_entry = stop_hole_entry

        # 确认旧导航和追击任务已经释放的方法
        self.is_navigation_stopped = is_navigation_stopped

        # 本次导航是否已经启动、是否已经到达
        self.started = False
        self.arrived = False

        # 保存最终结果，避免等待过洞时重复导航
        self.finished_status = None

    def update(self):
        status = py_trees.common.Status

        # 本次动作结束后直接返回已保存的结果
        if self.finished_status is not None:
            return self.finished_status

        # 第一次进入时，等待旧任务释放后发送交接点
        if not self.started:
            if not self.is_navigation_stopped():
                return status.RUNNING

            if not self.start_hole_entry():
                self.finished_status = status.FAILURE
                return self.finished_status

            self.started = True

        # 尚未到达时，继续查询当前导航
        if not self.arrived:
            result = self.get_hole_entry_result()

            if result == NavigationResult.RUNNING:
                return status.RUNNING

            # 只有成功到达，才能继续后面的过洞动作
            if result != NavigationResult.SUCCEEDED:
                self.finished_status = status.FAILURE
                return self.finished_status

            self.arrived = True

        # 确认导航已经结束，才允许向后交接
        if not self.is_navigation_stopped():
            return status.RUNNING

        self.finished_status = status.SUCCESS
        return self.finished_status

    def terminate(self, new_status):
        # 只取消尚未结束的洞前导航，不取消已经启动的过洞模块
        # 终态与 PassHole 一样保留，新路线任务的复位后续统一管理
        if new_status == py_trees.common.Status.INVALID:
            if (
                self.started
                and not self.arrived
                and self.finished_status is None
            ):
                self.stop_hole_entry()
                self.started = False


# 执行一次完整过洞，正常阶段由过洞模块内部推进
class PassHole(BehaviourWithPorts):
    # 通过 Python 回调执行过洞，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        prepare_hole_pass,
        is_hole_spin_stop_sent,
        start_hole_pass,
        get_hole_result,
        finish_hole_pass,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 准备姿态交接和查询关闭命令发送情况的方法
        self.prepare_hole_pass = prepare_hole_pass
        self.is_hole_spin_stop_sent = is_hole_spin_stop_sent

        # 启动过洞、查询结果和结束过洞流程的方法
        self.start_hole_pass = start_hole_pass
        self.get_hole_result = get_hole_result
        self.finish_hole_pass = finish_hole_pass

        # 本次是否已经请求姿态交接、是否已发起过洞
        self.prepared = False
        self.started = False

        # 保存本次动作的最终状态，避免重复启动
        self.finished_status = None

    def update(self):
        status = py_trees.common.Status

        # 本次调用结束后保留结果，不因重复执行再次过洞
        # 新路线任务的复位由后续路线执行逻辑统一管理
        if self.finished_status is not None:
            return self.finished_status

        # 第一次进入时，通知姿态树准备过洞
        if not self.prepared:
            self.prepare_hole_pass()
            self.prepared = True

        # 等姿态树发送关闭命令后，才能启动过洞模块
        if not self.started:
            if not self.is_hole_spin_stop_sent():
                return status.RUNNING

            if not self.start_hole_pass():
                self.finished_status = status.FAILURE
                return self.finished_status

            self.started = True

        # 过洞模块仍在执行时，保持运行状态
        result = self.get_hole_result()
        if result == NavigationResult.RUNNING:
            return status.RUNNING

        # 根据通信层确认的最终结果，保存动作状态
        if result == NavigationResult.SUCCEEDED:
            # 穿越完成并允许交接后，恢复正常姿态
            self.finish_hole_pass()
            self.finished_status = status.SUCCESS
        else:
            # 失败时保留过洞姿态，后续再接恢复流程
            self.finished_status = status.FAILURE

        return self.finished_status


# 前往并守住控制区
class OccupyZone(BehaviourWithPorts):
    # 通过 Python 回调执行导航，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        start_occupy,
        get_occupy_result,
        stop_occupy,
        on_created=None,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 启动、查询结果和停止占点导航的方法
        self.start_occupy = start_occupy
        self.get_occupy_result = get_occupy_result
        self.stop_occupy = stop_occupy

        # 占点行为是否已经启动
        self.running = False

        # 是否已经成功到达控制区目标
        self.arrived = False

        # 到达计数供恢复控制判断是否取得进展
        self.goal_reached_count = 0

        # 保存恢复步骤选好的备用点，只使用一次
        self.recovery_target = None

        # 注册表需要保存当前树实际创建的占点实例
        if on_created is not None:
            on_created(self)

    def save_recovery_target(self, target_position):
        # 这里只保存坐标，由原占点动作发送导航
        self.recovery_target = tuple(target_position)

    def update(self):
        # 尚未运行时，优先使用恢复步骤准备的备用点
        if not self.running:
            target_position = self.recovery_target
            self.recovery_target = None

            if target_position is None:
                started = self.start_occupy()
            else:
                started = self.start_occupy(target_position)

            if not started:
                return py_trees.common.Status.FAILURE

            self.running = True
            self.arrived = False

        # 已经到达后继续保持占点，不重复发送目标
        if self.arrived:
            return py_trees.common.Status.RUNNING

        result = self.get_occupy_result()

        if result == NavigationResult.RUNNING:
            return py_trees.common.Status.RUNNING

        if result == NavigationResult.SUCCEEDED:
            self.arrived = True
            self.goal_reached_count += 1
            return py_trees.common.Status.RUNNING

        self.running = False
        self.arrived = False

        # 只有真正失败才交给上层恢复
        if result == NavigationResult.FAILED:
            return py_trees.common.Status.FAILURE

        # IDLE 或 CANCELED 表示正常退出
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        # 被回血、追击或停止任务打断时取消占点导航
        if self.running:
            self.stop_occupy()

        self.running = False
        self.arrived = False

        # 退出占点动作后，不保留尚未使用的备用点
        self.recovery_target = None

# 在指定区域内持续巡逻
class PatrolZone(BehaviourWithPorts):
    # 通过 Python 回调执行巡逻，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        get_patrol_region,
        start_patrol,
        get_patrol_result,
        stop_patrol,
        get_patrol_area,
        get_robot_position,
        patrol_min_goal_distance=0.5,
        is_navigation_stopped=None,
        on_created=None,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 读取巡逻区域、启动导航、查询结果和取消导航的方法
        self.get_patrol_region = get_patrol_region
        self.start_patrol = start_patrol
        self.get_patrol_result = get_patrol_result
        self.stop_patrol = stop_patrol

        # 查询旧导航是否已经结束，换巡逻区域时使用
        self.is_navigation_stopped = is_navigation_stopped

        # 读取巡逻范围和哨兵当前位置的方法
        self.get_patrol_area = get_patrol_area
        self.get_robot_position = get_robot_position
        self.patrol_min_goal_distance = patrol_min_goal_distance

        # 是否正在前往一个巡逻目标
        self.running = False

        # 记录当前目标所属的巡逻区域
        self.active_region = None
        self.goal_reached_count = 0

        # 保存恢复节点选好的备用目标及其所属区域
        self.recovery_target = None
        self.recovery_region = None

        # 将实际创建的巡逻实例交给注册表，供备用点回调使用
        if on_created is not None:
            on_created(self)

    def sample_patrol_target(self, patrol_region):
        area = self.get_patrol_area(patrol_region)
        if area is None or len(area) != 4:
            return None

        x_min, x_max, y_min, y_max = map(float, area)

        # 未配置有效区域时，不生成目标
        if x_min >= x_max or y_min >= y_max:
            return None

        robot_position = self.get_robot_position()
        if robot_position is None:
            return None

        robot_x, robot_y = robot_position
        min_distance_squared = (
            float(self.patrol_min_goal_distance) ** 2
        )

        # 限制尝试次数，避免选不到点时一直循环
        for _ in range(20):
            target_x = random.uniform(x_min, x_max)
            target_y = random.uniform(y_min, y_max)

            distance_squared = (
                (target_x - robot_x) ** 2
                + (target_y - robot_y) ** 2
            )

            if distance_squared >= min_distance_squared:
                return target_x, target_y

        return None

    def save_recovery_target(self, target_position):
        # 保存备用坐标，不在这里发送导航
        self.recovery_target = tuple(target_position)

        # 备用点只允许用于准备它时对应的巡逻区域
        self.recovery_region = self.get_patrol_region()

    def _start_patrol_goal(self, patrol_region):
        # 备用点仍属于当前巡逻区域时，优先使用
        if self.recovery_region == patrol_region:
            target_position = self.recovery_target
        else:
            target_position = None

        # 备用点取出后就清空，避免下一次重复使用
        # 若本次发送失败，交给恢复流程重新准备目标
        self.recovery_target = None
        self.recovery_region = None

        # 没有可用备用点时，进行正常巡逻选点
        if target_position is None:
            target_position = self.sample_patrol_target(
                patrol_region
            )

        # 没有合法目标时，不发送导航
        if target_position is None:
            return False

        return self.start_patrol(target_position)

    def update(self):
        patrol_region = self.get_patrol_region()

        # 战术切换导致巡逻区域改变时，取消旧区域的目标
        if (
            self.running
            and patrol_region != self.active_region
        ):
            self.stop_patrol()
            self.running = False
            self.active_region = None

        # 尚未运行时，先确认旧导航已经结束
        if not self.running:
            if (
                self.is_navigation_stopped is not None
                and not self.is_navigation_stopped()
            ):
                # 等待取消完成，不把正常换区当成导航失败
                return py_trees.common.Status.RUNNING

            # 使用本次读取到的最新巡逻区域
            if not self._start_patrol_goal(patrol_region):
                return py_trees.common.Status.FAILURE

            self.running = True
            self.active_region = patrol_region
            return py_trees.common.Status.RUNNING

        result = self.get_patrol_result()

        if result == NavigationResult.RUNNING:
            return py_trees.common.Status.RUNNING

        # 主动取消不属于导航故障，不启动恢复
        if result in (
            NavigationResult.IDLE,
            NavigationResult.CANCELED,
        ):
            self.running = False
            self.active_region = None
            return py_trees.common.Status.SUCCESS

        self.running = False

        # 只有真正的导航失败才向上返回 FAILURE
        if result == NavigationResult.FAILED:
            self.active_region = None
            return py_trees.common.Status.FAILURE

        self.goal_reached_count += 1

        # 成功到达后，在同一区域生成下一个目标
        if not self._start_patrol_goal(patrol_region):
            self.active_region = None
            return py_trees.common.Status.FAILURE

        self.running = True
        self.active_region = patrol_region
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        # 被回血、占点、追击或停止任务打断时取消巡逻
        if self.running:
            self.stop_patrol()

        self.running = False
        self.active_region = None

        # 当前巡逻任务退出后，不保留尚未使用的备用点
        self.recovery_target = None
        self.recovery_region = None

# 前往补给区
class GoResupply(BehaviourWithPorts):
    # 通过 Python 回调执行导航，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        start_resupply,
        get_resupply_result,
        stop_resupply,
        on_created=None,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 启动、查询结果和停止补给导航的方法
        self.start_resupply = start_resupply
        self.get_resupply_result = get_resupply_result
        self.stop_resupply = stop_resupply

        # 回血行为是否已经启动
        self.running = False

        # 是否已经成功到达补给区目标
        self.arrived = False

        # 到达计数供恢复控制判断是否取得进展
        self.goal_reached_count = 0

        # 保存恢复步骤选好的备用点，只使用一次
        self.recovery_target = None

        # 注册表需要保存当前树实际创建的回血实例
        if on_created is not None:
            on_created(self)

    def save_recovery_target(self, target_position):
        # 这里只保存坐标，由原回血动作发送导航
        self.recovery_target = tuple(target_position)

    def update(self):
        # 尚未运行时，优先使用恢复步骤准备的备用点
        if not self.running:
            target_position = self.recovery_target
            self.recovery_target = None

            if target_position is None:
                started = self.start_resupply()
            else:
                started = self.start_resupply(target_position)

            if not started:
                return py_trees.common.Status.FAILURE

            self.running = True
            self.arrived = False

        # 已经到达后继续等待回血，不重复发送目标
        if self.arrived:
            return py_trees.common.Status.RUNNING

        result = self.get_resupply_result()

        if result == NavigationResult.RUNNING:
            return py_trees.common.Status.RUNNING

        if result == NavigationResult.SUCCEEDED:
            self.arrived = True
            self.goal_reached_count += 1
            return py_trees.common.Status.RUNNING

        self.running = False
        self.arrived = False

        # 只有真正失败才交给上层恢复
        if result == NavigationResult.FAILED:
            return py_trees.common.Status.FAILURE

        # IDLE 或 CANCELED 表示正常退出
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        # 血量恢复或任务被打断时取消补给导航
        if self.running:
            self.stop_resupply()

        self.running = False
        self.arrived = False

        # 退出回血动作后，不保留尚未使用的备用点
        self.recovery_target = None

# 执行追击，调用已有追击接口
class ChaseEnemy(BehaviourWithPorts):
    # 通过 Python 回调执行追击，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        start_chase,
        get_chase_result,
        stop_chase,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 启动、查询结果和停止追击的方法
        self.start_chase = start_chase
        self.get_chase_result = get_chase_result
        self.stop_chase = stop_chase

        # 是否已经启动追击
        self.running = False

    def update(self):
        # 只在刚进入追击行为时启动一次
        if not self.running:
            if not self.start_chase():
                return py_trees.common.Status.FAILURE

            self.running = True

        # None 表示仍在追；True/False 表示追击已经结束
        result = self.get_chase_result()
        if result is None:
            return py_trees.common.Status.RUNNING

        self.running = False

        if result:
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        # 被回血抢占、追击条件失效或整棵树停止时取消追击
        if self.running:
            self.stop_chase()
            self.running = False

# 过洞期间保持小陀螺关闭
class HoldSpinStopped(BehaviourWithPorts):
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        stop_spin_for_hole,
        is_hole_spin_stop_sent,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 发送关闭命令和查询本次发送记录的方法
        self.stop_spin_for_hole = stop_spin_for_hole
        self.is_hole_spin_stop_sent = is_hole_spin_stop_sent

    def update(self):
        # 每次过洞只发送一次关闭命令
        if not self.is_hole_spin_stop_sent():
            self.stop_spin_for_hole()

        # 持续占用过洞姿态分支，避免执行正常小陀螺动作
        return py_trees.common.Status.RUNNING


# 持续开启底盘小陀螺
class SpinChassis(BehaviourWithPorts):
    # 通过 Python 回调控制小陀螺，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(self, name, start_spin, stop_spin, **kwargs):
        super().__init__(name=name, **kwargs)

        # 开启小陀螺的方法
        self.start_spin = start_spin

        # 关闭小陀螺的方法
        self.stop_spin = stop_spin

        # 是否已经开启小陀螺
        self.running = False

    def update(self):
        # 第一次进入时开启小陀螺
        if not self.running:
            if not self.start_spin():
                return py_trees.common.Status.FAILURE

            self.running = True

        # 比赛进行期间持续运行
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        # 比赛结束、节点退出或整棵树被打断时关闭小陀螺
        if self.running:
            self.stop_spin()
            self.running = False


# 导航失败后等待，为后续重试做准备
class WaitBeforeRetry(BehaviourWithPorts):
    # 等待时长由 Python 构造参数提供，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        wait_seconds,
        now_fn=time.monotonic,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 每次恢复需要等待的时长
        self.wait_seconds = wait_seconds

        # 获取当前时间的方法，测试时可以提供模拟时间
        self.now_fn = now_fn

        # None 表示尚未开始等待
        self.start_time = None

    def update(self):
        now = self.now_fn()

        # 第一次执行时记录开始时间
        if self.start_time is None:
            self.start_time = now

        # 等待时返回 RUNNING，不阻塞整棵树
        if now - self.start_time < self.wait_seconds:
            return py_trees.common.Status.RUNNING

        # 等待结束，允许恢复流程继续执行
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        # 等待完成或被打断后清除计时，下次进入时重新开始
        self.start_time = None


# 为当前导航任务准备一个备用目标
class SelectAlternativeGoal(BehaviourWithPorts):
    # 通过 Python 回调读取区域和保存目标，不使用 XML 数据端口
    INPUT_PORTS = {}
    OUTPUT_PORTS = {}

    def __init__(
        self,
        name,
        get_area,
        get_failed_position,
        save_target,
        recovery_min_goal_distance=0.5,
        recovery_sample_attempts=20,
        **kwargs,
    ):
        super().__init__(name=name, **kwargs)

        # 获取当前任务允许选点的矩形区域
        # 区域格式：[x_min, x_max, y_min, y_max]
        self.get_area = get_area

        # 获取刚刚导航失败的目标坐标
        # 坐标格式：(x, y)
        self.get_failed_position = get_failed_position

        # 保存选好的备用目标，供后续导航使用
        # 这里只保存坐标，不发送导航请求
        self.save_target = save_target

        # 备用目标与失败目标之间的最小距离，单位：米
        self.recovery_min_goal_distance = recovery_min_goal_distance

        # 最多随机采样多少次，避免选不到点时一直循环
        self.recovery_sample_attempts = recovery_sample_attempts

    def sample_recovery_target(self, area, failed_position):
        # 必须提供完整的矩形边界
        if area is None or len(area) != 4:
            return None

        # 必须知道刚刚失败的目标位置
        if failed_position is None or len(failed_position) != 2:
            return None

        # 读取区域边界和失败目标坐标
        x_min, x_max, y_min, y_max = map(float, area)
        failed_x, failed_y = map(float, failed_position)

        # 全零占位区域或边界顺序错误时，不生成备用点
        if not (x_min < x_max and y_min < y_max):
            return None

        # 读取最小距离和采样次数
        min_distance = float(self.recovery_min_goal_distance)
        attempts = int(self.recovery_sample_attempts)

        # 参数无效时，不进行采样
        if min_distance <= 0.0 or attempts <= 0:
            return None

        # 在当前任务允许的区域内，有限次数随机选点
        for _ in range(attempts):
            target_x = random.uniform(x_min, x_max)
            target_y = random.uniform(y_min, y_max)

            # 计算候选点与失败目标之间的平方距离
            distance_squared = (
                (target_x - failed_x) ** 2
                + (target_y - failed_y) ** 2
            )

            # 与失败目标距离足够远时，返回这个备用点
            if distance_squared >= min_distance ** 2:
                return target_x, target_y

        # 尝试次数耗尽，仍未找到符合条件的备用点
        return None

    def update(self):
        # 首次选点就失败时，可能还没有发出过任何导航目标
        failed_position = self.get_failed_position()

        # 没有失败目标时，交回原动作重新尝试正常选点
        if failed_position is None:
            return py_trees.common.Status.SUCCESS

        # 在当前区域内，选择远离失败目标的备用点
        target = self.sample_recovery_target(
            self.get_area(),
            failed_position,
        )

        # 已有失败目标但选不到合法备用点时，报告恢复失败
        if target is None:
            return py_trees.common.Status.FAILURE

        # 只保存坐标，具体导航由原任务的执行动作发起
        self.save_target(target)
        return py_trees.common.Status.SUCCESS
