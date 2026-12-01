"""只规划过洞路径的通信测试，不连接 Nav2 或真实底盘。"""

from concurrent.futures import Future
import importlib.util
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import py_trees
import yaml
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathThroughPoses
from nav_msgs.msg import Path as NavPath

from rm_application.behavior_tree.nav_zone import NavigationResult
from rm_application.behavior_tree.blackboard import Blackboard
from rm_application.behavior_tree.registry import create_node_registry
from rm_application.behavior_tree.ros_interface import RosInterface
from rm_application.behavior_tree_node import BehaviorTreeNode


def make_route_action(task):
    node = Mock()
    node.blackboard = Blackboard(hole_entry_side="B")
    node.ros_interface.center_position = (3.0, 2.0)
    node.ros_interface.home_position = (0.65, 0.15)
    node.ros_interface.start_tunnel_plan.return_value = True
    node.ros_interface.get_tunnel_plan_result.return_value = NavigationResult.RUNNING
    for name in (
        "start_occupy_tunnel_plan", "start_resupply_tunnel_plan",
        "get_tunnel_plan_result", "get_tunnel_entry_side",
        "set_hole_entry_side", "get_hole_entry_side",
    ):
        setattr(node, name, MethodType(getattr(BehaviorTreeNode, name), node))
    action = create_node_registry(node)[f"Prepare{task}TunnelRoute"](
        name="准备过洞路径"
    )
    return node, action


@pytest.mark.parametrize("task, target", [
    ("Occupy", (3.0, 2.0)), ("Resupply", (0.65, 0.15)),
])
@pytest.mark.parametrize("entry_side", ["A", "B"])
def test_route_action_waits_once_then_records_entry(task, target, entry_side):
    node, action = make_route_action(task)
    for _ in range(3):
        action.tick_once()
        assert action.status == py_trees.common.Status.RUNNING
        assert node.get_hole_entry_side() is None
    node.ros_interface.start_tunnel_plan.assert_called_once_with(target)

    # 收到有效结果后保存入口，后续重复执行也不重新规划或改变入口
    node.ros_interface.get_tunnel_plan_result.return_value = NavigationResult.SUCCEEDED
    node.ros_interface.get_tunnel_entry_side.return_value = entry_side
    action.tick_once()
    assert action.status == py_trees.common.Status.SUCCESS
    assert node.get_hole_entry_side() == entry_side
    node.ros_interface.get_tunnel_entry_side.return_value = None
    for _ in range(3):
        action.tick_once()
        assert action.status == py_trees.common.Status.SUCCESS
        assert node.get_hole_entry_side() == entry_side
    node.ros_interface.start_tunnel_plan.assert_called_once_with(target)
    node.ros_interface.start_hole_pass.assert_not_called()


@pytest.mark.parametrize("accepted, result, entry_side", [
    (False, NavigationResult.RUNNING, "A"),
    (True, NavigationResult.FAILED, "A"),
    (True, NavigationResult.IDLE, "A"),
    (True, NavigationResult.SUCCEEDED, None),
    (True, NavigationResult.SUCCEEDED, "C"),
])
def test_route_action_failure_clears_stale_entry_without_retry(accepted, result, entry_side):
    node, action = make_route_action("Occupy")
    node.ros_interface.start_tunnel_plan.return_value = accepted
    node.ros_interface.get_tunnel_plan_result.return_value = result
    node.ros_interface.get_tunnel_entry_side.return_value = entry_side
    for _ in range(3):
        action.tick_once()
        assert action.status == py_trees.common.Status.FAILURE
        assert node.get_hole_entry_side() is None
    node.ros_interface.start_tunnel_plan.assert_called_once()
    node.ros_interface.start_hole_pass.assert_not_called()


def make_planner():
    interface = RosInterface.__new__(RosInterface)
    interface.node = Mock()
    interface.node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    interface.hole_waypoint = (-0.08, 1.847)
    interface.hole_rect = (-0.5, 0.5, 1.41, 2.5)
    interface.tunnel_plan_client = Mock()
    interface.tunnel_plan_client.server_is_ready.return_value = True
    interface.tunnel_plan_pending = False
    interface.tunnel_plan_handle = None
    interface.tunnel_plan_state = NavigationResult.IDLE
    interface.tunnel_plan_path = None
    interface.tunnel_entry_side = None
    interface.tunnel_plan_failure_reason = ""
    interface.navigator = Mock()
    interface.hole_action_client = Mock()

    accepted = Future()
    finished = Future()
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = finished
    interface.tunnel_plan_client.send_goal_async.return_value = accepted
    return interface, accepted, handle, finished


def make_response(points, frame="map", status=GoalStatus.STATUS_SUCCEEDED):
    path = NavPath()
    path.header.frame_id = frame
    for x, y in points:
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        path.poses.append(pose)
    return SimpleNamespace(
        status=status,
        result=ComputePathThroughPoses.Result(path=path),
    )


@pytest.mark.parametrize("points, final_target, expected", [
    ([(-0.08, 0.7), (-0.08, 1.847), (-0.08, 3.2), (3.0, 2.0)], (3.0, 2.0), "A"),
    ([(-0.08, 3.2), (-0.08, 1.847), (-0.08, 0.7), (0.65, 0.15)], (0.65, 0.15), "B"),
])
def test_plan_via_waypoint_finds_entry_without_navigation(points, final_target, expected):
    interface, accepted, handle, finished = make_planner()
    assert interface.start_tunnel_plan(final_target)
    assert interface.get_tunnel_plan_result() == NavigationResult.RUNNING
    assert interface.get_tunnel_entry_side() is None
    assert not interface.start_tunnel_plan(final_target)

    goal = interface.tunnel_plan_client.send_goal_async.call_args.args[0]
    assert isinstance(goal, ComputePathThroughPoses.Goal)
    assert not goal.use_start
    assert goal.planner_id == ""
    assert [
        (pose.pose.position.x, pose.pose.position.y) for pose in goal.goals
    ] == [interface.hole_waypoint, final_target]
    assert all(pose.header.frame_id == "map" for pose in goal.goals)

    accepted.set_result(handle)
    assert not interface.tunnel_plan_pending
    assert interface.get_tunnel_plan_result() == NavigationResult.RUNNING
    assert not interface.start_tunnel_plan(final_target)
    response = make_response(points)
    finished.set_result(response)

    assert interface.get_tunnel_plan_result() == NavigationResult.SUCCEEDED
    assert interface.get_tunnel_entry_side() == expected
    assert interface.tunnel_plan_path is response.result.path
    assert interface.tunnel_plan_handle is None
    assert interface.tunnel_plan_failure_reason == ""
    for _ in range(3):
        interface.get_tunnel_plan_result()
        interface.get_tunnel_entry_side()
    interface.tunnel_plan_client.send_goal_async.assert_called_once()
    assert interface.navigator.method_calls == []
    assert interface.hole_action_client.method_calls == []


@pytest.mark.parametrize("field, value, reason", [
    ("hole_waypoint", (float("nan"), 1.8), "最终目标或洞内途经点"),
    ("hole_waypoint", (-0.08,), "最终目标或洞内途经点"),
    ("hole_waypoint", (3.0, 3.0), "不在洞矩形内"),
    ("hole_rect", (-0.5, 0.5, 1.41), "洞矩形配置无效"),
    ("hole_rect", (-0.5, float("nan"), 1.41, 2.5), "洞矩形配置无效"),
    ("hole_rect", (0.5, -0.5, 1.41, 2.5), "边界顺序错误"),
    ("hole_rect", (-0.5, 0.5, 2.5, 1.41), "边界顺序错误"),
])
def test_bad_geometry_fails_before_sending_request(field, value, reason):
    interface, _, _, _ = make_planner()
    setattr(interface, field, value)
    assert not interface.start_tunnel_plan((3.0, 2.0))
    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    assert reason in interface.tunnel_plan_failure_reason
    interface.tunnel_plan_client.send_goal_async.assert_not_called()


@pytest.mark.parametrize("final_target", [(3.0,), (3.0, float("inf"))])
def test_bad_final_target_fails_before_sending_request(final_target):
    interface, _, _, _ = make_planner()
    assert not interface.start_tunnel_plan(final_target)
    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    interface.tunnel_plan_client.send_goal_async.assert_not_called()


def test_server_not_ready_fails_without_waiting():
    interface, _, _, _ = make_planner()
    interface.tunnel_plan_client.server_is_ready.return_value = False
    assert not interface.start_tunnel_plan((3.0, 2.0))
    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    assert not interface.tunnel_plan_pending
    interface.tunnel_plan_client.send_goal_async.assert_not_called()
    interface.tunnel_plan_client.wait_for_server.assert_not_called()


def test_rejected_goal_releases_pending_request():
    interface, accepted, handle, _ = make_planner()
    assert interface.start_tunnel_plan((3.0, 2.0))
    handle.accepted = False
    accepted.set_result(handle)
    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    assert not interface.tunnel_plan_pending
    assert interface.tunnel_plan_handle is None
    handle.get_result_async.assert_not_called()


@pytest.mark.parametrize("points, frame, status", [
    ([], "map", GoalStatus.STATUS_SUCCEEDED),
    ([(-0.08, 0.7), (-0.08, 1.8), (-0.08, 0.7)], "map", GoalStatus.STATUS_SUCCEEDED),
    ([(1.0, 0.7), (1.0, 3.2)], "map", GoalStatus.STATUS_SUCCEEDED),
    ([(-0.08, 0.7), (-0.08, 3.2)], "odom", GoalStatus.STATUS_SUCCEEDED),
    ([(-0.08, 0.7), (-0.08, 3.2)], "map", GoalStatus.STATUS_ABORTED),
    ([(-0.08, 0.7), (-0.08, 3.2)], "map", GoalStatus.STATUS_CANCELED),
])
def test_invalid_or_failed_path_never_produces_entry(points, frame, status):
    interface, accepted, handle, finished = make_planner()
    assert interface.start_tunnel_plan((3.0, 2.0))
    accepted.set_result(handle)
    finished.set_result(make_response(points, frame, status))
    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    assert interface.get_tunnel_entry_side() is None
    assert interface.tunnel_plan_handle is None
    assert interface.tunnel_plan_failure_reason
    assert interface.navigator.method_calls == []
    assert interface.hole_action_client.method_calls == []


@pytest.mark.parametrize("stage", ["send", "accept", "request_result", "result"])
def test_uncertain_transport_failure_keeps_duplicate_request_blocked(stage):
    interface, accepted, handle, finished = make_planner()
    error = RuntimeError("transport error")
    if stage == "send":
        interface.tunnel_plan_client.send_goal_async.side_effect = error
        assert not interface.start_tunnel_plan((3.0, 2.0))
    else:
        assert interface.start_tunnel_plan((3.0, 2.0))
        if stage == "accept":
            accepted.set_exception(error)
        else:
            if stage == "request_result":
                handle.get_result_async.side_effect = error
            accepted.set_result(handle)
            if stage == "result":
                finished.set_exception(error)

    assert interface.get_tunnel_plan_result() == NavigationResult.FAILED
    assert "transport error" in interface.tunnel_plan_failure_reason
    assert interface.tunnel_plan_pending or interface.tunnel_plan_handle is handle
    assert not interface.start_tunnel_plan((3.0, 2.0))
    interface.tunnel_plan_client.send_goal_async.assert_called_once()


def test_new_plan_clears_previous_path_and_entry():
    interface, accepted, handle, finished = make_planner()
    assert interface.start_tunnel_plan((3.0, 2.0))
    accepted.set_result(handle)
    finished.set_result(make_response([(-0.08, 0.7), (-0.08, 3.2)]))
    assert interface.get_tunnel_entry_side() == "A"
    interface.tunnel_plan_client.send_goal_async.return_value = Future()
    assert interface.start_tunnel_plan((0.65, 0.15))
    assert interface.get_tunnel_entry_side() is None
    assert interface.tunnel_plan_path is None
    assert interface.get_tunnel_plan_result() == NavigationResult.RUNNING


def test_launch_reuses_detector_rectangle(tmp_path):
    # 执行启动文件的配置组装，不启动任何节点
    package_dir = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        "test_behavior_tree_launch", package_dir / "launch" / "behavior_tree.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config_dir = tmp_path / "config"
    config_dir.mkdir()
    hole_params = yaml.safe_load((package_dir / "config" / "hole_params.yaml").read_text())
    hole_params["hole_detector"]["ros__parameters"]["hole_y_min"] = 1.5
    (config_dir / "hole_params.yaml").write_text(yaml.safe_dump(hole_params))
    captured = {}

    def capture_node(**kwargs):
        captured.update(kwargs)
        return module.launch.Action()

    with patch.object(module, "get_package_share_directory", return_value=str(tmp_path)):
        with patch.object(module.launch_ros.actions, "Node", side_effect=capture_node):
            module.generate_launch_description()

    assert captured["parameters"][-1]["hole_rect"] == [-0.5, 0.5, 1.5, 2.5]
    config = yaml.safe_load((package_dir / "config" / "behavior_tree_params.yaml").read_text())
    waypoint = config["behavior_tree_node"]["ros__parameters"]["hole_waypoint"]
    assert waypoint == [-0.08, 1.847]
