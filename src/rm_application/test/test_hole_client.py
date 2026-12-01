"""过洞客户端及行为树动作测试，不启动 ROS 节点或底盘运动。"""

from concurrent.futures import Future
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import py_trees
import pytest
from action_msgs.msg import GoalStatus
from rm_interfaces.action import HolePass

from rm_application.behavior_tree.actions import PassHole
from rm_application.behavior_tree.blackboard import Blackboard
from rm_application.behavior_tree.nav_zone import NavigationResult
from rm_application.behavior_tree.registry import create_node_registry
from rm_application.behavior_tree.ros_interface import RosInterface
from rm_application.behavior_tree.xml_loader import load_behavior_tree
from rm_application.behavior_tree_node import BehaviorTreeNode


def make_client():
    interface = RosInterface.__new__(RosInterface)
    interface.node = Mock()
    interface.hole_action_client = Mock()
    interface.hole_action_client.server_is_ready.return_value = True
    interface.hole_task_id = None
    interface.hole_goal_pending = False
    interface.hole_goal_handle = None
    interface.hole_state = NavigationResult.IDLE
    interface.hole_feedback = None
    interface.hole_result = None
    interface.hole_failure_reason = ""

    accepted = Future()
    finished = Future()
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = finished
    interface.hole_action_client.send_goal_async.return_value = accepted
    return interface, accepted, handle, finished


def make_result(interface, **changes):
    fields = dict(
        task_id=interface.hole_task_id,
        status=HolePass.Result.STATUS_SUCCEEDED,
        crossing_completed=True,
        can_handover=True,
    )
    fields.update(changes)
    return HolePass.Result(**fields)


def test_no_duplicate_goal_before_acceptance_or_during_motion():
    interface, accepted, handle, _ = make_client()
    assert interface.start_hole_pass()
    task_id = interface.hole_task_id
    goal = interface.hole_action_client.send_goal_async.call_args.args[0]
    assert goal.command == HolePass.Goal.CMD_START
    assert goal.task_id == task_id
    assert goal.related_task_id == ""
    assert not interface.start_hole_pass()

    accepted.set_result(handle)
    assert interface.get_hole_result() == NavigationResult.RUNNING
    assert not interface.start_hole_pass()
    assert interface.hole_task_id == task_id
    interface.hole_action_client.send_goal_async.assert_called_once()


def test_feedback_never_finishes_task_and_ignores_other_task():
    interface, _, _, _ = make_client()
    interface.start_hole_pass()
    current = HolePass.Feedback(task_id=interface.hole_task_id)
    interface.hole_feedback_callback(SimpleNamespace(feedback=current))
    other = HolePass.Feedback(task_id="another-task")
    interface.hole_feedback_callback(SimpleNamespace(feedback=other))
    assert interface.hole_feedback is current
    assert interface.hole_result is None
    assert interface.get_hole_result() == NavigationResult.RUNNING


@pytest.mark.parametrize("transport_status, changes, expected", [
    (GoalStatus.STATUS_SUCCEEDED, {}, NavigationResult.SUCCEEDED),
    (GoalStatus.STATUS_ABORTED, {}, NavigationResult.FAILED),
    (GoalStatus.STATUS_SUCCEEDED,
     {"status": HolePass.Result.STATUS_FAILED, "failure_reason": "BUSY"},
     NavigationResult.FAILED),
    (GoalStatus.STATUS_SUCCEEDED, {"crossing_completed": False},
     NavigationResult.FAILED),
    (GoalStatus.STATUS_SUCCEEDED, {"can_handover": False},
     NavigationResult.FAILED),
])
def test_success_requires_complete_crossing_and_handover(
    transport_status, changes, expected,
):
    interface, accepted, handle, finished = make_client()
    interface.start_hole_pass()
    accepted.set_result(handle)
    result = make_result(interface, **changes)
    finished.set_result(SimpleNamespace(status=transport_status, result=result))
    assert interface.get_hole_result() == expected
    assert interface.hole_result is result
    assert interface.hole_goal_handle is None
    if changes.get("failure_reason"):
        assert interface.hole_failure_reason == changes["failure_reason"]


def test_server_not_ready_never_sends_goal():
    interface, _, _, _ = make_client()
    interface.hole_action_client.server_is_ready.return_value = False
    assert not interface.start_hole_pass()
    assert interface.get_hole_result() == NavigationResult.FAILED
    assert not interface.hole_goal_pending
    interface.hole_action_client.send_goal_async.assert_not_called()


def test_rejected_goal_is_failure_without_active_handle():
    interface, accepted, handle, _ = make_client()
    interface.start_hole_pass()
    handle.accepted = False
    accepted.set_result(handle)
    assert interface.get_hole_result() == NavigationResult.FAILED
    assert not interface.hole_goal_pending
    assert interface.hole_goal_handle is None
    handle.get_result_async.assert_not_called()


@pytest.mark.parametrize("stage", ["send", "accept", "request_result", "result"])
def test_uncertain_transport_failure_does_not_allow_another_goal(stage):
    interface, accepted, handle, finished = make_client()
    error = RuntimeError("transport error")
    if stage == "send":
        interface.hole_action_client.send_goal_async.side_effect = error
        assert not interface.start_hole_pass()
    else:
        assert interface.start_hole_pass()
        if stage == "accept":
            accepted.set_exception(error)
        else:
            if stage == "request_result":
                handle.get_result_async.side_effect = error
            accepted.set_result(handle)
            if stage == "result":
                finished.set_exception(error)

    assert interface.get_hole_result() == NavigationResult.FAILED
    assert "transport error" in interface.hole_failure_reason
    assert interface.hole_goal_pending or interface.hole_goal_handle is handle
    assert not interface.start_hole_pass()
    interface.hole_action_client.send_goal_async.assert_called_once()


def test_wrong_task_result_cannot_complete_current_task():
    interface, accepted, handle, finished = make_client()
    interface.start_hole_pass()
    accepted.set_result(handle)
    finished.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=make_result(interface, task_id="another-task"),
    ))
    assert interface.get_hole_result() == NavigationResult.FAILED
    assert interface.hole_result is None
    assert interface.hole_goal_handle is handle
    assert not interface.start_hole_pass()


@pytest.mark.parametrize("succeeded", [True, False])
def test_action_retains_outcome_without_restarting_or_canceling(succeeded):
    interface, accepted, handle, finished = make_client()
    action = PassHole(
        name="过洞测试",
        prepare_hole_pass=Mock(),
        is_hole_spin_stop_sent=Mock(return_value=True),
        start_hole_pass=interface.start_hole_pass,
        get_hole_result=interface.get_hole_result,
        finish_hole_pass=Mock(),
    )
    status = py_trees.common.Status
    action.tick_once()
    action.tick_once()
    assert action.status == status.RUNNING
    accepted.set_result(handle)
    action.tick_once()
    assert action.status == status.RUNNING

    finished.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=make_result(interface, crossing_completed=succeeded),
    ))
    expected = status.SUCCESS if succeeded else status.FAILURE
    action.tick_once()
    assert action.status == expected
    action.stop(status.INVALID)
    action.tick_once()
    assert action.status == expected
    interface.hole_action_client.send_goal_async.assert_called_once()
    handle.cancel_goal_async.assert_not_called()
    assert action.finish_hole_pass.call_count == int(succeeded)


def test_failed_start_is_not_retried_by_ticks():
    start = Mock(return_value=False)
    action = PassHole(
        name="过洞测试",
        prepare_hole_pass=Mock(),
        is_hole_spin_stop_sent=Mock(return_value=True),
        start_hole_pass=start,
        get_hole_result=Mock(),
        finish_hole_pass=Mock(),
    )
    action.tick_once()
    action.tick_once()
    assert action.status == py_trees.common.Status.FAILURE
    start.assert_called_once()
    action.finish_hole_pass.assert_not_called()


def test_registry_can_construct_pass_hole():
    node = Mock()
    registry = create_node_registry(node)
    action = registry["PassHole"](name="过洞测试")
    assert isinstance(action, PassHole)
    assert action.start_hole_pass == node.start_hole_pass
    assert action.get_hole_result == node.get_hole_result


def make_stance_handover():
    # 使用实际主节点回调和姿态 XML，不启动 ROS 节点或发送底盘命令
    node = Mock()
    node.blackboard = Blackboard(match_progress=4)
    events = []
    node.ros_interface.start_spin.side_effect = lambda: events.append("spin_on") or True
    node.ros_interface.stop_spin.side_effect = lambda: events.append("spin_off")
    node.ros_interface.start_hole_pass.side_effect = lambda: events.append("hole_start") or True
    node.ros_interface.get_hole_result.return_value = NavigationResult.RUNNING
    for name in (
        "prepare_hole_pass", "is_hole_in_progress", "is_hole_spin_stop_sent",
        "stop_spin_for_hole", "finish_hole_pass", "start_hole_pass",
        "get_hole_result", "start_spin", "stop_spin", "get_match_progress",
    ):
        setattr(node, name, MethodType(getattr(BehaviorTreeNode, name), node))

    xml_path = (
        Path(__file__).resolve().parents[1]
        / "rm_application" / "behavior_tree" / "tree" / "stance_tree.xml"
    )
    stance = load_behavior_tree(node, xml_path)
    action = create_node_registry(node)["PassHole"](name="过洞交接测试")
    return node, stance, action, events


@pytest.mark.parametrize("initially_spinning", [True, False])
def test_stance_closes_before_passage_and_resumes_after_success(initially_spinning):
    node, stance, action, events = make_stance_handover()
    if initially_spinning:
        stance.tick_once()
        assert events == ["spin_on"]
    events.clear()

    # 先执行导航侧动作时，只请求姿态交接，不能提前启动过洞
    action.tick_once()
    action.tick_once()
    assert action.status == py_trees.common.Status.RUNNING
    assert node.blackboard.hole_in_progress
    assert not node.blackboard.hole_spin_stop_sent
    assert events == []

    # 姿态树发出关闭命令，下轮导航侧才能启动过洞
    stance.tick_once()
    assert node.blackboard.hole_spin_stop_sent
    assert events and set(events) == {"spin_off"}
    action.tick_once()
    assert events[-1] == "hole_start"
    count = len(events)
    for _ in range(3):
        action.tick_once()
        stance.tick_once()
    assert len(events) == count

    # 正常成功清除标记，由原姿态分支重新开启
    node.ros_interface.get_hole_result.return_value = NavigationResult.SUCCEEDED
    action.tick_once()
    assert action.status == py_trees.common.Status.SUCCESS
    assert not node.blackboard.hole_in_progress
    assert not node.blackboard.hole_spin_stop_sent
    assert events[-1] == "hole_start"
    stance.tick_once()
    assert events[-1] == "spin_on"
    action.tick_once()
    stance.tick_once()
    assert events.count("hole_start") == 1
    assert events.count("spin_on") == 1


@pytest.mark.parametrize("rejected", [True, False])
def test_stance_stays_closed_on_passage_failure(rejected):
    node, stance, action, events = make_stance_handover()
    action.tick_once()
    stance.tick_once()
    if rejected:
        node.ros_interface.start_hole_pass.side_effect = lambda: False
    else:
        node.ros_interface.get_hole_result.return_value = NavigationResult.FAILED
    action.tick_once()
    assert action.status == py_trees.common.Status.FAILURE
    assert node.blackboard.hole_in_progress
    for _ in range(3):
        stance.tick_once()
        action.tick_once()
    assert "spin_on" not in events
    node.ros_interface.start_hole_pass.assert_called_once()


def test_stance_does_not_resume_after_match_ends_and_refreshes_handover():
    node, stance, action, events = make_stance_handover()
    # 新一轮准备不能复用遗留的关闭记录
    node.blackboard.hole_spin_stop_sent = True
    action.tick_once()
    assert not node.blackboard.hole_spin_stop_sent
    stance.tick_once()
    action.tick_once()
    node.blackboard.match_progress = 5
    node.ros_interface.get_hole_result.return_value = NavigationResult.SUCCEEDED
    action.tick_once()
    stance.tick_once()
    assert "spin_on" not in events
