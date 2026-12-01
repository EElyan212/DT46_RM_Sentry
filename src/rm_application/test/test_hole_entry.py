"""洞前导航与姿态交接测试，不连接 Nav2 或真实底盘。"""

from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import py_trees
import pytest
from nav2_simple_commander.robot_navigator import TaskResult

from rm_application.behavior_tree.actions import GoToHoleEntry, PassHole
from rm_application.behavior_tree.blackboard import Blackboard
from rm_application.behavior_tree.nav_zone import NavigationResult
from rm_application.behavior_tree.registry import create_node_registry
from rm_application.behavior_tree.ros_interface import RosInterface
from rm_application.behavior_tree.xml_loader import load_behavior_tree
from rm_application.behavior_tree_node import BehaviorTreeNode


def make_entry_node():
    node = Mock()
    node.blackboard = Blackboard(match_progress=4)
    interface = RosInterface.__new__(RosInterface)
    interface.node = Mock()
    interface.navigation_owner = None
    interface.navigation_cancel_pending = False
    positions = {"hole_side_a": [-0.08, 0.6], "hole_side_b": [-0.08, 3.3]}
    interface.node.get_parameter.side_effect = lambda name: SimpleNamespace(
        value=positions[name]
    )
    interface.create_navigation_pose = Mock(side_effect=tuple)
    interface.navigator = Mock()
    interface.navigator.isTaskComplete.return_value = False
    interface.navigator.getResult.return_value = TaskResult.SUCCEEDED
    interface.is_chase_stopped = Mock(return_value=True)
    events = []

    def send_navigation(target):
        assert interface.navigation_owner is None
        events.append(("navigate", target))
        return True

    def start_passage():
        assert interface.navigation_owner is None
        assert node.blackboard.hole_spin_stop_sent
        events.append(("hole_start", None))
        return True

    interface.navigator.goToPose.side_effect = send_navigation
    interface.start_spin = Mock(
        side_effect=lambda: events.append(("spin_on", None)) or True
    )
    interface.stop_spin = Mock(side_effect=lambda: events.append(("spin_off", None)))
    interface.start_hole_pass = Mock(side_effect=start_passage)
    interface.get_hole_result = Mock(return_value=NavigationResult.RUNNING)
    node.ros_interface = interface
    for name in (
        "start_hole_entry", "get_hole_entry_result", "stop_hole_entry",
        "is_navigation_stopped", "prepare_hole_pass", "is_hole_in_progress",
        "is_hole_spin_stop_sent", "stop_spin_for_hole", "finish_hole_pass",
        "start_hole_pass", "get_hole_result", "start_spin", "stop_spin",
        "get_match_progress",
    ):
        setattr(node, name, MethodType(getattr(BehaviorTreeNode, name), node))
    return node, interface, positions, events


def load_hole_with_stance(node, entry_side, tmp_path):
    # 组合实际过洞和姿态子树，保持与主树相同的并行执行顺序
    tree_dir = (
        Path(__file__).resolve().parents[1]
        / "rm_application" / "behavior_tree" / "tree"
    )
    root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="TestHole")
    for filename in ("navigation_tree.xml", "stance_tree.xml"):
        ET.SubElement(root, "include", file=str(tree_dir / filename))
    tree = ET.SubElement(root, "BehaviorTree", ID="TestHole")
    parallel = ET.SubElement(tree, "ContinuousParallel", name="过洞与姿态")
    ET.SubElement(parallel, "SubTree", ID=f"HoleFrom{entry_side}")
    ET.SubElement(parallel, "SubTree", ID="StanceControl")
    xml_path = tmp_path / "test_hole.xml"
    ET.ElementTree(root).write(xml_path, encoding="utf-8")
    return load_behavior_tree(node, xml_path)


def load_task_route_with_stance(node, task, tmp_path):
    # 直接取实际导航 XML 中的任务分支，与实际姿态树并行测试。
    tree_dir = (
        Path(__file__).resolve().parents[1]
        / "rm_application" / "behavior_tree" / "tree"
    )
    navigation = ET.parse(tree_dir / "navigation_tree.xml")
    switch = navigation.find(".//NavigationSwitch")
    index = switch.attrib["cases"].split(",").index(task)
    branch = ET.fromstring(ET.tostring(list(switch)[index]))
    root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="TestRoute")
    ET.SubElement(root, "include", file=str(tree_dir / "stance_tree.xml"))
    tree = ET.SubElement(root, "BehaviorTree", ID="TestRoute")
    parallel = ET.SubElement(tree, "ContinuousParallel", name="路线与姿态")
    parallel.append(branch)
    ET.SubElement(parallel, "SubTree", ID="StanceControl")
    xml_path = tmp_path / "test_route.xml"
    ET.ElementTree(root).write(xml_path, encoding="utf-8")
    return load_behavior_tree(node, xml_path)


def make_task_route(task, tmp_path):
    node, interface, positions, events = make_entry_node()
    interface.center_position = (3.0, 2.0)
    interface.home_position = (0.65, 0.15)
    interface.start_tunnel_plan = Mock(return_value=True)
    interface.get_tunnel_plan_result = Mock(return_value=NavigationResult.RUNNING)
    interface.get_tunnel_entry_side = Mock(return_value=None)
    for name in (
        "start_occupy_tunnel_plan", "start_resupply_tunnel_plan",
        "get_tunnel_plan_result", "get_tunnel_entry_side",
        "set_hole_entry_side", "get_hole_entry_side",
    ):
        setattr(node, name, MethodType(getattr(BehaviorTreeNode, name), node))
    for owner in ("occupy", "resupply"):
        setattr(node, f"{owner}_recovery_max_retries", 2)
        setattr(node, f"{owner}_recovery_wait_seconds", 0.5)
        setattr(node, f"{owner}_recovery_min_goal_distance", 0.2)
        setattr(node, f"{owner}_recovery_sample_attempts", 3)
        getattr(node, f"get_{owner}_result").return_value = NavigationResult.RUNNING
    owner = "occupy" if task == "OCCUPY_CENTER" else "resupply"

    def start_final():
        assert interface.navigation_owner is None
        assert not node.blackboard.hole_in_progress
        events.append(("final_goal", owner))
        return True

    final_start = getattr(node, f"start_{owner}")
    final_start.side_effect = start_final
    root = load_task_route_with_stance(node, task, tmp_path)
    return node, interface, positions, events, final_start, root


@pytest.mark.parametrize("task", ["OCCUPY_CENTER", "RESUPPLY"])
@pytest.mark.parametrize("entry_side", ["A", "B"])
def test_task_route_plans_then_crosses_before_final_goal(task, entry_side, tmp_path):
    node, interface, positions, events, final_start, root = make_task_route(task, tmp_path)
    for _ in range(3):
        root.tick_once()
    target = interface.center_position if task == "OCCUPY_CENTER" else interface.home_position
    interface.start_tunnel_plan.assert_called_once_with(target)
    interface.navigator.goToPose.assert_not_called()
    interface.start_hole_pass.assert_not_called()
    final_start.assert_not_called()

    interface.get_tunnel_plan_result.return_value = NavigationResult.SUCCEEDED
    interface.get_tunnel_entry_side.return_value = entry_side
    root.tick_once()
    assert node.blackboard.hole_entry_side == entry_side
    interface.navigator.goToPose.assert_called_once_with(
        tuple(positions[f"hole_side_{entry_side.lower()}"])
    )
    final_start.assert_not_called()

    interface.navigator.isTaskComplete.return_value = True
    root.tick_once()
    assert node.blackboard.hole_spin_stop_sent
    interface.start_hole_pass.assert_not_called()
    for _ in range(3):
        root.tick_once()
    interface.start_hole_pass.assert_called_once()
    final_start.assert_not_called()

    interface.get_hole_result.return_value = NavigationResult.SUCCEEDED
    for _ in range(3):
        root.tick_once()
    final_start.assert_called_once_with()
    interface.start_tunnel_plan.assert_called_once()
    interface.navigator.goToPose.assert_called_once()
    interface.start_hole_pass.assert_called_once()
    labels = [name for name, _ in events]
    assert labels.index("navigate") < labels.index("spin_off")
    assert labels.index("spin_off") < labels.index("hole_start") < labels.index("final_goal")


@pytest.mark.parametrize("task", ["OCCUPY_CENTER", "RESUPPLY"])
@pytest.mark.parametrize("failed_stage", ["plan", "entry", "passage"])
def test_task_route_failure_never_starts_final_navigation(task, failed_stage, tmp_path):
    node, interface, _, _, final_start, root = make_task_route(task, tmp_path)
    if failed_stage == "plan":
        interface.get_tunnel_plan_result.return_value = NavigationResult.FAILED
    else:
        interface.get_tunnel_plan_result.return_value = NavigationResult.SUCCEEDED
        interface.get_tunnel_entry_side.return_value = "A"
        interface.navigator.isTaskComplete.return_value = True
        if failed_stage == "entry":
            interface.navigator.getResult.return_value = TaskResult.FAILED
        else:
            interface.get_hole_result.return_value = NavigationResult.FAILED
    for _ in range(4):
        root.tick_once()
    final_start.assert_not_called()
    node.get_last_navigation_target.assert_not_called()
    if failed_stage == "passage":
        assert node.blackboard.hole_in_progress
    else:
        interface.start_hole_pass.assert_not_called()


@pytest.mark.parametrize("entry_side", ["A", "B"])
def test_one_entry_goal_then_spin_handover_and_passage(entry_side, tmp_path):
    node, interface, positions, events = make_entry_node()
    root = load_hole_with_stance(node, entry_side, tmp_path)
    entry = next(item for item in root.iterate() if isinstance(item, GoToHoleEntry))
    passage = next(item for item in root.iterate() if isinstance(item, PassHole))
    for _ in range(3):
        root.tick_once()
    assert entry.status == py_trees.common.Status.RUNNING
    assert interface.navigation_owner == "hole_entry"
    interface.navigator.goToPose.assert_called_once_with(
        tuple(positions[f"hole_side_{entry_side.lower()}"])
    )
    interface.start_hole_pass.assert_not_called()
    assert not node.blackboard.hole_in_progress

    # 到达后先释放 Nav2，由姿态树关闭小陀螺，下轮才启动过洞
    interface.navigator.isTaskComplete.return_value = True
    root.tick_once()
    assert interface.navigation_owner is None
    assert node.blackboard.hole_spin_stop_sent
    interface.start_hole_pass.assert_not_called()
    root.tick_once()
    assert passage.status == py_trees.common.Status.RUNNING
    labels = [name for name, _ in events]
    assert labels.index("spin_off") < labels.index("hole_start")
    count = len(events)
    for _ in range(3):
        root.tick_once()
    assert len(events) == count

    # 完成后姿态恢复，反复 Tick 也不能返回洞前或再次过洞
    interface.get_hole_result.return_value = NavigationResult.SUCCEEDED
    for _ in range(4):
        root.tick_once()
    assert not node.blackboard.hole_in_progress
    assert passage.status == py_trees.common.Status.SUCCESS
    assert events[-1][0] == "spin_on"
    interface.navigator.goToPose.assert_called_once()
    interface.start_hole_pass.assert_called_once()


@pytest.mark.parametrize("outcome", [TaskResult.FAILED, TaskResult.CANCELED])
def test_entry_failure_never_starts_passage_or_retries(outcome, tmp_path):
    node, interface, _, _ = make_entry_node()
    root = load_hole_with_stance(node, "A", tmp_path)
    root.tick_once()
    interface.navigator.getResult.return_value = outcome
    interface.navigator.isTaskComplete.return_value = True
    for _ in range(4):
        root.tick_once()
    assert interface.navigation_owner is None
    assert not node.blackboard.hole_in_progress
    interface.start_hole_pass.assert_not_called()
    interface.navigator.goToPose.assert_called_once()


def test_waits_for_old_navigation_and_chase_before_starting():
    node, interface, _, _ = make_entry_node()
    action = create_node_registry(node)["GoToHoleEntryA"](name="前往A侧")
    interface.navigation_owner = "occupy"
    action.tick_once()
    interface.navigator.goToPose.assert_not_called()
    interface.navigation_owner = None
    interface.is_chase_stopped.return_value = False
    action.tick_once()
    interface.navigator.goToPose.assert_not_called()
    interface.is_chase_stopped.return_value = True
    action.tick_once()
    interface.navigator.goToPose.assert_called_once()


def test_interrupted_entry_waits_for_actual_cancel_before_restart():
    node, interface, _, _ = make_entry_node()
    action = create_node_registry(node)["GoToHoleEntryB"](name="前往B侧")
    action.tick_once()
    action.stop(py_trees.common.Status.INVALID)
    assert interface.navigation_owner == "hole_entry"
    assert interface.navigation_cancel_pending
    interface.navigator.cancelTask.assert_called_once()
    action.tick_once()
    interface.navigator.goToPose.assert_called_once()
    interface.navigator.isTaskComplete.return_value = True
    interface.navigator.getResult.return_value = TaskResult.CANCELED
    action.tick_once()
    assert interface.navigator.goToPose.call_count == 2
    interface.start_hole_pass.assert_not_called()


@pytest.mark.parametrize("position", [[float("nan"), float("nan")], [0.0], [float("inf"), 1.0]])
def test_unconfigured_entry_never_sends_goal(position):
    node, interface, positions, _ = make_entry_node()
    positions["hole_side_a"] = position
    action = create_node_registry(node)["GoToHoleEntryA"](name="前往A侧")
    action.tick_once()
    assert action.status == py_trees.common.Status.FAILURE
    interface.navigator.goToPose.assert_not_called()


def test_invalid_side_and_rejected_goal_do_not_claim_navigation():
    _, interface, _, _ = make_entry_node()
    assert not interface.start_hole_entry("C")
    interface.navigator.goToPose.assert_not_called()
    interface.navigator.goToPose.side_effect = None
    interface.navigator.goToPose.return_value = False
    assert not interface.start_hole_entry("A")
    assert interface.navigation_owner is None


def test_entry_cancel_does_not_cancel_another_owner():
    _, interface, _, _ = make_entry_node()
    interface.navigation_owner = "occupy"
    interface.stop_hole_entry()
    interface.navigator.cancelTask.assert_not_called()
    assert interface.navigation_owner == "occupy"
