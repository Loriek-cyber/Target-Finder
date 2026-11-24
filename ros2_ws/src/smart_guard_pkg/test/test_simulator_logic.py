"""Unit tests for simulator logic and launch file compatibility."""

import ast
import importlib.util
from pathlib import Path
import sys
import types

import pytest

from smart_guard_pkg.fsm import (
    DIR_APPROACHING,
    DIR_MOVING_AWAY,
    DIR_NONE,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
)
from smart_guard_pkg.simulator_logic import (
    SCENARIO_DURATION_SEC,
    evaluate_scripted_scenario,
    parse_interactive_command,
)


def test_scripted_scenario_phases_and_loop():
    r0, phase0, _, done0 = evaluate_scripted_scenario(0.5, loop=False)
    assert phase0 == "patrol_clear"
    assert r0 == RadarReading(PRESENCE_NONE, 0, DIR_NONE, False)
    assert not done0

    r_ir, phase_ir, _, _ = evaluate_scripted_scenario(6.0, loop=False)
    assert phase_ir == "ir_obstacle"
    assert r_ir.ir_obstacle is True

    r_start, phase_move, _, _ = evaluate_scripted_scenario(8.0, loop=False)
    r_end, _, _, _ = evaluate_scripted_scenario(13.9, loop=False)
    assert phase_move == "moving_approach"
    assert r_start.presence_state == PRESENCE_MOVING
    assert r_start.direction == DIR_APPROACHING
    assert r_end.movement_energy > r_start.movement_energy

    r_hold, phase_hold, _, _ = evaluate_scripted_scenario(15.0, loop=False)
    assert phase_hold == "proximity_hold"
    assert r_hold.movement_energy == 80

    r_evade, phase_evade, _, _ = evaluate_scripted_scenario(17.0, loop=False)
    assert phase_evade == "too_close_evade"
    assert r_evade.movement_energy == 92

    r_static, phase_static, _, _ = evaluate_scripted_scenario(22.0, loop=False)
    assert phase_static == "static_to_alert"
    assert r_static.presence_state == PRESENCE_STATIC

    r_done, phase_done, _, done_flag = evaluate_scripted_scenario(
        SCENARIO_DURATION_SEC + 2.0, loop=False
    )
    assert done_flag is True
    assert phase_done == "return_to_patrol"
    assert r_done.presence_state == PRESENCE_NONE

    r_loop, phase_loop, _, done_loop = evaluate_scripted_scenario(
        SCENARIO_DURATION_SEC + 6.0, loop=True
    )
    assert done_loop is False
    assert phase_loop == "ir_obstacle"
    assert r_loop.ir_obstacle is True


def test_interactive_command_parser():
    cur = RadarReading(PRESENCE_NONE, 0, DIR_NONE, False)

    cur, _, quit_flag = parse_interactive_command("2", cur)
    assert not quit_flag
    assert cur.presence_state == PRESENCE_MOVING
    assert cur.movement_energy >= 15

    cur, _, _ = parse_interactive_command("e 82", cur)
    assert cur.movement_energy == 82

    cur, _, _ = parse_interactive_command("d approach", cur)
    assert cur.direction == DIR_APPROACHING

    cur, _, _ = parse_interactive_command("d away", cur)
    assert cur.direction == DIR_MOVING_AWAY

    cur, _, _ = parse_interactive_command("ir", cur)
    assert cur.ir_obstacle is True

    cur, _, _ = parse_interactive_command("ir 0", cur)
    assert cur.ir_obstacle is False

    cur, _, _ = parse_interactive_command("1", cur)
    assert cur.presence_state == PRESENCE_STATIC

    cur, _, _ = parse_interactive_command("0", cur)
    assert cur.presence_state == PRESENCE_NONE
    assert cur.movement_energy == 0

    cur, _, _ = parse_interactive_command("set 2 64 1 true", cur)
    assert cur == RadarReading(PRESENCE_MOVING, 64, DIR_APPROACHING, True)

    _, status_msg, _ = parse_interactive_command("s", cur)
    assert "presence=2" in status_msg

    _, help_msg, _ = parse_interactive_command("h", cur)
    assert "Commands:" in help_msg

    same, bad_msg, _ = parse_interactive_command("e 150", cur)
    assert same == cur
    assert "between 0 and 100" in bad_msg

    same2, unk_msg, _ = parse_interactive_command("foobar", cur)
    assert same2 == cur
    assert "Unknown" in unk_msg

    _, _, quit_now = parse_interactive_command("q", cur)
    assert quit_now is True


def test_launch_file_syntax_and_description_generation(monkeypatch):
    launch_path = Path(__file__).resolve().parents[1] / "launch" / "sim_guard.launch.py"
    source = launch_path.read_text(encoding="utf-8")
    ast.parse(source)

    # Stub ROS launch modules so the launch file structure is tested regardless of host asyncio version
    ament_mod = types.ModuleType("ament_index_python")
    ament_pkg_mod = types.ModuleType("ament_index_python.packages")
    ament_pkg_mod.get_package_share_directory = lambda pkg: f"/tmp/{pkg}"
    ament_mod.packages = ament_pkg_mod

    launch_mod = types.ModuleType("launch")
    launch_actions_mod = types.ModuleType("launch.actions")
    launch_cond_mod = types.ModuleType("launch.conditions")
    launch_subst_mod = types.ModuleType("launch.substitutions")

    class _LaunchDescription:
        def __init__(self, entities):
            self.entities = entities

    class _DeclareLaunchArgument:
        def __init__(self, name, **kwargs):
            self.name = name
            self.kwargs = kwargs

    class _IfCondition:
        def __init__(self, predicate):
            self.predicate = predicate

    class _LaunchConfiguration:
        def __init__(self, variable_name):
            self.variable_name = variable_name

    launch_mod.LaunchDescription = _LaunchDescription
    launch_actions_mod.DeclareLaunchArgument = _DeclareLaunchArgument
    launch_cond_mod.IfCondition = _IfCondition
    launch_subst_mod.LaunchConfiguration = _LaunchConfiguration

    launch_ros_mod = types.ModuleType("launch_ros")
    launch_ros_actions_mod = types.ModuleType("launch_ros.actions")
    launch_ros_param_mod = types.ModuleType("launch_ros.parameter_descriptions")

    class _Node:
        def __init__(
            self,
            *,
            package,
            executable=None,
            name=None,
            parameters=None,
            arguments=None,
            condition=None,
            output="screen",
        ):
            self.package = package
            self.executable = executable
            self.name = name
            self.parameters = parameters
            self.arguments = arguments
            self.condition = condition
            self.output = output

    class _ParameterValue:
        def __init__(self, value, value_type=None):
            self.value = value
            self.value_type = value_type

    launch_ros_actions_mod.Node = _Node
    launch_ros_param_mod.ParameterValue = _ParameterValue

    for mod_name, mod_obj in {
        "ament_index_python": ament_mod,
        "ament_index_python.packages": ament_pkg_mod,
        "launch": launch_mod,
        "launch.actions": launch_actions_mod,
        "launch.conditions": launch_cond_mod,
        "launch.substitutions": launch_subst_mod,
        "launch_ros": launch_ros_mod,
        "launch_ros.actions": launch_ros_actions_mod,
        "launch_ros.parameter_descriptions": launch_ros_param_mod,
    }.items():
        monkeypatch.setitem(sys.modules, mod_name, mod_obj)

    spec = importlib.util.spec_from_file_location("sim_guard_launch", launch_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()

    nodes = [e for e in ld.entities if isinstance(e, _Node)]
    assert [n.executable for n in nodes] == [
        "smart_guard_node",
        "radar_simulator_node",
        "rviz2",
    ]
