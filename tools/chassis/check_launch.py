"""Expand Jazzy launch arguments without starting any ROS processes."""
import os
from pathlib import Path
from unittest.mock import patch

import ament_index_python.packages as packages

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, LoadComposableNodes
from launch_ros.utilities import evaluate_parameters
import yaml


def expand(entry, composition):
    context = LaunchContext()
    context.launch_configurations.update(use_easynav="true", use_composition=composition)
    launch_dir = get_package_share_path("pb2025_nav_bringup") / "launch"
    root = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_dir / entry)))
    nodes = {}

    def collect(node, ctx):
        exe = node.node_executable
        if exe == "fake_vel_transform_node":
            raise RuntimeError("Nav2 velocity transform is active")
        if exe not in ("system_main", "twist_mux", "chassis_velocity_output.py",
                       "autopilot_server_node", "tunnel_nav_node"):
            return
        assert exe not in nodes, exe
        params = evaluate_parameters(ctx, node._Node__parameters)
        if exe == "autopilot_server_node":
            params = [yaml.safe_load(Path(params[0]).read_text()), *params[1:]]
        remaps = {perform_substitutions(ctx, k): perform_substitutions(ctx, v)
                  for k, v in node._Node__remappings}
        nodes[exe] = params, remaps

    # Only traverse the velocity path. Localization and decision nodes are out of scope.
    original = packages.get_package_share_directory

    def resolve(name):
        if name == "decision_maker":
            return str(Path(os.environ.get("NAVATRM", "~/workspace_tunnel/navATRM")).expanduser()
                       / "src" / name)
        return original(name)

    def visit(entity):
        if isinstance(entity, IncludeLaunchDescription):
            name = Path(entity.launch_description_source.location).name
            if any(skip in name for skip in ("decision_maker", "localization", "slam_launch")):
                return
        for child in entity.visit(context) or ():
            visit(child)

    def inspect_components(action, ctx):
        for desc in action._LoadComposableNodes__composable_node_descriptions:
            assert perform_substitutions(ctx, desc.package) != "fake_vel_transform"

    with (patch.object(packages, "get_package_share_directory", resolve),
          patch.object(Node, "execute", collect),
          patch.object(ExecuteProcess, "execute", side_effect=RuntimeError("Unexpected process")),
          patch.object(LoadComposableNodes, "execute", inspect_components)):
        visit(root)
    return nodes


def check():
    for entry, frame, composition in (
        ("rm_navigation_reality_launch.py", "chassis", "True"),
        ("rm_navigation_reality_launch.py", "chassis", "False"),
        ("navigation_launch.py", "gimbal_yaw", "False"),
    ):
        nodes = expand(entry, composition)
        params, remaps = nodes["system_main"]
        assert remaps["cmd_vel"] == "cmd_vel_nav"
        config = yaml.safe_load(Path(params[0]).read_text())
        assert config["/**/system_node"]["ros__parameters"]["robot_frame"] == "chassis"
        assert config["/**/controller_node"]["ros__parameters"]["use_cmd_vel_stamped"] is False
        assert config["/**/controller_node"]["ros__parameters"]["omni"]["max_lateral_vel"] > 0
        tdt_path = nodes["tunnel_nav_node"][0][0]
        assert tdt_path.name == "tunnel_nav.param.yaml"
        tdt = yaml.safe_load(tdt_path.read_text())["/**/tunnel_nav"]["ros__parameters"]
        assert tdt["base_frame"] == "chassis" and tdt["cmd_vel_topic"] == "cmd_vel_tunnel"
        params, remaps = nodes["twist_mux"]
        mux = yaml.safe_load(Path(params[0]).read_text())["/**/twist_mux"]["ros__parameters"]
        assert not mux["use_stamped"] and remaps["cmd_vel_out"] == "cmd_vel_selected"
        assert mux["topics"]["tunnel"]["topic"] == "cmd_vel_tunnel"
        assert mux["topics"]["nav"]["topic"] == "cmd_vel_nav"
        assert mux["topics"]["tunnel"]["priority"] > mux["topics"]["nav"]["priority"]
        assert nodes["chassis_velocity_output.py"][0][-1]["driver_frame"] == frame
        if frame == "chassis":
            params, _ = nodes["autopilot_server_node"]
            assert params[-1]["easynav_chassis"] is True
            server = params[0]["autopilot_server"]["ros__parameters"]
            assert server["cmd_vel_topic"] == "cmd_vel"
        print("PASS", entry, frame, "composition", composition)


if __name__ == "__main__":
    check()
