"""Start a car-drone Gazebo world + the ROS 2 bridge.

  ros2 launch car_drone_sim sim.launch.py                      # world robot, GUI, all topics
  ros2 launch car_drone_sim sim.launch.py world:=apartment
  ros2 launch car_drone_sim sim.launch.py world:=flight gui:=false cameras:=false

Arguments
  world    robot | flight | apartment | joint_test | sensor_test | lift_test | altitude_test
  gui      true = Gazebo window, false = server only (headless rendering, sensors still work)
  paused   true = start paused (press Play), default false
  bridge   false = only Gazebo, no ROS topics
  cameras  false = do not bridge D435i image/depth/points (saves CPU)

The worlds come from src/car_drone_joint_test (next to this package); edit robot_params.json
and run `python3 build.py worlds` there as before. Set CAR_DRONE_DIR to use another copy.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "car_drone_sim"


def truthy(v):
    return str(v).lower() in ("1", "true", "yes", "on")


def project_dir(share):
    env = os.environ.get("CAR_DRONE_DIR")
    if env:
        return env
    with open(os.path.join(share, "project_dir.txt")) as f:
        return f.read().strip()


def setup(context):
    share = get_package_share_directory(PKG)
    proj = project_dir(share)
    world = LaunchConfiguration("world").perform(context).removesuffix(".sdf")
    gui = truthy(LaunchConfiguration("gui").perform(context))
    paused = truthy(LaunchConfiguration("paused").perform(context))
    bridge = truthy(LaunchConfiguration("bridge").perform(context))
    cameras = truthy(LaunchConfiguration("cameras").perform(context))

    world_file = os.path.join(proj, "worlds", f"{world}.sdf")
    if not os.path.isfile(world_file):
        have = sorted(f[:-4] for f in os.listdir(os.path.join(proj, "worlds")) if f.endswith(".sdf"))
        raise RuntimeError(f"Unknown world '{world}' (looked in {proj}/worlds). Available: {', '.join(have)}")

    def path_with(var, *dirs):
        old = os.environ.get(var, "")
        return ":".join(list(dirs) + ([old] if old else []))

    actions = [
        LogInfo(msg=f"car_drone_sim: world {world_file}"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               path_with("GZ_SIM_RESOURCE_PATH", proj,
                                         os.path.normpath(os.path.join(proj, "..", "apartment_env")))),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",
                               path_with("GZ_SIM_SYSTEM_PLUGIN_PATH", os.path.join(proj, "plugins", "build"))),
    ]

    cmd = ["gz", "sim"]
    if not paused:
        cmd.append("-r")
    if not gui:
        cmd += ["-s", "--headless-rendering"]
    cmd.append(world_file)
    gz = ExecuteProcess(cmd=cmd, output="screen", name="gz_sim")
    actions += [gz, RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[Shutdown()]))]

    if bridge:
        with open(os.path.join(share, "config", "bridge.yaml")) as f:
            entries = yaml.safe_load(f)
        topics = []
        for e in entries:
            if e.pop("camera", False) and not cameras:
                continue
            topics.append(e)
        topics.append({"ros_topic_name": "/clock", "gz_topic_name": f"/world/{world}/clock",
                       "ros_type_name": "rosgraph_msgs/msg/Clock", "gz_type_name": "gz.msgs.Clock",
                       "direction": "GZ_TO_ROS"})
        cfg = os.path.join(tempfile.gettempdir(), f"car_drone_bridge_{world}.yaml")
        with open(cfg, "w") as f:
            yaml.safe_dump(topics, f, sort_keys=False)
        actions += [
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="car_drone_bridge",
                 output="screen", parameters=[{"config_file": cfg, "use_sim_time": True}]),
            Node(package=PKG, executable="fc_bridge.py", name="car_drone_fc_bridge",
                 output="screen", parameters=[{"use_sim_time": True}]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="robot", description="world name in worlds/"),
        DeclareLaunchArgument("gui", default_value="true", description="show the Gazebo window"),
        DeclareLaunchArgument("paused", default_value="false", description="start paused"),
        DeclareLaunchArgument("bridge", default_value="true", description="bridge topics to ROS 2"),
        DeclareLaunchArgument("cameras", default_value="true", description="bridge D435i image/depth/points"),
        OpaqueFunction(function=setup),
    ])
