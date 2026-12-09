from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import (
    AndSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    OrSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    rviz = LaunchConfiguration("rviz")
    world = LaunchConfiguration("world")
    model = LaunchConfiguration("model")
    bringup = FindPackageShare("turtlebot4_gz_bringup")
    navigation = OrSubstitution(
        LaunchConfiguration("nav2", default="false"),
        OrSubstitution(
            LaunchConfiguration("slam", default="false"),
            LaunchConfiguration("localization", default="false"),
        ),
    )
    gazebo_launch = PathJoinSubstitution([
        FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py",
    ])
    robot_launch = PathJoinSubstitution([bringup, "launch", "turtlebot4_spawn.launch.py"])
    gui_config = PathJoinSubstitution([bringup, "gui", model, "gui.config"])
    sim_rviz_config = Path(__file__).resolve().parents[1] / "config" / "turtlebot4-sim.rviz"

    world_clock = ["/world/", world, "/clock"]
    wait_for_clock = ExecuteProcess(
        cmd=[
            "bash", "-c",
            'until gz topic -e -t "$1" -d 2 | grep -q "^sim {"; do sleep 1; done',
            "wait-for-gazebo-clock", world_clock,
        ],
        output="log",
    )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        arguments=[[*world_clock, "@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]],
        remappings=[(world_clock, "/clock")],
        output="screen",
    )

    def start_clock_bridge(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            get_logger("turtlebot4_sim").error("Failed to read the Gazebo world clock.")
            return []
        return [clock_bridge]

    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz", default_value="false", choices=["true", "false"], description="Start RViz.",
        ),
        DeclareLaunchArgument("world", default_value="maze", description="Gazebo world."),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([
                FindPackageShare("turtlebot4_navigation"), "maps", [world, ".yaml"],
            ]),
            description="Path to the occupancy map YAML used for localization.",
        ),
        DeclareLaunchArgument("model", default_value="standard", choices=["standard", "lite"]),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", [
            PathJoinSubstitution([bringup, "worlds"]),
            ":",
            PathJoinSubstitution([FindPackageShare("irobot_create_gz_bringup"), "worlds"]),
            ":",
            PathJoinSubstitution([FindPackagePrefix("turtlebot4_description"), "share"]),
            ":",
            PathJoinSubstitution([FindPackagePrefix("irobot_create_description"), "share"]),
        ]),
        SetEnvironmentVariable("GZ_GUI_PLUGIN_PATH", [
            PathJoinSubstitution([FindPackageShare("turtlebot4_gz_gui_plugins"), "lib"]),
            ":",
            PathJoinSubstitution([FindPackageShare("irobot_create_gz_plugins"), "lib"]),
        ]),
        RegisterEventHandler(OnProcessExit(target_action=wait_for_clock, on_exit=start_clock_bridge)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={"gz_args": [world, ".sdf -r -v 4 --gui-config ", gui_config]}.items(),
        ),
        # Subscribe after the chosen world advertises its clock.
        wait_for_clock,
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            namespace=LaunchConfiguration("namespace", default=""),
            arguments=["-d", str(sim_rviz_config)],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time", default="true")}],
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
            condition=IfCondition(AndSubstitution(rviz, NotSubstitution(navigation))),
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={"rviz": AndSubstitution(rviz, navigation)}.items(),
        ),
    ])
