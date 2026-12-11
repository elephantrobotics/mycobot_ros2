"""Shared Pro450 environment: Gazebo, MoveIt and real-pose tracking."""
import os
import logging
import re
import uuid
import sys
import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory, get_package_prefix
sys.path.insert(0, os.path.join(get_package_prefix("mycobotpro450_gazeboros2"), "lib", "mycobotpro450_gazeboros2"))
from pro450_configuration import build_moveit_config, controller_config
from pro450_configuration import controllers as profile_controllers


CONTROLLER_MANAGER_TIMEOUT = "30"
DEFAULT_REAL_SNAPSHOT_FILE = "/tmp/mycobotpro450_real_initial_positions.yaml"


class GazeboMulticastLogFilter(logging.Filter):
    """Normalize multicast failures without changing their reporting cadence."""
    # Discovery writes the prefix and strerror separately. Concurrent writers
    # can interleave them or leave a prefix/error on its own line.
    message = re.compile(
        r"Exception sending a multicast message:[ \t]*"
        r"|No such device|Network is unreachable"
        r"|\u6ca1\u6709\u90a3\u4e2a\u8bbe\u5907"
        r"|\u6ca1\u6709\u8fd9\u4e2a\u8bbe\u5907"
        r"|\u7f51\u7edc\u4e0d\u53ef\u8fbe"
    )

    def filter(self, record):
        text = record.getMessage()
        lines = []
        for line in text.splitlines():
            prefix = re.match(r"^\[gz(?:server|client)-\d+\]\s*", line)
            content = line[prefix.end():] if prefix else line
            if self.message.search(content):
                remainder = self.message.sub("", content).strip()
                content = (
                    "Network device unavailable: Gazebo multicast discovery "
                    "could not send data."
                )
                if remainder:
                    content += " " + remainder
                line = (prefix.group() if prefix else "") + content
            if content.strip():
                lines.append(line)
        if not lines:
            return False
        record.msg = "\n".join(lines)
        record.args = ()
        return True


def filter_gazebo_multicast_logs(event, context):
    name = event.process_name
    if re.fullmatch(r"gz(?:server|client)-\d+", name):
        for stream in ("stdout", "stderr"):
            logger = logging.getLogger(f"{name}-{stream}")
            if not any(isinstance(f, GazeboMulticastLogFilter) for f in logger.filters):
                logger.addFilter(GazeboMulticastLogFilter())
    return []


CONTROLLERS = [
    "arm_controller",
    "joint_state_broadcaster",
    "pro_gripper_controller",
]


def use_current_planning_start(moveit_config):
    """Resolve RViz's cached query start before all existing request adapters."""
    adapter = "pro450_gazebo/UseCurrentStartState"
    for pipeline in moveit_config.planning_pipelines["planning_pipelines"]:
        config = moveit_config.planning_pipelines[pipeline]
        existing = config.get("request_adapters", "").split()
        config["request_adapters"] = " ".join(
            [adapter] + [name for name in existing if name != adapter])
    return moveit_config


def controller_spawner(*, inactive=False, with_gripper=True):
    arguments = [
        *profile_controllers(with_gripper),
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        CONTROLLER_MANAGER_TIMEOUT,
    ]
    if inactive:
        arguments.append("--inactive")
    else:
        arguments.append("--activate-as-group")
    return Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_pro450_controllers",
        output="screen",
        arguments=arguments,
    )


def continue_after_success(completed_name, next_actions):
    """Start next_actions only when the completed process exited successfully."""
    if not isinstance(next_actions, (list, tuple)):
        next_actions = [next_actions]

    def on_exit(event, _context):
        if event.returncode == 0:
            return list(next_actions)
        reason = (
            f"Failed to complete {completed_name}: process exited "
            f"with code {event.returncode}."
        )
        return [
            LogInfo(msg=f"ERROR: {reason}"),
            EmitEvent(event=Shutdown(reason=reason)),
        ]

    return on_exit


def build_simulation_stack(
    moveit_config,
    initial_positions_file,
    pause_gazebo,
    coordinated_start,
    control_mode,
    session_id="",
    with_gripper=True,
    controller_file="",
    urdf_profile="v1",
):
    """Build one isolated Pro450 Gazebo stack for the selected environment."""
    gazebo_robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    FindExecutable(name="xacro"),
                    " ",
                    PathJoinSubstitution(
                        [
                            FindPackageShare("mycobotpro450_gazeboros2"),
                            "config",
                            "firefighter.urdf.xacro",
                        ]
                    ),
                    " initial_positions_file:=",
                    initial_positions_file,
                    " collision_mesh_dir:=collision_gazebo",
                    " gazebo_contact_response:=", "false" if control_mode == "real" else "true",
                    " with_gripper:=", "true" if with_gripper else "false",
                    " urdf:=", urdf_profile,
                    " controller_config_file:=", controller_file,
                ]
            ),
            value_type=str,
        )
    }

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )
    gazebo_description_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="gazebo_spawn",
        name="robot_description_publisher",
        output="screen",
        parameters=[
            gazebo_robot_description,
            {"use_sim_time": True, "frame_prefix": "gazebo_spawn_unused/"},
        ],
        remappings=[
            ("/joint_states", "/gazebo_spawn/joint_states_unused"),
            ("/tf", "/gazebo_spawn/tf_unused"),
            ("/tf_static", "/gazebo_spawn/tf_static_unused"),
        ],
    )

    gazebo_ros_share = get_package_share_directory("gazebo_ros")
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={"pause": pause_gazebo, "gui": LaunchConfiguration("gazebo_gui")}.items(),
    )
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic",
            "/gazebo_spawn/robot_description",
            "-entity",
            "mycobotpro450",
        ],
        output="screen",
    )

    controllers = controller_spawner(inactive=coordinated_start, with_gripper=with_gripper)
    controller_activator = Node(
        package="mycobotpro450_gazeboros2",
        executable="activate_gazebo_controllers.py",
        name="pro450_controller_activation_coordinator",
        output="screen",
        parameters=[{"controllers": profile_controllers(with_gripper)}],
    )
    pose_verifier = Node(
        package="mycobotpro450_gazeboros2",
        executable="verify_initial_pose.py",
        name="pro450_initial_pose_verifier",
        output="screen",
        parameters=[
            {
                "expected_file": ParameterValue(
                    initial_positions_file, value_type=str
                ),
                "tolerance_rad": ParameterValue(LaunchConfiguration("initial_pose_tolerance_rad"), value_type=float),
                "timeout_sec": ParameterValue(LaunchConfiguration("initial_pose_timeout_sec"), value_type=float),
                "unpause_before_verify": False,
                "with_gripper": with_gripper,
                "urdf": urdf_profile,
            }
        ],
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
    )
    environment_ready = Node(
        package="mycobotpro450_gazeboros2",
        executable="pro450_environment_state.py",
        name="pro450_environment_ready",
        arguments=["--announce-ready"],
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "environment": control_mode,
            "with_gripper": with_gripper,
            "urdf": urdf_profile,
            "session_id": session_id,
        }],
    )

    if coordinated_start:
        after_controller_setup = RegisterEventHandler(
            OnProcessExit(
                target_action=controllers,
                on_exit=continue_after_success(
                    "inactive Pro450 controller configuration",
                    controller_activator,
                ),
            )
        )
        after_controller_activation = RegisterEventHandler(
            OnProcessExit(
                target_action=controller_activator,
                on_exit=continue_after_success(
                    "coordinated Pro450 controller activation",
                    pose_verifier,
                ),
            )
        )
        expose_tools = RegisterEventHandler(
            OnProcessExit(
                target_action=pose_verifier,
                on_exit=continue_after_success(
                    "Pro450 initial-pose verification",
                    [move_group, environment_ready],
                ),
            )
        )
        lifecycle_handlers = [
            after_controller_setup,
            after_controller_activation,
            expose_tools,
        ]
    else:
        # Normal simulation is intentionally not guarded by the real-pose
        # fail-closed verifier.  The single spawner waits for Gazebo's
        # controller manager and activates every controller in one update.
        expose_tools = RegisterEventHandler(
            OnProcessExit(
                target_action=controllers,
                on_exit=continue_after_success(
                    "grouped Pro450 controller activation",
                    [move_group, environment_ready],
                ),
            )
        )
        lifecycle_handlers = [expose_tools]

    return [
        RegisterEventHandler(OnProcessStart(on_start=filter_gazebo_multicast_logs)),
        Node(package='mycobotpro450_gazeboros2', executable='pro450_collision_scene.py',
             output='screen', parameters=[{'use_sim_time': False, 'urdf': urdf_profile}]),
        rsp,
        gazebo_description_publisher,
        gazebo,
        spawn_entity,
        *lifecycle_handlers,
        controllers,
    ]


def _build_environment(context):
    urdf_profile = LaunchConfiguration("urdf").perform(context)
    with_gripper = LaunchConfiguration("with_gripper").perform(context) == "true"
    allow_collision = LaunchConfiguration("allow_collision").perform(context) == "true"
    if allow_collision and LaunchConfiguration("environment", default="simulation").perform(context) != "real":
        raise RuntimeError("allow_collision is supported only with environment:=real")
    temporary = tempfile.TemporaryDirectory(prefix="pro450_environment_")
    directory = temporary.name
    controller_file = os.path.join(directory, "controllers.yaml")
    source = os.path.join(get_package_share_directory("mycobotpro450_gazeboros2"), "config", "ros2_controllers.yaml")
    with open(source) as stream:
        config = controller_config(yaml.safe_load(stream), with_gripper)
    with open(controller_file, "w") as stream:
        yaml.safe_dump(config, stream)
    def cleanup(event, context):
        temporary.cleanup()
        return []
    session_id = uuid.uuid4().hex
    original_collision = LaunchConfiguration("moveit_collision_mesh").perform(context) == "original"
    moveit_config = use_current_planning_start(
        build_moveit_config(with_gripper, urdf_profile, original_collision=original_collision)
    )
    environment = LaunchConfiguration("environment")
    real_snapshot_file = LaunchConfiguration("real_snapshot_file")
    default_initial_positions = os.path.join(
        get_package_share_directory("mycobotpro450_gazeboros2"),
        "config",
        "initial_positions.yaml",
    )

    simulation_stack = build_simulation_stack(
        moveit_config, default_initial_positions, "false", False,
        "simulation", session_id, with_gripper, controller_file, urdf_profile,
    )
    real_stack = build_simulation_stack(
        moveit_config, real_snapshot_file, "true", True,
        "real", session_id, with_gripper, controller_file, urdf_profile,
    )

    pose_gate = Node(
        package="mycobotpro450_gazeboros2",
        executable="pro450_pose_gate.py",
        name="pro450_pose_gate",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {
                "allow_collision": allow_collision,
                "output_file": ParameterValue(real_snapshot_file, value_type=str),
                "with_gripper": with_gripper,
                "urdf": urdf_profile,
                "timeout_sec": ParameterValue(LaunchConfiguration("real_snapshot_timeout_sec"), value_type=float),
            }
        ],
        condition=IfCondition(PythonExpression(["'", environment, "' == 'real'"])),
    )
    robot_bridge = Node(
        package='mycobotpro450_gazeboros2', executable='pro450_robot_bridge.py',
        output='screen', parameters=[{
            'use_sim_time': False, 'with_gripper': with_gripper,
            'allow_collision': allow_collision, 'urdf': urdf_profile,
        }],
        condition=IfCondition(PythonExpression(["'", environment, "' == 'real'"])),
    )
    start_real_stack_after_snapshot = RegisterEventHandler(
        OnProcessExit(
            target_action=pose_gate,
            on_exit=continue_after_success(
                "stable real-Pro450 pose acquisition", real_stack
            ),
        )
    )

    return [
            RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
            DeclareLaunchArgument(
                "environment",
                default_value="simulation",
                choices=["simulation", "real"],
                description="Pro450 environment: simulation or real-pose mirror.",
            ),
            DeclareLaunchArgument("gazebo_gui", default_value="true"),
            DeclareLaunchArgument(
                "real_snapshot_file",
                default_value=DEFAULT_REAL_SNAPSHOT_FILE,
                description="Temporary Pro450 pose file generated from read-only feedback.",
            ),
            DeclareLaunchArgument(
                "real_snapshot_timeout_sec",
                default_value="600.0",
                description="Maximum wait for an external stable Pro450 snapshot.",
            ),
            DeclareLaunchArgument(
                "initial_pose_tolerance_rad",
                default_value="0.01",
                description="Maximum Gazebo-vs-snapshot startup joint error.",
            ),
            DeclareLaunchArgument(
                "initial_pose_timeout_sec",
                default_value="20.0",
                description="Maximum wait for matching Gazebo joint feedback.",
            ),
            GroupAction(
                actions=simulation_stack,
                condition=IfCondition(
                    PythonExpression(["'", environment, "' == 'simulation'"])
                ),
            ),
            Node(
                package="mycobotpro450_gazeboros2",
                executable="pro450_environment_state.py",
                name="pro450_environment_state",
                output="screen",
                parameters=[{
                    "use_sim_time": False,
                    "environment": environment,
                    "session_id": session_id,
                    "with_gripper": with_gripper,
                    "allow_collision": allow_collision,
                    "urdf": urdf_profile,
                }],
            ),
            pose_gate,
            RegisterEventHandler(OnProcessExit(target_action=robot_bridge,
                on_exit=[EmitEvent(event=Shutdown(reason='Public robot bridge ended'))])),
            robot_bridge,
            start_real_stack_after_snapshot,
        ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("with_gripper", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_collision", default_value="false", choices=["true", "false"],
                              description="Real mode only: bypass project collision and ground checks."),
        DeclareLaunchArgument("urdf", default_value="v1", choices=["v1", "v2"],
                              description="Pro450 model structure: v1 (legacy) or v2 (new)."),
        DeclareLaunchArgument("moveit_collision_mesh", default_value="simplified",
                              choices=["simplified", "original"],
                              description="Select the v2 MoveIt collision mesh for comparison."),
        OpaqueFunction(function=_build_environment),
    ])
