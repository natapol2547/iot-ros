from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool)
    config = PathJoinSubstitution(
        [FindPackageShare("iot_robot_behavior"), "config", "person_follow.yaml"])
    # On another computer than the robot (the laptop), over Wi-Fi: JPEG images, and
    # active only while the robot's web page is in person mode
    remote = LaunchConfiguration("remote").perform(context).lower() == "true"
    follow_mode = "person" if remote else ""

    person_detector = Node(
        package="iot_robot_perception",
        executable="person_detector",
        parameters=[config, {
            "model_path": LaunchConfiguration("model_path"),
            "reid_model_path": LaunchConfiguration("reid_model_path"),
            "use_sim_time": use_sim_time,
            "compressed": remote,
            "follow_mode": follow_mode,
        }],
    )

    target_follower = Node(
        package="iot_robot_behavior",
        executable="target_follower",
        parameters=[config, {"use_sim_time": use_sim_time, "follow_mode": follow_mode}],
        remappings=[
            ("target", "/person/position"),
            ("cmd_vel", "/cmd_vel/follower"),
            ("gizmo_commands", "/gizmo_controller/commands"),
        ],
    )
    return [person_detector, target_follower]


def generate_launch_description():
    models = PathJoinSubstitution(
        [EnvironmentVariable("PIXI_PROJECT_ROOT"), "models"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "model_path", default_value=PathJoinSubstitution([models, "yolo26n-pose.onnx"])),
        DeclareLaunchArgument(
            "reid_model_path",
            default_value=PathJoinSubstitution([models, "osnet_x0_25_msmt17.onnx"])),
        DeclareLaunchArgument(
            "remote", default_value="false", choices=["true", "false"],
            description="Run on another computer than the robot: JPEG images over the "
                        "network, and follow only while the web page is in person mode "
                        "(the robot runs with remote_person:=true)"),
        OpaqueFunction(function=launch_setup),
    ])
