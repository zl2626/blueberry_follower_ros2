from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("blueberry_follower")
    default_model = PathJoinSubstitution([package_share, "weights", "best.pt"])

    launch_arguments = [
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("model_path", default_value=default_model),
        DeclareLaunchArgument("device", default_value="cpu"),
        DeclareLaunchArgument("confidence_threshold", default_value="0.45"),
        DeclareLaunchArgument("desired_distance", default_value="0.8"),
        DeclareLaunchArgument("stop_distance", default_value="0.45"),
        DeclareLaunchArgument("max_linear_speed", default_value="0.18"),
        DeclareLaunchArgument("max_angular_speed", default_value="0.6"),
    ]

    node = Node(
        package="blueberry_follower",
        executable="blueberry_follower_node",
        name="blueberry_follower_node",
        output="screen",
        parameters=[
            {
                "image_topic": LaunchConfiguration("image_topic"),
                "scan_topic": LaunchConfiguration("scan_topic"),
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                "model_path": LaunchConfiguration("model_path"),
                "device": LaunchConfiguration("device"),
                "confidence_threshold": ParameterValue(
                    LaunchConfiguration("confidence_threshold"), value_type=float
                ),
                "desired_distance": ParameterValue(LaunchConfiguration("desired_distance"), value_type=float),
                "stop_distance": ParameterValue(LaunchConfiguration("stop_distance"), value_type=float),
                "max_linear_speed": ParameterValue(LaunchConfiguration("max_linear_speed"), value_type=float),
                "max_angular_speed": ParameterValue(LaunchConfiguration("max_angular_speed"), value_type=float),
            }
        ],
    )

    return LaunchDescription([*launch_arguments, node])
