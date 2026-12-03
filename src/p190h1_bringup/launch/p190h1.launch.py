"""P190H1 関節を ros2_control で起動する。

  ros2 launch p190h1_bringup p190h1.launch.py                  # 模擬（実機に接続しない）
  ros2 launch p190h1_bringup p190h1.launch.py mock:=false model_dir:=/opt/p190h1/models \\
      hall_in_map:="..." hall_out_map:="..." gpio_heartbeat:=<番号> gpio_drv_en:=<番号> ...
  起動時に有効にするコントローラは controller:=position_controller | trajectory_controller | effort_controller
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

ARGS = {
    "mock": ("true", "true なら模擬（実機なし）"),
    "model_dir": ("/opt/p190h1/models", "FEA から当てはめたモデルファイルのフォルダ"),
    "hall_in_map": ("placeholder", "HALL_IN_0〜8 の基板と枠（例: \"C5 C6 C7 D0 ...\"）"),
    "hall_out_map": ("placeholder", "HALL_OUT_0〜20 の基板と枠"),
    "gpio_heartbeat": ("-1", "J12 32 番ピンの GPIO 線番号（gpioinfo で確認）"),
    "gpio_sync": ("-1", "J12 31 番ピンの GPIO 線番号"),
    "gpio_drv_en": ("-1", "J12 29 番ピンの GPIO 線番号"),
    "gpio_nfault": ("-1", "J12 33 番ピンの GPIO 線番号"),
    "controller": ("position_controller", "起動時に有効にするコントローラ"),
}
CONTROLLERS = ["position_controller", "trajectory_controller", "effort_controller"]


def _setup(context):
    xacro_file = PathJoinSubstitution([FindPackageShare("p190h1_description"), "urdf", "p190h1.urdf.xacro"])
    xacro_args = []
    for k in ARGS:
        if k != "controller":
            xacro_args += [" ", f"{k}:=\"", LaunchConfiguration(k), "\""]
    robot_description = {"robot_description": ParameterValue(Command(["xacro ", xacro_file] + xacro_args), value_type=str)}
    controllers = PathJoinSubstitution([FindPackageShare("p190h1_bringup"), "config", "controllers.yaml"])
    active = LaunchConfiguration("controller").perform(context)
    if active not in CONTROLLERS:
        raise RuntimeError(f"controller は {CONTROLLERS} のどれか")

    nodes = [
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[robot_description, controllers], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "-c", "/controller_manager"]),
    ]
    for c in CONTROLLERS:
        args = [c, "-c", "/controller_manager"]
        if c != active:
            args.append("--inactive")
        nodes.append(Node(package="controller_manager", executable="spawner", arguments=args))
    return nodes


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v[0], description=v[1]) for k, v in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_setup)])
