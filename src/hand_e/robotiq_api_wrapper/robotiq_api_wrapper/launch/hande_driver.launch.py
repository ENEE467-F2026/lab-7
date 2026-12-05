# Runs the AGH-CEAI Hand-E ros2_control driver in the /hande namespace, next to the UR driver
# (both stacks would otherwise use /controller_manager and /robot_description).
# Talks Modbus RTU to the gripper through the UR "RS-485 daemon" URCap (TCP 54321) via socat.
# Also starts hande_grip_bridge, which serves the lab's /robotiq_grip_action (0..255) on top of it.
# Usage: ros2 launch robotiq_api_wrapper hande_driver.launch.py [use_fake_hardware:=true]
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile

ARGS = {
    "use_fake_hardware": "false",
    "create_socat_tty": "true",
    "tty_port": "/tmp/ttyHandE",
    "socat_ip_address": "192.168.77.22",
    "socat_port": "54321",
    "frequency_hz": "10",
}
NS = "hande"


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    urdf_path = os.path.join(get_package_share_directory("robotiq_hande_description"),
                             "urdf", "robotiq_hande_gripper.urdf.xacro")
    urdf = xacro.process_file(urdf_path, mappings=a).toxml()
    # The course copy comments out the parent link; add it back so the URDF is a valid tree
    # rooted at tool0 (TF then attaches to the UR's tool0).
    if '<link name="tool0"' not in urdf:
        urdf = urdf.replace("<link ", '<link name="tool0"/>\n  <link ', 1)
    ctrl_yaml = ParameterFile(os.path.join(get_package_share_directory("robotiq_hande_driver"),
                              "bringup", "config", "hande_controller.yaml"), allow_substs=True)
    cm = f"/{NS}/controller_manager"
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=NS,
             parameters=[{"robot_description": urdf}], output="both"),
        Node(package="controller_manager", executable="ros2_control_node", namespace=NS,
             parameters=[ctrl_yaml],
             remappings=[("~/robot_description", f"/{NS}/robot_description")], output="both"),
        Node(package="controller_manager", executable="spawner", namespace=NS,
             arguments=["joint_state_broadcaster", "-c", cm]),
        Node(package="controller_manager", executable="spawner", namespace=NS,
             arguments=["gripper_action_controller", "-c", cm]),
        Node(package="robotiq_api_wrapper", executable="hande_grip_bridge", output="screen",
             condition=IfCondition(LaunchConfiguration("launch_bridge"))),
    ]


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
    decl.append(DeclareLaunchArgument("launch_bridge", default_value="true"))
    decl.append(DeclareLaunchArgument("tf_prefix", default_value=""))  # used by hande_controller.yaml
    return LaunchDescription(decl + [OpaqueFunction(function=setup)])
