"""
JD Protocol ROS2 — launch board_node or jd_rc_node
"""
import glob
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_device():
    for pat in ["lhyauwd_JD_ROBOTICS*", "Alliance_RoboMaster*"]:
        found = glob.glob(f"/dev/serial/by-id/usb-{pat}")
        if found: return found[0]
    acm = glob.glob("/dev/ttyACM*")
    if acm: return acm[0]
    return "/dev/ttyACM0"


def generate_launch_description():
    device = find_device()
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value=device),
        DeclareLaunchArgument('node', default_value='board'),
        Node(
            package='jd_rc',
            executable='board_node',
            name='jd_board',
            output='screen',
            parameters=[{'device': LaunchConfiguration('device')}],
        ),
    ])
