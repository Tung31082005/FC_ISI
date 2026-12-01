"""ROS 2 launch: Pixhawk IMU (replaces xsens_mti_node) + VIO -> PC Ethernet bridge.

    ros2 launch pixhawk_imu_vio.launch.py pc_host:=192.168.10.1 rate_hz:=200

Start your VIO separately (unchanged): it keeps subscribing to /imu/data.
Requires PYTHONPATH to contain companion/jetson (see docs/JETSON_PIXHAWK_IMU_VIO.md).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    port = LaunchConfiguration("port")
    rate = LaunchConfiguration("rate_hz")
    pc_host = LaunchConfiguration("pc_host")
    odom = LaunchConfiguration("odom_topic")
    points = LaunchConfiguration("points_topic")
    margin = LaunchConfiguration("margin_topic")
    image = LaunchConfiguration("image_topic")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/pixhawk_imu"),
        DeclareLaunchArgument("rate_hz", default_value="200"),
        DeclareLaunchArgument("pc_host", default_value="192.168.10.1"),
        DeclareLaunchArgument("odom_topic", default_value="/vins_estimator/odometry"),
        DeclareLaunchArgument("points_topic", default_value="/vins_estimator/point_cloud"),
        DeclareLaunchArgument("margin_topic", default_value="/vins_estimator/margin_cloud"),
        DeclareLaunchArgument("image_topic", default_value="/vins_estimator/image_track"),
        ExecuteProcess(cmd=["python3", "-m", "pixhawk_imu.ros2_node", "--ros-args",
                            "-p", ["port:=", port], "-p", ["rate_hz:=", rate]], output="screen"),
        ExecuteProcess(cmd=["python3", "-m", "vio_link.ros2_bridge", "--ros-args",
                            "-p", ["pc_host:=", pc_host], "-p", ["odom_topic:=", odom],
                            "-p", ["points_topic:=", points], "-p", ["margin_topic:=", margin],
                            "-p", ["image_topic:=", image]], output="screen"),
    ])
