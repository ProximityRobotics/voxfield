import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
  pkg_share = get_package_share_directory("voxblox_ros")
  calib_yaml = os.path.join(pkg_share, "cfg", "calib", "lihra_calib.yaml")
  param_yaml = os.path.join(pkg_share, "cfg", "param", "lihra_param.yaml")
  rviz_config = os.path.join(pkg_share, "cfg", "rviz", "lihra.rviz")
  default_model = os.path.join(pkg_share, "cfg", "model", "camera.dae")

  use_sim_time = LaunchConfiguration("use_sim_time")
  play_bag = LaunchConfiguration("play_bag")
  speed = LaunchConfiguration("speed")
  bag_file = LaunchConfiguration("bag_file")
  process_every_nth_frame = LaunchConfiguration("process_every_nth_frame")
  robot_model_file = LaunchConfiguration("robot_model_file")

  declare_arguments = [
    DeclareLaunchArgument("use_sim_time", default_value="true"),
    DeclareLaunchArgument("play_bag", default_value="true"),
    DeclareLaunchArgument("speed", default_value="0.05"),
    DeclareLaunchArgument("process_every_nth_frame", default_value="1"),
    DeclareLaunchArgument(
        "bag_file",
        default_value="/home/robot/data/lihra/coexistence"),
    DeclareLaunchArgument("robot_model_file", default_value=default_model),
  ]

  rosbag_play = ExecuteProcess(
    condition=IfCondition(play_bag),
    cmd=["ros2", "bag", "play", bag_file, "--clock", "-r", speed],
    output="screen")

  voxfield_node = Node(
    package="voxblox_ros",
    executable="voxfield_server",
    name="voxblox_node",
    output="screen",
    arguments=["-alsologtostderr", "--"],
    remappings=[
        ("pointcloud", "/iv_points"),
    ],
    parameters=[
        calib_yaml,
        param_yaml,
        {
            "use_sim_time": use_sim_time,
            "robot_model_file": robot_model_file,
            "process_every_nth_frame": process_every_nth_frame,
        },
    ])
  
  dummy_transform_publisher_node = Node(
    package="voxblox_ros",
    executable="dummy_transform_publisher.py",
    name="dummy_transform_publisher_node",
    output="screen",
    remappings=[
        ("pointcloud", "/iv_points"),
    ],
    parameters=[
        param_yaml,
        {
            "use_sim_time": use_sim_time,
            "robot_model_file": robot_model_file,
            "process_every_nth_frame": process_every_nth_frame,
        },
    ])

  rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            name="rvizvisualisation",
            output="log",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}])

  return LaunchDescription(
    declare_arguments + [
      rosbag_play, 
      voxfield_node, 
      dummy_transform_publisher_node, 
      rviz_node
      ]
    )