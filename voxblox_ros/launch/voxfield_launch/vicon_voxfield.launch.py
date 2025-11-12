import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
  pkg_share = get_package_share_directory("voxblox_ros")
  calib_yaml = os.path.join(pkg_share, "cfg", "calib", "vicon_calib.yaml")
  param_yaml = os.path.join(pkg_share, "cfg", "param", "vicon_param.yaml")
  rviz_config = os.path.join(pkg_share, "cfg", "rviz", "vicon_10cm.rviz")
  default_model = os.path.join(pkg_share, "cfg", "model", "drone_x500.dae")

  use_sim_time = LaunchConfiguration("use_sim_time")
  play_bag = LaunchConfiguration("play_bag")
  bag_file = LaunchConfiguration("bag_file")
  robot_model_file = LaunchConfiguration("robot_model_file")

  declare_args = [
      DeclareLaunchArgument("use_sim_time", default_value="true"),
      DeclareLaunchArgument("play_bag", default_value="true"),
      DeclareLaunchArgument(
          "bag_file",
          default_value="/media/yuepan/SeagateNew/1_data/ViconRoom/voxfield_planning_test_xxx.bag"),
      DeclareLaunchArgument("robot_model_file", default_value=default_model),
  ]

  rosbag_play = ExecuteProcess(
      condition=IfCondition(play_bag),
      cmd=["ros2", "bag", "play", bag_file, "--clock", "-r", "1.0"],
      output="screen")

  voxfield_node = Node(
      package="voxblox_ros",
      executable="voxfield_server",
      name="voxblox_node",
      output="screen",
      arguments=["-alsologtostderr"],
      remappings=[
          ("pointcloud", "/camera/depth_registered/points"),
          ("transform", "/mavros/setpoint_position/local"),
      ],
      parameters=[
          calib_yaml,
          param_yaml,
          {
              "use_sim_time": use_sim_time,
              "robot_model_file": robot_model_file,
          },
      ])

  rviz_node = Node(
      package="rviz2",
      executable="rviz2",
      name="rvizvisualisation",
      output="log",
      arguments=["-d", rviz_config],
      parameters=[{"use_sim_time": use_sim_time}])

  return LaunchDescription(declare_args + [rosbag_play, voxfield_node, rviz_node])