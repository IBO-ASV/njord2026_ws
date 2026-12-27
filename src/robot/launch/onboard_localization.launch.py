"""Shared Task1/Task2 continuous GLIM odom and optional GNSS map correction.
/fromLL remains in odom for existing Task1/Task2 route consumers.
The separate global navsat projector uses map, with private services.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as C, PathJoinSubstitution as P
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def include(name,args):
 return IncludeLaunchDescription(PythonLaunchDescriptionSource(P([FindPackageShare('robot'),'launch',name])),launch_arguments=args.items())
def generate_launch_description():
 sim=C('use_sim_time')
 common={'use_sim_time':sim,'frequency':10.0,'zero_altitude':True,'broadcast_utm_transform':False,'wait_for_datum':False,'use_odometry_yaw':False}
 home_file = Path(get_package_share_directory("mission_manager")) / "config" / "home.yaml"
 with home_file.open() as stream:
  home = yaml.safe_load(stream)["home"]
 # Keep map ENU. The requested home yaw is a goal orientation.
 map_projection = {**common, "wait_for_datum": True, "use_local_cartesian": True,
                   "datum": [home["latitude"], home["longitude"], 0.0]}
 heading=('imu','/localization/map_heading_imu');fix=('gps/fix','/sensor/vehicle_gnss/fix/raw')
 return LaunchDescription([
  DeclareLaunchArgument('use_sim_time',default_value='false'),
  DeclareLaunchArgument('pool_map_directory', default_value=str(Path.home() / 'campus_maps/sessions/siota_25m_20261227_104119/outputs/start_corner/rim_z0')),
  DeclareLaunchArgument('enable_gnss_map',default_value='true'),
  DeclareLaunchArgument('glim_acc_scale',default_value='1.0'),
  DeclareLaunchArgument('swap_gnss_antennas', default_value='true', choices=['true', 'false']),
  include('localization.launch.py', {
   'use_sim_time': sim, 'enable_glim': 'false', 'enable_local_ekf': 'false',
   'enable_global_ekf': 'false', 'enable_navsat_transform': 'false', 'enable_diagnostics': 'false',
   'swap_gnss_antennas': C('swap_gnss_antennas'),
  }),
  include('task2_glim_localization.launch.py', {
   'use_sim_time': sim, 'glim_acc_scale': C('glim_acc_scale'),
   'local_odom_topic': '/odometry/filtered/local', 'use_livox_mount_tf': 'true',
  }),
  GroupAction(condition=IfCondition(C('enable_gnss_map')),actions=[
   Node(package='robot', executable='pool_map_heading', output='screen', additional_env={'OPENBLAS_NUM_THREADS':'1'},
        parameters=[{'use_sim_time':sim,'map_directory':C('pool_map_directory')}]),
   Node(package='robot_localization',executable='ekf_node',name='ekf_onboard_map',parameters=[P([FindPackageShare('robot'),'config','ekf_onboard_map.yaml']),{'use_sim_time':sim}],remappings=[('odometry/filtered','/odometry/filtered/global')]),
   Node(package='robot_localization',executable='navsat_transform_node',name='navsat_map',parameters=[map_projection],
        arguments=['--ros-args', '--log-level', 'WARN'],
        remappings=[heading,fix,('odometry/filtered','/odometry/filtered/global'),('odometry/gps','/localization/gnss_map'),('fromLL','/localization/map/fromLL'),('toLL','/localization/map/toLL'),('datum','/localization/map/datum'),('setUTMZone','/localization/map/setUTMZone')]),
   Node(package='robot_localization',executable='navsat_transform_node',name='navsat_routes_odom',parameters=[common],
        arguments=['--ros-args', '--log-level', 'WARN'],
        remappings=[heading,fix,('odometry/filtered','/odometry/filtered/local'),('odometry/gps','/localization/gnss_odom_projection')]),
  ])
 ])
