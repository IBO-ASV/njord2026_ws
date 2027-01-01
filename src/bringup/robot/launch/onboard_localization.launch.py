"""Shared Task1/Task2 continuous GLIM odom and optional GNSS map correction.
/fromLL remains in odom for existing Task1/Task2 route consumers.
The separate global navsat projector uses map, with private services.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as C, PathJoinSubstitution as P
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def include(name,args):
 return IncludeLaunchDescription(PythonLaunchDescriptionSource(P([FindPackageShare('robot'),'launch',name])),launch_arguments=args.items())
def generate_launch_description():
 sim=C('use_sim_time')
 lidar_mount_roll='0.0'
 common={'use_sim_time':sim,'frequency':10.0,'zero_altitude':True,'broadcast_utm_transform':False,'wait_for_datum':False,'use_odometry_yaw':False}
 # Task routes are expressed in the continuous local odom frame.  Its
 # navsat projector must still initialize when the dual-antenna heading is
 # temporarily unavailable; the local filter supplies the matching yaw.
 route_projection={**common,'use_odometry_yaw':True}
 heading=('imu','/localization/gnss_heading_imu');fix=('gps/fix','/sensor/vehicle_gnss/fix/raw')
 home_file = Path(get_package_share_directory("mission_manager")) / "config" / "home.yaml"
 with home_file.open() as stream:
  home = yaml.safe_load(stream)["home"]
 # Keep map ENU. The requested home yaw is a goal orientation.
 map_projection = {**common, "wait_for_datum": True, "use_local_cartesian": True,
                   "datum": [home["latitude"], home["longitude"], 0.0]}

 return LaunchDescription([
  DeclareLaunchArgument('use_sim_time',default_value='false'),
  DeclareLaunchArgument('tri_sensor_mount',default_value='false',choices=['true','false']),
  DeclareLaunchArgument('pool_map_directory', default_value=''),
  DeclareLaunchArgument('enable_gnss_map',default_value='true'),
  DeclareLaunchArgument('glim_acc_scale',default_value='1.0'),
  include('localization.launch.py',{'use_sim_time':sim,'tri_sensor_mount':C('tri_sensor_mount'),'lidar_mount_roll':lidar_mount_roll,'enable_glim':'false','enable_local_ekf':'false','enable_global_ekf':'false','enable_navsat_transform':'false','enable_diagnostics':'false'}),
  include('task2_glim_localization.launch.py',{'use_sim_time':sim,'glim_acc_scale':C('glim_acc_scale'),'lidar_mount_roll':lidar_mount_roll,'use_livox_mount_tf':C('tri_sensor_mount'),'local_odom_topic':'/odometry/filtered/local','glim_output_topic':'/odometry/filtered/local','direct_glim':'true','enable_local_ekf':'false'}),
  GroupAction(condition=IfCondition(C('enable_gnss_map')),actions=[
   Node(package='robot', executable='pool_map_heading', output='screen',
        condition=LaunchConfigurationNotEquals('pool_map_directory', ''),
        additional_env={'OPENBLAS_NUM_THREADS':'1'},
        parameters=[{'use_sim_time':sim,'map_directory':C('pool_map_directory')}]),
   Node(package='robot',executable='gnss_heading_imu',parameters=[{'use_sim_time':sim}, P([FindPackageShare('robot'),'config','gnss_map_covariance.yaml'])]),
   Node(package='robot_localization',executable='ekf_node',name='ekf_onboard_map',parameters=[P([FindPackageShare('robot'),'config','ekf_onboard_map.yaml']),{'use_sim_time':sim}],remappings=[('odometry/filtered','/odometry/filtered/global')]),
   Node(package='robot_localization',executable='navsat_transform_node',name='navsat_map',parameters=[map_projection],remappings=[heading,('gps/fix','/localization/gnss_fix_calibrated'),('odometry/filtered','/odometry/filtered/global'),('odometry/gps','/localization/gnss_map'),('fromLL','/localization/map/fromLL'),('toLL','/localization/map/toLL'),('datum','/localization/map/datum'),('setUTMZone','/localization/map/setUTMZone')]),
   Node(package='robot_localization',executable='navsat_transform_node',name='navsat_routes_odom',parameters=[route_projection],remappings=[heading,fix,('odometry/filtered','/odometry/filtered/local'),('odometry/gps','/localization/gnss_odom_projection')]),
  ])
 ])
