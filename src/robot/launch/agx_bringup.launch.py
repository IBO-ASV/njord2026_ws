"""AGX vessel bringup for one onboard PC and a separate ground Jetson."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, filename, arguments=None, condition=None):
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), 'launch', filename])),
        launch_arguments=(arguments or {}).items(), condition=condition)])


def generate_launch_description():
    cfg = LaunchConfiguration
    um982 = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
    camera = '/dev/v4l/by-id/usb-Technologies__Inc._ZED_2i_OV0001-video-index0'
    defaults = {
        'enable_foxglove_bridge': 'true', 'foxglove_address': '0.0.0.0', 'foxglove_port': '8765',
        'task': 'task1', 'enable_glim': 'true', 'enable_task_perception': 'true',
        'use_sim_time': 'false', 'glim_acc_scale': '1.0',
        'enable_mid360': 'true',
        'lidar_model': 'auto',
        'enable_zed2i': str(Path(camera).exists()).lower(),
        'enable_um982': str(Path(um982).exists()).lower(),
        'enable_um982_rtk': 'true',
        'um982_port': um982,
        'bms_serial_port': ('/dev/serial/by-id/'
                            'usb-Espressif_USB_JTAG_serial_debug_unit_'
                            'E0:72:A1:1D:4B:14-if00'),
        'enable_thruster': 'true',
        'enable_bms': 'true', 'enable_alert_lamp': 'true',
        'enable_sbus': 'false',  # no SBUS XIAO is attached to this AGX
        'enable_back_cam': 'false', 'enable_nav2': 'false',
        'enable_critical_link': 'true',
        'ground_video_host': EnvironmentVariable('NJORD_GROUND_ADDRESS', default_value='192.168.1.1'),
        'camera_resolution':'VGA', 'camera_fps':'15',
        'enable_gpu_perception': PythonExpression(["'true' if '",cfg('task'),"' == 'task1' else 'false'"]),
    }
    core_args = {key: cfg(key) for key in (
        'enable_um982', 'enable_um982_rtk', 'swap_gnss_antennas', 'um982_port', 'bms_serial_port', 'enable_thruster', 'enable_bms',
        'enable_alert_lamp', 'enable_sbus', 'enable_back_cam', 'enable_nav2', 'use_sim_time')}
    core_args.update({'heading_topic': PythonExpression(["'/localization/map_heading' if '", cfg('enable_glim'), "' == 'true' else '/sensor/vehicle_gnss/compass/raw'"]),'enable_zenoh_bridge': 'false', 'enable_critical_link': 'false',
                      'enable_back_cam_ground_video': 'false',
                      'enable_back_cam_jpeg_ground_video': 'false',
                      'enable_autonomy_supervisor': 'false', 'active_nav2_profile': cfg('task'),
                      'map_projection_service': PythonExpression([
                          "'/localization/map/fromLL' if '", cfg('enable_glim'), "' == 'true' else '/fromLL'",
                      ]),
                      'enable_localization': PythonExpression(["'false' if '",cfg('enable_glim'),"' == 'true' else 'true'"]),
                      'enable_feedback_filter': PythonExpression(["'false' if '",cfg('enable_glim'),"' == 'true' else 'true'"])})
    return LaunchDescription([
        SetEnvironmentVariable(
            "RMW_IMPLEMENTATION",
            EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp"),
        ),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI",
            EnvironmentVariable("CYCLONEDDS_URI", default_value=PathJoinSubstitution([
                FindPackageShare("robot"), "config", "cyclonedds_agx.xml",
            ])),
        ),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '126'),
        *[DeclareLaunchArgument(key, default_value=value) for key,value in defaults.items()],
        DeclareLaunchArgument('swap_gnss_antennas', default_value='true',
                              choices=['true', 'false']),
        include('robot', 'minipc_bringup.launch.py', core_args),
        include('robot', 'foxglove_bridge.launch.py', {
            'foxglove_address': cfg('foxglove_address'),
            'foxglove_port': cfg('foxglove_port'),
        }, IfCondition(cfg('enable_foxglove_bridge'))),
        Node(package='robot', executable='agx_rosbag_record_manager', name='agx_rosbag_record_manager', output='screen'),
        include('robot', 'onboard_localization.launch.py', {
            'use_sim_time': cfg('use_sim_time'),
            'glim_acc_scale': cfg('glim_acc_scale'),
            'enable_gnss_map': cfg('enable_um982'),
            'swap_gnss_antennas': cfg('swap_gnss_antennas'),
        }, IfCondition(cfg('enable_glim'))),
        include('robot','onboard_perception.launch.py',{'task':cfg('task'),'use_sim_time':cfg('use_sim_time'),'start_planner':cfg('enable_nav2')},IfCondition(cfg('enable_task_perception'))),
        include('robot', 'lidar.launch.py', {'lidar_model': cfg('lidar_model'), 'enable_glim': 'false'}, IfCondition(cfg('enable_mid360'))),
        include('zed2i_driver', 'zed2i.launch.py', {
            'mode': 'sdk', 'enable_gpu_perception': cfg('enable_gpu_perception'),
            'params_file':PathJoinSubstitution([FindPackageShare('robot'),'config','zed2i_agx.yaml']),
            'engine_path': PathJoinSubstitution([FindPackageShare('robot'),'config','yolo_model','best.engine']),
            'enable_ground_video': 'true', 'ground_video_host': cfg('ground_video_host'),
            'ground_video_port': '5600', 'framerate': cfg('camera_fps'),
            'camera_resolution':cfg('camera_resolution'), 'ground_video_draw_detections':'true',
        }, IfCondition(cfg('enable_zed2i'))),
        include('robot', 'heartbeat.launch.py', {'role':'jetson'}),
        Node(package='livox_gui_telemetry', executable='livox_gui_downsampler',
             name='livox_gui_downsampler', output='screen', condition=IfCondition(cfg('enable_mid360'))),
        Node(package='critical_link', executable='critical_link_receiver', name='critical_link_receiver',
             output='screen', condition=IfCondition(cfg('enable_critical_link')),
             parameters=[{'udp_paths':[
                          'sensor_lan|192.168.1.5|45100'],
                          'serial_device':'', 'key_file':'/etc/njord/critical_link.key',
                          'max_frame_age_ms':2000, 'future_tolerance_ms':1000}]),
    ])
