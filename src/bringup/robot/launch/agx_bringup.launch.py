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
        'enable_foxglove_bridge': 'true', 'foxglove_address': '0.0.0.0', 'foxglove_port': '8767',
        'task': 'task1', 'enable_glim': 'true', 'enable_task_perception': 'true',
        'use_sim_time': 'false', 'glim_acc_scale': '1.0',
        'enable_lidar': 'true',  # AGX vessel's installed sensor is MID360 at 192.168.1.151
        'lidar_model': 'mid360',
        'enable_zed2i': str(Path(camera).exists()).lower(),
        'enable_um982': str(Path(um982).exists()).lower(),
        'enable_um982_rtk': 'true',
        'ntrip_upstream_host': 'geortk.jp', 'ntrip_upstream_port': '2101',
        'ntrip_upstream_mountpoint': 'auto',
        'ntrip_upstream_user': '', 'ntrip_upstream_password': '',
        'ntrip_max_distance_km': '50.0', 'ntrip_send_gga': 'true',
        'ntrip_require_gga': 'false',
        'um982_port': um982,
        'bms_serial_port': ('/dev/serial/by-id/'
                            'usb-Espressif_USB_JTAG_serial_debug_unit_'
                            'E0:72:A1:1D:4B:14-if00'),
        'enable_thruster': 'true',
        'thruster_use_velocity_feedback': 'false',
        'enable_bms': 'true', 'enable_alert_lamp': 'true',
        'enable_sbus': 'false',  # no SBUS XIAO is attached to this AGX
        'enable_back_cam': str(Path('/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Adesso_CyberTrack_H7_SN0001-video-index0').exists()).lower(),
        'enable_back_cam_jpeg_ground_video': 'true', 'enable_nav2': 'false',
        'enable_critical_link': 'true',
        'ground_video_host': EnvironmentVariable('NJORD_GROUND_ADDRESS', default_value='192.168.1.1'),
        'camera_resolution':'VGA', 'camera_fps':'15',
        'enable_gpu_perception': PythonExpression(["'true' if '",cfg('task'),"' == 'task1' else 'false'"]),
    }
    core_args = {key: cfg(key) for key in (
        'enable_um982', 'enable_um982_rtk', 'um982_port', 'bms_serial_port', 'enable_thruster', 'enable_bms',
        'enable_alert_lamp', 'enable_sbus', 'enable_back_cam', 'enable_nav2', 'use_sim_time',
        'thruster_use_velocity_feedback')}
    core_args.update({'tri_sensor_mount': cfg('tri_sensor_mount'),
                      'map_projection_service': PythonExpression([
                          "'/localization/map/fromLL' if '", cfg('enable_glim'), "' == 'true' else '/fromLL'"]),
                      'heartbeat_role': 'agx', 'enable_zenoh_bridge': 'false', 'enable_critical_link': 'false',
                      'ntrip_server': '127.0.0.1',
                      'enable_back_cam_ground_video': 'false',
                      'enable_back_cam_jpeg_ground_video': cfg('enable_back_cam_jpeg_ground_video'),
                      'back_cam_jpeg_ground_video_host': cfg('ground_video_host'),
                      'enable_autonomy_supervisor': 'true', 'active_nav2_profile': cfg('task'),
                      'thruster_feedback_odometry': '/odometry/um982_feedback',
                      'enable_localization': PythonExpression(["'false' if '",cfg('enable_glim'),"' == 'true' else 'true'"]),
                      'enable_feedback_filter': PythonExpression(["'false' if '",cfg('enable_glim'),
                          "' == 'true' or '", cfg('thruster_use_velocity_feedback'),
                          "'.lower() in ('true', '1', 'yes', 'on') else 'true'"])})
    return LaunchDescription([
        SetEnvironmentVariable("RMW_IMPLEMENTATION", EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp")),
        SetEnvironmentVariable("CYCLONEDDS_URI", EnvironmentVariable("CYCLONEDDS_URI", default_value=PathJoinSubstitution([FindPackageShare("robot"), "config", "cyclonedds_agx.xml"]))),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '126'),
        DeclareLaunchArgument('tri_sensor_mount', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('pool_map_directory', default_value=''),
        *[DeclareLaunchArgument(key, default_value=value) for key,value in defaults.items()],
        include('robot', 'ntrip_corrections.launch.py', {
            'ntrip_upstream_host': cfg('ntrip_upstream_host'),
            'ntrip_upstream_port': cfg('ntrip_upstream_port'),
            'ntrip_upstream_mountpoint': cfg('ntrip_upstream_mountpoint'),
            'ntrip_upstream_user': cfg('ntrip_upstream_user'),
            'ntrip_upstream_password': cfg('ntrip_upstream_password'),
            'ntrip_max_distance_km': cfg('ntrip_max_distance_km'),
            'ntrip_send_gga': cfg('ntrip_send_gga'),
            'ntrip_require_gga': cfg('ntrip_require_gga'),
        }, IfCondition(PythonExpression(["'", cfg('enable_um982'), "' == 'true' and '", cfg('enable_um982_rtk'), "' == 'true'"]))),
        include('robot', 'agx_core.launch.py', core_args),
        Node(package='robot_localization', executable='ekf_node', name='um982_feedback_ekf',
             condition=IfCondition(PythonExpression(["'", cfg('thruster_use_velocity_feedback'),
                 "'.lower() in ('true', '1', 'yes', 'on') and '", cfg('enable_um982'),
                 "'.lower() in ('true', '1', 'yes', 'on')"])),
             parameters=[PathJoinSubstitution([FindPackageShare('um982_feedback_filter'), 'config', 'um982_feedback_ekf.yaml']),
                         {'publish_tf': False, 'use_sim_time': cfg('use_sim_time')}],
             remappings=[('odometry/feedback', '/odometry/feedback'),
                         ('odometry/filtered', '/odometry/um982_feedback')]),
        include('robot', 'foxglove_bridge.launch.py', {
            'foxglove_address': cfg('foxglove_address'), 'foxglove_port': cfg('foxglove_port'),
        }, IfCondition(cfg('enable_foxglove_bridge'))),
        Node(package='robot', executable='agx_rosbag_record_manager', name='agx_rosbag_record_manager', output='screen'),
        include('robot','onboard_localization.launch.py',{'use_sim_time':cfg('use_sim_time'),'glim_acc_scale':cfg('glim_acc_scale'),'enable_gnss_map':cfg('enable_um982'),
            'tri_sensor_mount':cfg('tri_sensor_mount'),'pool_map_directory':cfg('pool_map_directory')},IfCondition(cfg('enable_glim'))),
        include('robot','onboard_perception.launch.py',{'task':cfg('task'),'use_sim_time':cfg('use_sim_time'),'start_planner':cfg('enable_nav2')},IfCondition(cfg('enable_task_perception'))),
        include('robot', 'lidar.launch.py', {'lidar_model': cfg('lidar_model'), 'lidar_config_role': 'agx', 'enable_glim': 'false'}, IfCondition(cfg('enable_lidar'))),
        include('zed2i_driver', 'zed2i.launch.py', {
            'mode': 'sdk', 'enable_gpu_perception': cfg('enable_gpu_perception'),
            'params_file':PathJoinSubstitution([FindPackageShare('robot'),'config','zed2i_agx.yaml']),
            'engine_path': PathJoinSubstitution([FindPackageShare('robot'),'config','yolo_model','best.trt11-agx-orin.fast.engine']),
            'enable_ground_video': 'true', 'ground_video_host': cfg('ground_video_host'),
            'ground_video_port': '5600', 'framerate': cfg('camera_fps'),
            'camera_resolution':cfg('camera_resolution'), 'ground_video_draw_detections':'true',
        }, IfCondition(cfg('enable_zed2i'))),
        include('robot', 'heartbeat.launch.py', {'role':'jetson', 'inventory_name':'agx_sensors'}),
        Node(package='livox_gui_telemetry', executable='livox_gui_downsampler',
             name='livox_gui_downsampler', output='screen', condition=IfCondition(cfg('enable_lidar'))),
        Node(package='critical_link', executable='critical_link_receiver', name='critical_link_receiver',
             output='screen', condition=IfCondition(cfg('enable_critical_link')),
             parameters=[{'udp_paths':[
                          'sensor_lan|192.168.1.5|45100'],
                          'serial_device':'', 'key_file':'/etc/njord/critical_link.key',
                          'max_frame_age_ms':2000, 'future_tolerance_ms':1000}]),
    ])
