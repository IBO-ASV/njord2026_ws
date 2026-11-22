import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _selected_bringup(context):
    config_path = context.perform_substitution(LaunchConfiguration('config_file'))
    with open(config_path, 'r', encoding='utf-8') as stream:
        config = yaml.safe_load(stream) or {}

    mode = config.get('mode')
    if mode == 'simulation':
        share = get_package_share_directory('njord_simulation')
        target = os.path.join(share, 'launch', 'navigation.launch.py')
    elif mode == 'hardware':
        share = get_package_share_directory('robot')
        target = os.path.join(share, 'launch', 'minipc_bringup.launch.py')
    else:
        raise RuntimeError(
            f"Invalid mode {mode!r} in {config_path}; choose 'hardware' or 'simulation'."
        )

    return [
        LogInfo(msg=f'Njord bringup mode: {mode} ({target})'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(target)),
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('njord_simulation'),
        'config',
        'bringup_mode.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='YAML selecting hardware or simulation bringup.',
        ),
        OpaqueFunction(function=_selected_bringup),
    ])
