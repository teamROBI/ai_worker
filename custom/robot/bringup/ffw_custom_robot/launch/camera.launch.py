import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    custom_share = get_package_share_directory('ffw_custom_robot')
    bringup_launch = os.path.join(
        get_package_share_directory('ffw_bringup'), 'launch')
    serials_path = os.path.join(custom_share, 'config', 'common', 'rs_serial.yaml')

    camera_zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_launch, 'camera_zed.launch.py')),
        launch_arguments={'camera_model': 'zedm'}.items(),
    )
    camera_realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_launch, 'camera_realsense.launch.py')),
        launch_arguments={
            'auto_assign_cameras': 'true',
            'enable_head_camera': 'false',
        }.items(),
    )

    return LaunchDescription([
        SetEnvironmentVariable('FFW_RS_SERIAL_PATH', serials_path),
        camera_zed,
        TimerAction(period=10.0, actions=[camera_realsense]),
    ])
