"""RealSense D435i (official realsense2_camera driver) + grain_vision vision_node.

    ros2 launch grain_vision vision.launch.py \
        scene_config:=<workspace>/src/grain_unloading/config/eight_layers_fast.yaml

``scene_config`` must be the same scene YAML the coordinator uses.  Add
``camera:=false`` when the camera driver is started elsewhere.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('scene_config', default_value=PathJoinSubstitution(
            [FindPackageShare('grain_unloading'), 'config', 'site_scene.yaml']),
            description='Team scene YAML (same file as the coordinator)'),
        DeclareLaunchArgument('vision_config', default_value=PathJoinSubstitution(
            [FindPackageShare('grain_vision'), 'config', 'vision.yaml']),
            description='Vision-only parameters'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Start the realsense2_camera driver'),
        DeclareLaunchArgument('serial_no', default_value="''",
                              description='D435i serial number (empty = first camera found)'),
    ]
    # Profile/filter names differ slightly between realsense-ros releases; the
    # old and new spellings are both set, unknown ones are ignored.
    camera = Node(
        package='realsense2_camera', executable='realsense2_camera_node',
        namespace='camera', name='camera', output='screen',
        condition=IfCondition(LaunchConfiguration('camera')),
        parameters=[{
            'serial_no': LaunchConfiguration('serial_no'),
            'enable_depth': True,
            'enable_color': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'enable_gyro': False,
            'enable_accel': False,
            'depth_module.depth_profile': '848x480x30',
            'depth_module.profile': '848x480x30',
            'rgb_camera.color_profile': '1280x720x30',
            'rgb_camera.profile': '1280x720x30',
            'align_depth.enable': False,
            'pointcloud.enable': False,
            'decimation_filter.enable': False,
            'spatial_filter.enable': True,
            'temporal_filter.enable': True,
            'hole_filling_filter.enable': False,
            'publish_tf': True,
        }])
    vision = Node(
        package='grain_vision', executable='vision_node', name='vision_node', output='screen',
        parameters=[LaunchConfiguration('scene_config'), LaunchConfiguration('vision_config')])
    return LaunchDescription(args + [camera, vision])
