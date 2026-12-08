from math import pi
import sys
from pathlib import Path
sys.path.insert(0,str(Path.home()/'ros2_ws/src/jxg_web_server/scripts'))
from jt16_avoidance_config import launch_config

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # ROS yaw is positive counter-clockwise around +Z. The sensor faces left.
    mount_yaw = pi / 2
    tuning = launch_config()
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='jt16_preview_base_tf',
             arguments=['--x', '0.0', '--z', '0.5', '--yaw', str(mount_yaw), '--frame-id', 'jt16_preview_base', '--child-frame-id', 'body']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='jt16_sensor_tf',
             arguments=['--frame-id', 'body', '--child-frame-id', 'hesai_lidar']),
        Node(package='ros2_tools', executable='lidar_data_node',
             parameters=[{'apply_mount_transform': True, 'normalize_start_pose': True,
                          'mount_x': 0.0, 'mount_y': 0.0, 'mount_z': 0.5,
                          'mount_roll': 0.0, 'mount_pitch': 0.0, 'mount_yaw': mount_yaw}]),
        Node(package='ros2_tools', executable='local_obstacle_node', parameters=[{
            'config_revision': 'jt16-preview-v2',
            'lidar_topic': '/cloud_registered_body',
            'cloud_frame': 'body',
            'base_frame': 'jt16_preview_base',
            'max_observation_age_s': 0.8,
            'max_pose_gap_s': 0.28,
            'ground_z': 0.0,
            'obstacle_ttl_s': 1.5,
            'self_half_length': 0.5,
            'self_half_width': 0.5,
            'self_min_z': -0.1,
            'self_max_z': 0.55,
            **tuning['perception'],
        }]),
        Node(package='ros2_tools', executable='jt16_navigation_preview',
             parameters=[{'unknown_is_free': True, 'map_timeout_s': 0.8, 'max_vx': 0.5, 'max_wz': 0.4, 'footprint_front': 0.5, 'footprint_rear': 0.5, 'half_width': 0.5, **tuning['control']}]),
        Node(package='ros2_tools', executable='jt16_navigation_preview',
             name='jt16_tracked_mission',
             parameters=[{'unknown_is_free': True, 'map_timeout_s': 0.8, 'max_vx': 0.5, 'max_wz': 0.4, 'mission_mode': True, 'hardware_output': True,
                          'footprint_front': 0.5, 'footprint_rear': 0.5, 'half_width': 0.5, **tuning['control']}]),
    ])
