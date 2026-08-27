#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    paquete_visualizacion = get_package_share_directory(
        'visualizacion'
    )

    urdf_path = os.path.join(
        paquete_visualizacion,
        'urdf',
        'robot.urdf'
    )

    with open(urdf_path, 'r') as archivo:
        robot_description = archivo.read()

    return LaunchDescription([

        # ==========================================
        # ROBOT STATE PUBLISHER
        # ==========================================

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'robot_description': robot_description
                }
            ]
        ),

        # ==========================================
        # /joint_commands -> /joint_states
        # ==========================================

        Node(
            package='visualizacion',
            executable='joint_command_to_state.py',
            name='joint_command_to_state',
            output='screen'
        ),

        # ==========================================
        # HARDWARE NODE
        # ==========================================

        Node(
            package='hardware_control',
            executable='hardware_node',
            name='hardware_node',
            output='screen'
        ),

        # ==========================================
        # CONTROL DE SECUENCIA
        # Terminal independiente para:
        #
        # iniciar
        # parar
        # ==========================================

        ExecuteProcess(
            cmd=[
                'gnome-terminal',
                '--',
                'bash',
                '-c',

                'source /opt/ros/foxy/setup.bash && '
                'source ~/6dof_ws/install/setup.bash && '
                'ros2 run control_secuencia barrido_node; '
                'exec bash'
            ],
            output='screen'
        ),

        # ==========================================
        # RVIZ
        # ==========================================

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen'
        ),

    ])
