"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Launches all of the needed nodes and other launches to run
the simulation of open manipulator for previous coursework
"""

import os
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """Contains all of the parameters and nodes to be launched"""

    # ===========================================
    # ! PACKAGES DIRECTORIES
    # ===========================================
    manipulator_demos_dir = FindPackageShare(package="manipulator_demos").find(
        "manipulator_demos"
    )
    op_moveit_dir = FindPackageShare(package="open_manipulator_x_moveit_config").find(
        "open_manipulator_x_moveit_config"
    )

    # ===========================================
    # ! LAUNCHES
    # ===========================================
    op_simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                manipulator_demos_dir, "launch", "open_manipulator_gazebo.launch.py"
            )
        ),
        launch_arguments={
            "world_file": "coursework",
        }.items(),
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(op_moveit_dir, "launch", "move_group.launch.py")
        ),
    )

    moveit_rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(op_moveit_dir, "launch", "moveit_rviz.launch.py")
        ),
    )

    # ===========================================
    # ! NODES
    # ===========================================
    pub_scene_objects = Node(
        package="manipulator_demos",
        executable="pub_scene_objects",
        output="screen",
    )

    # ===========================================
    # ! LAUNCH DESCRIPTION DECLARATION
    # ===========================================
    ld = LaunchDescription()

    # ===========================================
    # ! ADDING NODES AND LAUNCHES
    # ===========================================
    ld.add_action(op_simulation_launch)
    ld.add_action(move_group_launch)
    ld.add_action(pub_scene_objects)
    ld.add_action(moveit_rviz_launch)

    return ld
