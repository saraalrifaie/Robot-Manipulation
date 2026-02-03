"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Launches all of the needed nodes and other launches to run gazebo
and spawn the open manipulator robot
"""

import os
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    PathJoinSubstitution,
    LaunchConfiguration,
)


def generate_launch_description():
    """Contains all of the parameters and nodes to be launched"""

    # ===========================================
    # ! PACKAGES DIRECTORIES
    # ===========================================
    pkg_gazebo_ros = FindPackageShare(package="gazebo_ros").find("gazebo_ros")
    op_manipulator_description_dir = FindPackageShare(
        package="open_manipulator_x_description"
    ).find("open_manipulator_x_description")

    manipulator_demos_dir = FindPackageShare(package="manipulator_demos").find(
        "manipulator_demos"
    )

    # ===========================================
    # ! ARGUMENTS
    # ===========================================

    declare_world_file_cmd = DeclareLaunchArgument(
        name="world_file",
        default_value="demo",
        description="Name of world file inside manipulator_demos package.",
    )

    use_gui = LaunchConfiguration("use_gui", default="True")
    world_file = LaunchConfiguration("world_file")

    urdf_file = os.path.join(
        op_manipulator_description_dir, "urdf", "open_manipulator_x_robot.urdf.xacro"
    )

    with open(urdf_file, "r") as infp:
        robot_desc = infp.read()

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    op_manipulator_description_dir,
                    "urdf",
                    "open_manipulator_x_robot.urdf.xacro",
                ]
            ),
            *(
                (
                    " ",
                    "gazebo:=true",
                    " ",
                )
            ),
            " ",
        ]
    )  # To be cleaned on issue #92
    # print(robot_description_content.perform(context=context))

    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str),
    }

    # ===========================================
    # ! NODES
    # ===========================================
    start_gazebo_server_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": [manipulator_demos_dir, "/worlds/", world_file, ".world"],
            "gui": use_gui,
        }.items(),
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic",
            "robot_description",
            "-entity",
            "open_manipulator",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.0",
        ],
        output="screen",
    )

    joint_state_pub_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        arguments=[urdf_file],
        parameters=[{"source_list": ["joint_states"]}],
        output="screen",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    # Load the controllers from the YAML file
    joint_state_broadcaster_spawner_node = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    # ===========================================
    # ! LAUNCH DESCRIPTION DECLARATION
    # ===========================================
    ld = LaunchDescription()

    # ===========================================
    # ! ADDING ARGUMENTS
    # ===========================================
    ld.add_action(declare_world_file_cmd)
    ld.add_action(start_gazebo_server_cmd)

    # ===========================================
    # ! ADDING NODES AND LAUNCHES
    # ===========================================
    ld.add_action(joint_state_pub_node)
    ld.add_action(robot_state_pub_node)
    ld.add_action(spawn_entity)

    ld.add_action(joint_state_broadcaster_spawner_node)
    ld.add_action(arm_controller_spawner)
    ld.add_action(gripper_controller_spawner)

    # control

    return ld
