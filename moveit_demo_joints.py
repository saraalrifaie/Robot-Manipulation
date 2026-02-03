"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Runs a demo that moves an object from gazebo by using moveit2
and by giving the joints of the whole arm
"""

import time
from threading import Thread
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from control_msgs.action import GripperCommand
from manipulator_demos import open_manipulator
from pymoveit2 import MoveIt2
from gazebo_ros_link_attacher.srv import Attach


class MoveIt2DemoJoints(Node):
    """MoveIt2DemoJoints class"""

    def __init__(self):
        """MoveIt2DemoJoints constructor"""
        super().__init__("moveit2_demo_node")

        # action defined to open and close gripper
        self.action_client_ = ActionClient(
            self, GripperCommand, "/gripper_controller/gripper_cmd"
        )

        # Create and define MoveIt 2 interface
        # we use moveit 2 to generate plans and
        # execute motions for the robot either
        # in simulation or real world
        callback_group = ReentrantCallbackGroup()

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=open_manipulator.joint_names(),
            base_link_name=open_manipulator.base_link_name(),
            end_effector_name=open_manipulator.end_effector_name(),
            group_name=open_manipulator.MOVE_GROUP_ARM,
            callback_group=callback_group,
        )
        # Scale down velocity and acceleration of joints (percentage of maximum)
        self.moveit2.max_velocity = 0.1
        self.moveit2.max_acceleration = 0.1

        # a thread is used to spin the node
        # Spin the node in background thread(s) and wait a bit for initialization
        executor = rclpy.executors.MultiThreadedExecutor(2)
        executor.add_node(self)
        executor_thread = Thread(target=executor.spin, daemon=True, args=())
        executor_thread.start()
        self.create_rate(1.0).sleep()

        # ===============================
        # ! CLIENTS FOR THE LINK ATTACHER
        # ===============================
        # we create clients that communicate with a server that attaches
        # and detaches objects in gazebo, in a real world experiment
        # this would not be necessary
        self.attach_srv = self.create_client(Attach, "/attach")
        self.detach_srv = self.create_client(Attach, "/detach")

        # wait for link attacher service
        self.attach_srv.wait_for_service()
        self.detach_srv.wait_for_service()

    def close_gripper(self):
        """Close gripper

        Closes the gripper to a specific distance defined below.
        Does not attach links from gazebo to the arm end effector.
        """
        self.get_logger().info("Closing gripper")
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = 0.004

        self.action_client_.wait_for_server()
        self.action_client_.send_goal_async(goal_msg)
        time.sleep(1)

    def open_gripper(self):
        """Open gripper

        Opens the gripper to a specific distance defined below.
        Does not detach links from gazebo to the arm end effector.
        """
        self.get_logger().info("Opening gripper")
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = 0.3

        self.action_client_.wait_for_server()
        self.action_client_.send_goal_async(goal_msg)
        time.sleep(1)

    def attach_object(self, model_name, link_name):
        """Attach object

        Attaches a specific model and link to the open manipulator gripper link

        Args:
            model_name (string): model name of the object to attach as register by gazebo,
            can be verified in the left panel of gazebo.
            link_name (string): link of the object to attach from gazebo (usually "link").
        """
        self.get_logger().info("Attaching object to end effector")
        req = Attach.Request()
        req.model_name_1 = "open_manipulator"
        req.link_name_1 = "link5"
        req.model_name_2 = model_name
        req.link_name_2 = link_name

        self.attach_srv.call_async(req)
        self.moveit2.attach_collision_object(id=model_name, link_name=req.link_name_1)
        time.sleep(2)

    def detach_object(self, model_name, link_name):
        """Detach object

        Detaches a specific model and link to the open manipulator gripper link

        Args:
            model_name (string): model name of the object to detach as register by gazebo,
            can be verified in the left panel of gazebo.
            link_name (string): link of the object to detach from gazebo (usually "link").
        """

        self.get_logger().info("Detaching end effector and object")
        req = Attach.Request()
        req.model_name_1 = "open_manipulator"
        req.link_name_1 = "link5"
        req.model_name_2 = model_name
        req.link_name_2 = link_name

        self.detach_srv.call_async(req)
        self.moveit2.detach_collision_object(id=model_name)
        time.sleep(2)

    def move_arm_joints(self, joints):
        """Move arm end effector

        Plans and executes arm movement to a specific pose goal of the end effector

        Args:
            pose_goal (Pose): pose to which end effector will be moved
        """
        self.get_logger().info("Moving the arm to the goal position")

        success_plan = False

        while not success_plan:
            self.moveit2.move_to_configuration(joints)
            success_plan = self.moveit2.wait_until_executed()
            if not success_plan:
                self.get_logger().warning("Planning failed, will try again.")
        time.sleep(2)


def main(args=None):
    rclpy.init(args=args)

    node = MoveIt2DemoJoints()

    # Open the gripper
    node.open_gripper()

    # Define the poses of each joint
    # last two are virtual joints that can be set to 0.0
    # such joint positions can be obtained from the joint
    # field in RViz which is in degrees
    joint_positions = [-1.60, -0.574, -0.078, 0.742, 0.0, 0.0]

    # Move the arm to the goal
    node.move_arm_joints(joint_positions)

    # Close the gripper
    node.close_gripper()

    # Attach an object to the gripper
    node.attach_object("unit_box11", "link")

    # Define next goal joints for the arm
    joint_positions = [0.0, 0.7048, 0.4819, -1.1007, 0.0, 0.0]

    # Move the arm to the new goal
    node.move_arm_joints(joint_positions)

    # Open the gripper and detach the object
    node.open_gripper()

    # Detach an object to the gripper
    node.detach_object("unit_box11", "link")

    # Shutdown the node
    rclpy.shutdown()


if __name__ == "__main__":
    main()
