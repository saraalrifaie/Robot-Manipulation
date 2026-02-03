import rclpy
from rclpy.node import Node
from moveit_msgs.msg import PlanningScene, ObjectColor
from gazebo_msgs.msg import ModelStates
import random
import os
from pymoveit2 import MoveIt2
from manipulator_demos import open_manipulator
import trimesh
from rclpy.callback_groups import ReentrantCallbackGroup
from ament_index_python.packages import get_package_share_directory
import time


class PubSceneObjectsNode(Node):
    def __init__(self):
        super().__init__("pub_scene_objects_node")

        time.sleep(5)

        self.manipulator_demos_dir = get_package_share_directory("manipulator_demos")
        self.little_shelf_mesh_path = os.path.join(
            self.manipulator_demos_dir, "models/little_shelf/meshes/little_shelf.dae"
        )

        callback_group = ReentrantCallbackGroup()

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=open_manipulator.joint_names(),
            base_link_name=open_manipulator.base_link_name(),
            end_effector_name=open_manipulator.end_effector_name(),
            group_name=open_manipulator.MOVE_GROUP_ARM,
            callback_group=callback_group,
        )

        self.model_states_sub = self.create_subscription(
            ModelStates, "/gazebo/model_states", self.model_states_callback, 1
        )

        self.colors = dict()
        self.scene_pub = self.create_publisher(PlanningScene, "planning_scene", 1)

    def model_states_callback(self, msg):
        models_list = list(msg.name)
        models_coords = list(msg.pose)

        # Add Main Table
        self.add_table()

        # Add Shelf
        self.add_shelf()

        # Add other models from Gazebo
        for i in range(len(models_list)):
            if "unit_box" in models_list[i]:
                self.add_box(models_list[i], models_coords[i])

        self.add_colors(models_list)

        self.destroy_node()
        rclpy.shutdown()

    def add_table(self):

        position = [0, 0, -0.005]
        quat_xyzw = [0.0, 0.0, 0, 1.0]
        dimensions = [1.0, 1.0, 0.01]

        self.moveit2.add_collision_box(
            id="table", position=position, quat_xyzw=quat_xyzw, size=dimensions
        )

        self.get_logger().info("Publishing table into planning scene.")

    def add_shelf(self):
        position = [0, 0, 0]
        quat_xyzw = [0.0, 0.0, 0, 1]
        scale = [1.0, 1.0, 1.0]

        # Load the mesh if specified
        mesh = None
        mesh = trimesh.load(self.little_shelf_mesh_path, force="mesh")
        self.little_shelf_mesh_path = None

        self.moveit2.add_collision_mesh(
            filepath=self.little_shelf_mesh_path,
            id="little_shelf",
            position=position,
            quat_xyzw=quat_xyzw,
            scale=scale,
            mesh=mesh,
        )

        self.get_logger().info("Publishing little shelf into planning scene.")

    def add_box(self, name, pose):

        position = [pose.position.x, pose.position.y, pose.position.z]
        quat_xyzw = [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ]

        dimensions = [0.035, 0.035, 0.05]

        self.get_logger().info("Publishing " + name + " into planning scene.")

        self.moveit2.add_collision_box(
            id=name, position=position, quat_xyzw=quat_xyzw, size=dimensions
        )

    def add_colors(self, models_list):
        for model in models_list:
            model_color = ObjectColor()
            model_color.id = model
            model_color.color.r = random.randint(0, 10) / 10.0
            model_color.color.g = random.randint(0, 10) / 10.0
            model_color.color.b = random.randint(0, 10) / 10.0
            model_color.color.a = 1.0
            self.colors[model] = model_color

        shelf_color = ObjectColor()
        shelf_color.id = "little_shelf"
        shelf_color.color.r = 0.0
        shelf_color.color.g = 0.8
        shelf_color.color.b = 0.8
        shelf_color.color.a = 1.0
        self.colors["little_shelf"] = shelf_color

        self.publish_planning_scene()

    def publish_planning_scene(self):
        p = PlanningScene()
        p.is_diff = True
        for color in self.colors.values():
            p.object_colors.append(color)
        self.scene_pub.publish(p)


def main(args=None):
    rclpy.init(args=args)
    node = PubSceneObjectsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
