"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Implementation a class that uses the OMPL to run
a demo of a simple arm and planning
"""

from math import pi
import rclpy
import rclpy.node
from ompl import base as ob
from ompl import geometric as og
from simple_arm_demo.tools import robot_tools, plotting_tools
from simple_arm_demo.collision_checker import CollisionChecker
from simple_arm_demo.node import Node
from simple_arm_demo.tree import Tree


class ArmDemoOMPL(rclpy.node.Node):
    """ArmDemoOMPL class

    Manages the incoming start-to-goal query of a 2D simple arm,
    generates a plan and executes and animation."""

    def __init__(self):
        """ArmDemoOMPL constructor"""
        super().__init__("arm_demo_node")

        # ===============================================================================
        # ! Initial values
        # ===============================================================================

        # parameters for the simulated world
        self.world_file = (
            self.declare_parameter("world_file", "world_file")
            .get_parameter_value()
            .string_value
        )

        # parameter for animation shadow of arm
        self.arm_shadows = (
            self.declare_parameter("arm_shadows", 0).get_parameter_value().integer_value
        )

        # PLANNER PARAMETERS
        # planner to use
        self.planner_name = (
            self.declare_parameter("planner", "RRT").get_parameter_value().string_value
        )

        # solve time given to planner
        self.solve_time = (
            self.declare_parameter("solve_time", 0.2).get_parameter_value().double_value
        )
        # ======================================

    def generate_random_valid_sample(self, collision_checker, space):
        """Generate random valid sample

        Generate a random valid sample from a specific state space. This method tries up to 500 times to find a collision free state and then returns it.

        Args:
            collision_checker (CollisionChecker): class that helps with everything related to check the collision of nodes or states.
            space (ompl.base.StateSpace): a StateSpace object, check the ones available in https://ompl.kavrakilab.org/classompl_1_1base_1_1StateSpace.html

        Returns:
            state (ompl.base.State): a state expressing a configuration for the robot. For example: in the case of a 2D robot arm, the angle values of its two joints. https://ompl.kavrakilab.org/api_overview.html
        """
        state = ob.State(space)

        attempts = 0

        while attempts < 500:
            state.random()
            if collision_checker.is_2d_state_free(state):
                return state
            attempts += 1

    def run(self):
        """Run

        Main demo execution"""

        # ! 1. DEFINE PLANNING PROBLEM
        arm_problem = robot_tools.PlanningProblem(self.world_file)

        # ! 2. DEFINE COLLISION CHECKER
        collision_checker = CollisionChecker(arm_problem)

        # ! 3. STATE SPACE DEFINITION

        space = ob.RealVectorStateSpace()
        space.addDimension(0.0, 2 * pi)
        space.addDimension(0.0, 2 * pi)

        # ! 4. DEFINE PLANNING BOUNDS

        # for this case a state space of R2
        # is being used, however, you can
        # attempt to change it to SO2
        bounds = ob.RealVectorBounds(2)
        bounds.setLow(0, 0)
        bounds.setHigh(0, 2 * pi)
        bounds.setLow(1, 0)
        bounds.setHigh(1, 2 * pi)
        space.setBounds(bounds)

        # ! 5. CREATE SIMPLE SETUP OBJECT
        ss = og.SimpleSetup(space)

        # ! 6. DEFINE START AND GOAL

        start = self.generate_random_valid_sample(collision_checker, space)
        goal = self.generate_random_valid_sample(collision_checker, space)
        ss.setStartAndGoalStates(start, goal)

        # ! 7. SET STATE VALIDITY CHECKER METHOD
        # ! TO CHECK FREE STATES

        ss.setStateValidityChecker(
            ob.StateValidityCheckerFn(collision_checker.is_2d_state_free)
        )

        # ! 8. DEFINE THE PLANNER

        si = ss.getSpaceInformation()
        planner = None
        if self.planner_name == "RRT":
            planner = og.RRT(si)
        elif self.planner_name == "RRTstar":
            planner = og.RRTstar(si)
        elif self.planner_name == "RRTConnect":
            planner = og.RRTConnect(si)
        elif self.planner_name == "PRM":
            planner = og.PRM(si)

        ss.setPlanner(planner)

        # ! 9. ATTEMPT TO SOLVE THE QUERY
        self.get_logger().info("About to solve the query.")
        solved = ss.solve(self.solve_time)

        # ===================================
        tree = Tree()  # TREE REPRESENTATION JUST FOR PLOTTING
        tree.set_start(Node(start[0], start[1]))

        # check if an exact solution is obtained from the planner
        if solved.asString() == "Exact solution":
            # PLOT SOLUTION IF SOLVED SUCCESFULLY

            self.get_logger().info("Query was solved sucessfully.")
            path = ss.getSolutionPath()
            path.interpolate(
                int(path.length() / 0.1)
            )  # interpolate path to show intermediate points

            path = path.getStates()
            solution_path = []

            # we iterate the path and add the nodes to the
            # tree representation for plotting and animation
            for p in path:
                solution_path.append(Node(p[0], p[1]))
                tree.add_node(Node(p[0], p[1]))  # ADDING NODES TO TREE FOR PLOT

            # present animation
            plotting_tools.plot_animation_2d(
                arm_problem,
                collision_checker,
                solution_path,
                [tree.get_tree()],
                self.arm_shadows,
            )
        else:
            # PLOT START AND GOAL IF NOT SOLVED SUCCESSFULLY
            self.get_logger().warn("Query could not be solved.")

            # present animation
            plotting_tools.plot_animation_2d(
                arm_problem,
                collision_checker,
                [Node(start[0], start[1]), Node(goal[0], goal[1])] * 10,
                [Tree().get_tree()],
                self.arm_shadows,
            )


def main(args=None):
    rclpy.init(args=args)
    arm_demo_node = ArmDemoOMPL()
    arm_demo_node.run()

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    arm_demo_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
