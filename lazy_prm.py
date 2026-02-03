"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Lazyprm algorithm implementation used for path planning
"""

import heapq
import math
import time
from functools import wraps
import random
import rclpy
from simple_arm_demo.collision_checker import CollisionChecker
from simple_arm_demo.node import Node



def timeit(func):
    """timeit

    This method is used to obtain the time used by a specific method. Has to be used
    as a method decorator. Typically used in this example to obtain the time taken
    by the solve method of the algorithm implementation"""
    
    @wraps(func)
    def timeit_wrapper(*args, **kwargs):
        start_time = time.perf_counter()
        result = func(*args, **kwargs)
        end_time = time.perf_counter()
        total_time = end_time - start_time
        rclpy.logging.get_logger("LazyPRM motion planner").info(
            f"Function {func.__name__}{args} {kwargs} Took {total_time:.4f} seconds"
        )
        return result

    return timeit_wrapper



#lazyprm class
class LazyPRM:

    def __init__(self):

        # initial states of the robot
        self.start: Node = None
        self.goal: Node = None

        # algorithm variables
        self.step_size = 0.01
        self.neighbor_distance = 0.8
        self.tolerance = 0.25

         # collision checker 
        self.collision_checker: CollisionChecker = None
        
       
        self.graph = {}
        self.connections = set()

        self.solution_path = None

        # astar attributes
        self.open_list = []
        self._g = {}
        self.nodes = {}

    # ======================================================
    # SETTERS
    # ======================================================
    def set_start(self, start):
        """Set start

        Set start position of the robot

        Args:
            start (node.Node): start node for the planning problem.
        """
        self.start = start

    def set_goal(self, goal):
        """Set goal

        Set goal position of the robot

        Args:
            goal (node.Node): goal node for the planning problem.
        """
        self.goal = goal

    def set_collision_checker(self, collision_checker):
        """Set collision checker

        Set collision checker to detect collision free nodes

        Args:
            collision_checker (collision_checker.CollisionChecker): the object used to perform
            collision checking by the algorithm
        """
        self.collision_checker = collision_checker

    def set_step_size(self, step_size):
        """Set step size

        Set the step size to determine if connection between two
        nodes is possible with collision checking

        Args:
            step_size (float): step size in meters to check connection between to nodes.
        """
        self.step_size = step_size

    def set_neighbor_distance(self, neighbour_distance):
        """Set neighbor distance

        Set the maximum distance to consider a neighbor from a specific node

        Args:
            neighbor_distance (float): neighbor distance, usually in meters
        """
        self.neighbor_distance = neighbour_distance

    # ======================================================
    # GETTERS 
    # ======================================================
    def get_solution_path(self):
        """Get solution path

        Obtain stored solution path

        Returns:
            list(node.Nodes): list of nodes as part of the solution path"""
        return self.solution_path

    def get_path_length(self):
        """Get path length

        Obtain the length of the solution path (in this case considering
        angles)

        Returns:
            float: length calculated from the solution path
        """
        d = 0
        for i in range(len(self.solution_path) - 1):
            d += self.solution_path[i].calculate_distance(self.solution_path[i+1])
        return d

    def get_graph(self):
        """Get graph

        Returns a dictionary with a set representing the connections of the graph
        Returns:
            set(): set of tuples that represents the connections in a roadmap
        """
        return self.connections

    # ================================

    def interpolate_solution(self, step):
        """Interpolate solution

        Solution is interpolated to generate nodes in between the connection of
        the solution path for the animation

        Args:
            step (float): step for which to interpolate the path
        """
        interpolated_path = []  # list in which interpolated nodes will be stored

        interpolated_path.append(self.solution_path[0])  # append start node

        # iterate over the solution path and generate nodes in between the nodes connections
        for i in range(len(self.solution_path) - 1):
            interpolated_path.append(self.solution_path[i])
            distance = self.solution_path[i].calculate_distance(
                self.solution_path[i + 1]
            )
            _u = int(distance / step)

            theta = math.atan2(
                self.solution_path[i + 1].theta2 - self.solution_path[i].theta2,
                self.solution_path[i + 1].theta1 - self.solution_path[i].theta1,
            )

            for j in range(1, _u):
                interpolated_path.append(
                    Node(
                        self.solution_path[i].theta1 + step * j * math.cos(theta),
                        self.solution_path[i].theta2 + step * j * math.sin(theta),
                    )
                )

        self.solution_path = interpolated_path


    # =============================
    # ! ALGORITHM METHODS
    # =============================
    def sample(self):
        """Sample

        Samples a random node withing the configuration space defined.
        In this case between the boundaries of the map considered
        for the navigation.

        Returns:
            node.Node: returns a node with random X and Y values which is the current
            configuration space considered for the demos. An R2 configuration space.
        """
        _i = int(random.uniform(0, self.collision_checker.map_width - 1))
        _j = int(random.uniform(0, self.collision_checker.map_height - 1))
        _x, _y = self.collision_checker.indices_to_coordinates(_i, _j)
        node = Node(_x, _y)
        return node


    @timeit
    def generate_samples(self, n):
        """Generate samples

        Args:
            samples_number (int): number of samples to generate, should be higher than zero
        """
        for _ in range(n):
            node = self.sample()
            coord = (node.theta1, node.theta2)
            if coord not in self.graph:
                self.graph[coord] = node

    
    @timeit
    def generate_connections(self):
        """Generate connections

        Generate connections between the nodes defined for the graph
        """
        keys = list(self.graph.keys())
        for i in range(len(keys)):
            c1 = keys[i]
            n1 = self.graph[c1]
            for j in range(i+1, len(keys)):
                c2 = keys[j]
                n2 = self.graph[c2]
                if n1.calculate_distance(n2) <= self.neighbor_distance:
                    n1.connections[c2] = n2
                    n2.connections[c1] = n1
                    self.connections.add((c1, c2))

    # astr search
    def _reset_search(self):
        self.open_list = []
        self._g = {}
        self.nodes = {}

    def _run_astar(self, start_coord, goal_coord):

        self._reset_search()

        start = self.graph[start_coord]
        goal = self.graph[goal_coord]

        self._g[start_coord] = 0
        self._g[goal_coord] = float("inf")

        heapq.heappush(self.open_list, (0.0, start_coord))
        self.nodes[start_coord] = start

        while self.open_list:
            _, coord = heapq.heappop(self.open_list)
            current = self.nodes[coord]

            for neigh_coord, neigh in current.connections.items():

                if neigh.calculate_distance(goal) < self.tolerance:
                    neigh.parent = current
                    path = neigh.backtrack_path()
                    return [self.start] + path + [self.goal]

                new_cost = current._g + current.calculate_distance(neigh)

                if neigh_coord not in self._g:
                    self._g[neigh_coord] = float("inf")

                if new_cost < self._g[neigh_coord]:
                    self._g[neigh_coord] = new_cost
                    neigh._g = new_cost
                    neigh._h = neigh.calculate_distance(self.goal)
                    neigh._f = neigh._g + neigh._h
                    neigh.parent = current

                    heapq.heappush(self.open_list, (neigh._f, neigh_coord))
                    self.nodes[neigh_coord] = neigh

        return None

    def _check_path_and_update_graph(self, route):

        path_is_clear = True
        nodes_to_remove = set()
        edges_to_remove = set()

        
        for state in route:
            if state is self.start or state is self.goal:
                continue

            if not self.collision_checker.is_node_free(state):
                path_is_clear = False
                nodes_to_remove.add((state.theta1, state.theta2))

       
        for k in range(len(route) - 1):
            s1 = route[k]
            s2 = route[k + 1]

            if not self.collision_checker.is_connection_free(s1, s2, self.step_size):
                path_is_clear = False
                edges_to_remove.add(
                    ((s1.theta1, s1.theta2), (s2.theta1, s2.theta2))
                )

       #if passed we are done:)
        if path_is_clear:
            return True

        #remove bad nodes
        for coord in nodes_to_remove:
            if coord not in self.graph:
                continue

            node_obj = self.graph.pop(coord)

            
            for nbr in list(node_obj.connections.keys()):
                if nbr in self.graph:
                    self.graph[nbr].connections.pop(coord, None)

                self.connections.discard((coord, nbr))
                self.connections.discard((nbr, coord))

        #remove bad edges found in collision
        for a, b in edges_to_remove:
            if a in self.graph:
                self.graph[a].connections.pop(b, None)
            if b in self.graph:
                self.graph[b].connections.pop(a, None)

            self.connections.discard((a, b))
            self.connections.discard((b, a))

        return False


   
    @timeit
    def solve(self):

        logger = rclpy.logging.get_logger("LazyPRM motion planner")

        if not self.collision_checker:
            logger.warn( "Collision checker has not been set on the planner")
            return False
        if not self.start:
            logger.warn("Start position has not been set on the planner")
            return False
        if not self.goal:
            logger.warn("Goal position has not been set on the planner")
            return False

      
        start_coord = None
        best = float("inf")
        for coord, node in self.graph.items():
            d = node.calculate_distance(self.start)
            if d < best and self.collision_checker.is_connection_free(node, self.start, self.step_size):
                best = d
                start_coord = coord

        if start_coord is None:
            logger.warn("Could not connect the start to a roadmap.")
            return False

        
        goal_coord = None
        best = float("inf")
        for coord, node in self.graph.items():
            d = node.calculate_distance(self.goal)
            if d < best and self.collision_checker.is_connection_free(node, self.goal, self.step_size):
                best = d
                goal_coord = coord

        if goal_coord is None:
            logger.warn("Could not connect the goal to a roadmap.")
            return False

        
        while True:

            path = self._run_astar(start_coord, goal_coord)

            if path is None:
                logger.warn("A* failed on current roadmap.")
                return False

            if self._check_path_and_update_graph(path):
                self.solution_path = path
                logger.info("Collision free path found.")
                return True

           
