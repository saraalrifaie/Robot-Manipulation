# LazyPRM Robot Manipulation

This project implements a LazyPRM planner for a 2-DOF robotic manipulator.

## What it does
The planner builds a roadmap without collision checking and checks collisions only when a path is queried. It then removes invalid nodes or edges and searches again until a valid path is found or no solution exists.

## What was added
- A new LazyPRM planner
- Updates to existing planner and configuration files
- A new simulation world for testing
