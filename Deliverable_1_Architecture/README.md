# Deliverable 1: Software Architecture and Mathematical Model

## Project Overview
This project implements an Object-Oriented Kinematic Solver for a 6-DOF robotic manipulator in Python. It is ported from an existing C++ implementation and adheres to the requirements outlined in the Honors Proposal.

## Mathematical Model: DH Parameters
The Kinematic Solver uses the Denavit-Hartenberg (DH) convention to model the robot's geometry.

| Link | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ | Description |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | $q_1$ | $L_{BASE}$ | $D_{BASE}$ | $-\pi/2$ | Base to Joint 1 |
| 2 | $q_2 - \pi/2$ | $0$ | $L_{ARM}$ | $0$ | Joint 1 to Joint 2 |
| 3 | $q_3 + \pi/2$ | $D_{ELBOW}$ | $0$ | $\pi/2$ | Joint 2 to Joint 3 |
| 4 | $q_4$ | $L_{FOREARM}$ | $0$ | $-\pi/2$ | Joint 3 to Joint 4 |
| 5 | $q_5$ | $0$ | $0$ | $\pi/2$ | Joint 4 to Joint 5 |
| 6 | $q_6$ | $L_{WRIST}$ | $0$ | $0$ | Joint 5 to End Effector |

### Constants
- $L_{BASE}$: Base length
- $D_{BASE}$: Base offset
- $L_{ARM}$: Arm length
- $L_{FOREARM}$: Forearm length
- $D_{ELBOW}$: Elbow offset
- $L_{WRIST}$: Wrist length

## Software Architecture (OOP Design)

### Core Components
1.  **Matrix Engine**: A custom `Matrix` class to handle 4x4 coordinate transformations without external dependencies.
2.  **Data Models**:
    *   `Joints`: Encapsulates the 6 joint angles (radians/degrees).
    *   `Pose`: Encapsulates Cartesian coordinates (X, Y, Z) and Euler angles (A, B, C).
3.  **Kinematic Solver**:
    *   `solve_fk()`: Computes the `Pose` from `Joints`.
    *   `solve_ik()`: Computes possible `Joints` configurations from a target `Pose`.
4.  **Trajectory Management**:
    *   `TrajectoryBuffer`: Uses `collections.deque` to store and manage a sequence of robot states.

## Design Patterns
*   **Encapsulation**: Robot parameters and solver logic are encapsulated within the `KinematicSolver` class.
*   **Operator Overloading**: The `Matrix` class uses Python's magic methods (`__mul__`, etc.) for intuitive matrix operations.
