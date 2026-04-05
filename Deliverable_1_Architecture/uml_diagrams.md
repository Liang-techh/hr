# Deliverable 1: UML Diagrams

The following diagrams illustrate the Object-Oriented design for the 6-DOF Kinematic Solver.

## Class Diagram

```mermaid
classDiagram
    class Matrix {
        -data list
        +__init__(data)
        +__add__(other)
        +__sub__(other)
        +__mul__(other)
        +identity() Matrix$
        +rotate_x(angle) Matrix$
        +rotate_y(angle) Matrix$
        +rotate_z(angle) Matrix$
        +translate(x, y, z) Matrix$
    }

    class Joints {
        +a list
        +__init__(a1, a2, a3, a4, a5, a6)
        +to_degrees() list
        +to_radians() list
    }

    class Pose {
        +X float
        +Y float
        +Z float
        +A float
        +B float
        +C float
        +R list
        +hasR bool
        +__init__(x, y, z, a, b, c)
    }

    class KinematicSolver {
        -dh_params list
        -arm_config dict
        +__init__(config)
        +solve_fk(joints) Pose
        +solve_ik(pose, last_joints) list
        -compute_dh_matrix(q, d, a, alpha) Matrix
    }

    class TrajectoryBuffer {
        -buffer deque
        +__init__(maxlen)
        +push(state)
        +pop() state
        +clear()
    }

    KinematicSolver ..> Matrix : uses
    KinematicSolver ..> Joints : processes
    KinematicSolver ..> Pose : produces/consumes
    TrajectoryBuffer o-- Joints : stores
    TrajectoryBuffer o-- Pose : stores
```

## System Interaction (Sequence Diagram - FK)

```mermaid
sequenceDiagram
    participant User
    participant Main
    participant Solver as KinematicSolver
    participant Mat as Matrix

    User->>Main: Provide Joint Angles
    Main->>Solver: solve_fk(Joints)
    loop For each DH Row
        Solver->>Mat: compute_dh_matrix(q, d, a, alpha)
        Mat-->>Solver: Transformation Matrix T_i
        Solver->>Mat: T_total = T_total * T_i
    end
    Solver-->>Main: Pose(X, Y, Z, A, B, C)
    Main->>User: Display End-Effector Pose
```
