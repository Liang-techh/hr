import sys
import os

# Add src to path if needed
sys.path.append(os.path.join(os.path.dirname(__file__), 'src'))

from kinematics import KinematicSolver, Joints

def print_help():
    print("6-DOF Kinematic Solver Prototype CLI")
    print("Usage: python main.py <j1> <j2> <j3> <j4> <j5> <j6>")
    print("Angles should be in degrees.")

def main():
    if len(sys.argv) != 7:
        print_help()
        # Default to neutral position if no args
        print("\nNo arguments provided. Running with neutral position [0, 0, 0, 0, 0, 0]:")
        angles = [0.0] * 6
    else:
        try:
            angles = [float(x) for x in sys.argv[1:]]
        except ValueError:
            print("Error: All arguments must be numbers.")
            sys.exit(1)

    solver = KinematicSolver()
    joints = Joints.from_degrees(*angles)
    
    print("-" * 40)
    print("Input Joints (Degrees):")
    print("  J1: {:.2f}, J2: {:.2f}, J3: {:.2f}, J4: {:.2f}, J5: {:.2f}, J6: {:.2f}".format(*angles))
    
    pose = solver.solve_fk(joints)
    
    print("-" * 40)
    print("End-Effector Pose:")
    print("  Position (X, Y, Z): {:.4f}, {:.4f}, {:.4f} (m)".format(pose.X, pose.Y, pose.Z))
    print("  Orientation (A, B, C): {:.4f}, {:.4f}, {:.4f} (deg)".format(pose.A, pose.B, pose.C))
    print("-" * 40)

if __name__ == "__main__":
    main()
