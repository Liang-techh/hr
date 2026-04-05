import math
from .matrix import Matrix

class Joints:
    """Data class for 6-DOF joint angles."""
    def __init__(self, a1=0.0, a2=0.0, a3=0.0, a4=0.0, a5=0.0, a6=0.0):
        self.a = [float(a1), float(a2), float(a3), float(a4), float(a5), float(a6)]

    def to_degrees(self):
        return [math.degrees(angle) for angle in self.a]

    @classmethod
    def from_degrees(cls, d1, d2, d3, d4, d5, d6):
        return cls(*[math.radians(d) for d in [d1, d2, d3, d4, d5, d6]])

    def __repr__(self):
        return "Joints({})".format(", ".join(["{:.2f}".format(x) for x in self.to_degrees()]))


class Pose:
    """Data class for 6-DOF Cartesian pose."""
    def __init__(self, x=0.0, y=0.0, z=0.0, a=0.0, b=0.0, c=0.0):
        self.X, self.Y, self.Z = float(x), float(y), float(z)
        self.A, self.B, self.C = float(a), float(b), float(c)
        self.R = None  # Rotation matrix
        self.hasR = False

    def __repr__(self):
        return "Pose(X={:.2f}, Y={:.2f}, Z={:.2f}, A={:.2f}, B={:.2f}, C={:.2f})".format(
            self.X, self.Y, self.Z, self.A, self.B, self.C
        )


class KinematicSolver:
    """Object-Oriented Kinematic Solver for a 6-DOF manipulator."""
    
    def __init__(self, L_BS=0.109, D_BS=0.035, L_AM=0.146, L_FA=0.115, D_EW=0.052, L_WT=0.072):
        self.config = {
            'L_BASE': L_BS,
            'D_BASE': D_BS,
            'L_ARM': L_AM,
            'L_FOREARM': L_FA,
            'D_ELBOW': D_EW,
            'L_WRIST': L_WT
        }
        
        # DH Table: [theta_offset, d, a, alpha]
        self.dh_table = [
            [0.0,            self.config['L_BASE'],    self.config['D_BASE'], -math.pi/2],
            [-math.pi/2,     0.0,                      self.config['L_ARM'],  0.0],
            [math.pi/2,      self.config['D_ELBOW'],   0.0,                   math.pi/2],
            [0.0,            self.config['L_FOREARM'], 0.0,                   -math.pi/2],
            [0.0,            0.0,                      0.0,                   math.pi/2],
            [0.0,            self.config['L_WRIST'],   0.0,                   0.0]
        ]

    def _compute_dh_matrix(self, theta_q, d, a, alpha):
        """Computes the transformation matrix for a single link."""
        # T = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
        # However, following the C++ implementation:
        cosq = math.cos(theta_q)
        sinq = math.sin(theta_q)
        cosa = math.cos(alpha)
        sina = math.sin(alpha)
        
        return Matrix([
            [cosq, -cosa * sinq, sina * sinq, a * cosq],
            [sinq, cosa * cosq, -sina * cosq, a * sinq],
            [0.0,  sina,         cosa,         d],
            [0.0,  0.0,          0.0,          1.0]
        ])

    def solve_fk(self, joints: Joints) -> Pose:
        """Solves Forward Kinematics given joint angles (in radians)."""
        t_total = Matrix.identity()
        
        for i in range(6):
            theta_q = joints.a[i] + self.dh_table[i][0]
            d = self.dh_table[i][1]
            a = self.dh_table[i][2]
            alpha = self.dh_table[i][3]
            
            t_link = self._compute_dh_matrix(theta_q, d, a, alpha)
            t_total = t_total * t_link
            
        # Extract X, Y, Z
        x = t_total.data[0][3]
        y = t_total.data[1][3]
        z = t_total.data[2][3]
        
        # Convert Rotation Matrix to Euler Angles (ZYX order as in C++)
        # R = [ [r00, r01, r02], [r10, r11, r12], [r20, r21, r22] ]
        # In our 4x4: r00=data[0][0], r01=data[0][1], r02=data[0][2], etc.
        r06 = [
            t_total.data[0][0], t_total.data[0][1], t_total.data[0][2],
            t_total.data[1][0], t_total.data[1][1], t_total.data[1][2],
            t_total.data[2][0], t_total.data[2][1], t_total.data[2][2]
        ]
        
        euler = self._rot_mat_to_euler(r06)
        
        output_pose = Pose(x, y, z, math.degrees(euler[0]), math.degrees(euler[1]), math.degrees(euler[2]))
        output_pose.R = r06
        output_pose.hasR = True
        return output_pose

    def _rot_mat_to_euler(self, r):
        """Converts rotation matrix to Euler angles (C, B, A in radians)."""
        # Matches C++ RotMatToEulerAngle logic
        if abs(r[6]) >= 1.0 - 0.0001:
            if r[6] < 0:
                a_angle = 0.0
                b_angle = math.pi/2
                c_angle = math.atan2(r[1], r[4])
            else:
                a_angle = 0.0
                b_angle = -math.pi/2
                c_angle = -math.atan2(r[1], r[4])
        else:
            b_angle = math.atan2(-r[6], math.sqrt(r[0]*r[0] + r[3]*r[3]))
            cb = math.cos(b_angle)
            a_angle = math.atan2(r[3]/cb, r[0]/cb)
            c_angle = math.atan2(r[7]/cb, r[8]/cb)
            
        return [c_angle, b_angle, a_angle]
