import math

class Matrix:
    """A custom 4x4 Matrix class for robotic transformations."""
    
    def __init__(self, data=None):
        if data is None:
            self.data = [[0.0] * 4 for _ in range(4)]
        else:
            self.data = data

    @classmethod
    def identity(cls):
        """Returns a 4x4 identity matrix."""
        return cls([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    def __add__(self, other):
        result = [[self.data[i][j] + other.data[i][j] for j in range(4)] for i in range(4)]
        return Matrix(result)

    def __sub__(self, other):
        result = [[self.data[i][j] - other.data[i][j] for j in range(4)] for i in range(4)]
        return Matrix(result)

    def __mul__(self, other):
        """Matrix multiplication or Matrix-Vector multiplication."""
        if isinstance(other, Matrix):
            result = [[0.0] * 4 for _ in range(4)]
            for i in range(4):
                for j in range(4):
                    for k in range(4):
                        result[i][j] += self.data[i][k] * other.data[k][j]
            return Matrix(result)
        elif isinstance(other, (list, tuple)) and len(other) == 4:
            result = [0.0] * 4
            for i in range(4):
                for k in range(4):
                    result[i] += self.data[i][k] * other[k]
            return result
        else:
            raise TypeError("Unsupported operand type for *: 'Matrix' and '{}'".format(type(other)))

    @staticmethod
    def rotate_x(theta):
        return Matrix([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, math.cos(theta), -math.sin(theta), 0.0],
            [0.0, math.sin(theta), math.cos(theta), 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    @staticmethod
    def rotate_y(theta):
        return Matrix([
            [math.cos(theta), 0.0, math.sin(theta), 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-math.sin(theta), 0.0, math.cos(theta), 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    @staticmethod
    def rotate_z(theta):
        return Matrix([
            [math.cos(theta), -math.sin(theta), 0.0, 0.0],
            [math.sin(theta), math.cos(theta), 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    @staticmethod
    def translate(x, y, z):
        return Matrix([
            [1.0, 0.0, 0.0, x],
            [0.0, 1.0, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0]
        ])

    def __repr__(self):
        return "\n".join(["\t".join(["{:.4f}".format(val) for val in row]) for row in self.data])
