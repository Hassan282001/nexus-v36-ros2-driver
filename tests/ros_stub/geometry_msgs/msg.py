class Vector3:
    def __init__(self, **kw):
        self.x = kw.get('x', 0.0)
        self.y = kw.get('y', 0.0)
        self.z = kw.get('z', 0.0)
        for k in kw: assert hasattr(self, k), k

class Twist:
    def __init__(self, **kw):
        self.linear = kw.get('linear', Vector3())
        self.angular = kw.get('angular', Vector3())
        for k in kw: assert hasattr(self, k), k

class Point:
    def __init__(self, **kw):
        self.x = kw.get('x', 0.0)
        self.y = kw.get('y', 0.0)
        self.z = kw.get('z', 0.0)
        for k in kw: assert hasattr(self, k), k

class Quaternion:
    def __init__(self, **kw):
        self.x = kw.get('x', 0.0)
        self.y = kw.get('y', 0.0)
        self.z = kw.get('z', 0.0)
        self.w = kw.get('w', 1.0)
        for k in kw: assert hasattr(self, k), k

class Pose:
    def __init__(self, **kw):
        self.position = kw.get('position', Point())
        self.orientation = kw.get('orientation', Quaternion())
        for k in kw: assert hasattr(self, k), k

class PoseWithCovariance:
    def __init__(self, **kw):
        self.pose = kw.get('pose', Pose())
        for k in kw: assert hasattr(self, k), k

class TwistWithCovariance:
    def __init__(self, **kw):
        self.twist = kw.get('twist', Twist())
        for k in kw: assert hasattr(self, k), k
