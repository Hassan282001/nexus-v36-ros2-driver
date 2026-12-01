from std_msgs.msg import Header
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance

class Odometry:
    def __init__(self, **kw):
        self.header = kw.get('header', Header())
        self.child_frame_id = kw.get('child_frame_id', '')
        self.pose = kw.get('pose', PoseWithCovariance())
        self.twist = kw.get('twist', TwistWithCovariance())
        for k in kw: assert hasattr(self, k), k
