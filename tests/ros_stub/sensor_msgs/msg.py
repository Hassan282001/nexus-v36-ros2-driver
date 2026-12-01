from std_msgs.msg import Header

class JointState:
    def __init__(self, **kw):
        self.header = kw.get('header', Header())
        self.name = kw.get('name', [])
        self.position = kw.get('position', [])
        self.velocity = kw.get('velocity', [])
        self.effort = kw.get('effort', [])
        for k in kw: assert hasattr(self, k), k

class Joy:
    def __init__(self, **kw):
        self.header = kw.get('header', Header())
        self.axes = kw.get('axes', [])
        self.buttons = kw.get('buttons', [])
        for k in kw: assert hasattr(self, k), k

class JoyFeedback:
    TYPE_LED = 0
    TYPE_RUMBLE = 1
    TYPE_BUZZER = 2
    def __init__(self, type=0, id=0, intensity=0.0):
        self.type, self.id, self.intensity = type, id, intensity
class JoyFeedbackArray:
    def __init__(self, array=None): self.array = array or []
