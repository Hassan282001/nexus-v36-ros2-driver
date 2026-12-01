class Header:
    def __init__(self, **kw):
        self.stamp = kw.get('stamp', None)
        self.frame_id = kw.get('frame_id', '')
        for k in kw: assert hasattr(self, k), k

class Bool:
    def __init__(self, **kw):
        self.data = kw.get('data', False)
        for k in kw: assert hasattr(self, k), k

class Float32:
    def __init__(self, **kw):
        self.data = kw.get('data', 0.0)
        for k in kw: assert hasattr(self, k), k

class Float64:
    def __init__(self, **kw):
        self.data = kw.get('data', 0.0)
        for k in kw: assert hasattr(self, k), k

class String:
    def __init__(self, **kw):
        self.data = kw.get('data', '')
        for k in kw: assert hasattr(self, k), k

class Float32MultiArray:
    def __init__(self, **kw):
        self.data = kw.get('data', [])
        for k in kw: assert hasattr(self, k), k
