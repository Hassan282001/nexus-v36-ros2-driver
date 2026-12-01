class Time:
    def __init__(self, **kw):
        self.sec = kw.get('sec', 0)
        self.nanosec = kw.get('nanosec', 0)
        for k in kw: assert hasattr(self, k), k
