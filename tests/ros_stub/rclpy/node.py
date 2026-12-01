
import time
OVERRIDES = {}
class _P:
    def __init__(self, v): self.value = v
class _Logger:
    """Like rclpy's logger, refuses a different level from the same calling line of code
    (rclpy: 'Logger severity cannot be changed between calls'), found on the real ROS 2."""
    def __init__(self, sink): self.sink, self._site_level = sink, {}
    def _l(self, lvl, msg, **kw):
        import sys
        f = sys._getframe(2)
        site = (f.f_code.co_filename, f.f_lineno)
        if self._site_level.setdefault(site, lvl) != lvl:
            raise ValueError("Logger severity cannot be changed between calls.")
        self.sink.append((lvl, msg))
    def debug(self, m, **kw): self._l("debug", m)
    def info(self, m, **kw): self._l("info", m)
    def warning(self, m, **kw): self._l("warning", m)
    def error(self, m, **kw): self._l("error", m)
    def fatal(self, m, **kw): self._l("fatal", m)
class _Time:
    def __init__(self): self.nanoseconds = time.monotonic_ns()
    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)
class _Clock:
    def now(self): return _Time()
class _Pub:
    def __init__(self, t, topic): self.type, self.topic, self.msgs = t, topic, []
    def publish(self, m):
        assert isinstance(m, self.type), (type(m), self.type, self.topic)
        self.msgs.append(m)
REGISTRY = []
class _Future:
    def __init__(self, result): self._r = result; self._cbs = []
    def done(self): return True
    def cancelled(self): return False
    def exception(self): return None
    def result(self): return self._r
    def add_done_callback(self, cb): cb(self)
class _Client:
    def __init__(self, t, name): self.t, self.srv_name, self.calls = t, name, []
    def _find(self):
        for n in REGISTRY:
            if self.srv_name in n.srvs: return n.srvs[self.srv_name][1]
    def service_is_ready(self): return self._find() is not None
    def wait_for_service(self, timeout_sec=None): return self.service_is_ready()
    def call_async(self, req):
        self.calls.append(req)
        return _Future(self._find()(req, self.t.Response()))
class Node:
    def __init__(self, name):
        REGISTRY.append(self)
        self.name = name; self.params = {}; self.subs = {}; self.pubs = {}; self.srvs = {}; self.timers = []; self.log = []
    def _resolve(self, n):
        return f"/{self.name}/{n[2:]}" if n.startswith("~/") else n
    def declare_parameter(self, name, default, descriptor=None):
        assert name not in self.params, name
        assert isinstance(default, (bool, int, float, str, list)), (name, default)
        v = OVERRIDES.get(self.name, {}).get(name, default)
        self.params[name] = v
        return _P(v)
    def create_subscription(self, t, topic, cb, qos):
        self.subs.setdefault(self._resolve(topic), []).append((t, cb))
    def create_publisher(self, t, topic, qos):
        p = _Pub(t, self._resolve(topic)); self.pubs[p.topic] = p; return p
    def create_service(self, t, name, cb):
        self.srvs[self._resolve(name)] = (t, cb)
    def create_timer(self, period, cb):
        self.timers.append((period, cb))
    def create_client(self, t, name):
        return _Client(t, self._resolve(name))
    def get_logger(self):
        if not hasattr(self, "_logger_obj"):
            self._logger_obj = _Logger(self.log)
        return self._logger_obj
    def get_clock(self): return _Clock()
    def destroy_node(self): pass
