
_ok = False
def init(args=None, signal_handler_options=None):
    global _ok; _ok = True
def ok(): return _ok
def try_shutdown():
    global _ok; _ok = False
def spin(node): raise KeyboardInterrupt
