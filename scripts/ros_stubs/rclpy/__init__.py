"""Minimal rclpy stand-in for software-in-the-loop tests. The simulation world installs _spin and _ok."""
_spin = None
_ok = lambda: True
def init(*a, **k): pass
def shutdown(): pass
def ok(): return _ok()
def spin_once(node, timeout_sec=0.0): return _spin(node, timeout_sec)
def spin(node): pass
