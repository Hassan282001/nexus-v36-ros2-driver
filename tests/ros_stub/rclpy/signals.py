"""Stand-in for rclpy.signals (offline tests only)."""
import enum


class SignalHandlerOptions(enum.Enum):
    NO = 0
    SIGINT = 1
    SIGTERM = 2
    ALL = 3
