"""Stop between callbacks so DDS is not torn down during a map update."""
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions


def run_node(factory):
    stopping = threading.Event()
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    def request_stop(signum, frame):
        stopping.set()
    for sig in previous:
        signal.signal(sig, request_stop)
    node = None
    try:
        # Default ROS signal handling can invalidate DDS handles mid-callback.
        # Own shutdown here; callbacks finish before destroy_node/try_shutdown.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = factory()
        while rclpy.ok() and not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
