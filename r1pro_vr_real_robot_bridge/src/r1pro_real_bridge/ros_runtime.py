"""Keep ROS shutdown separate from runtime failures in bridge processes."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation


def run_node(factory):
    rclpy.init()
    try:
        node = factory()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except rclpy_implementation.RCLError as error:
            # Humble can tear down the context just before creating a wait set.
            if rclpy.ok() or "context is not valid" not in str(error):
                raise
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
