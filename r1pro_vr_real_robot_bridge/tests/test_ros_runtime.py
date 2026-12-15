from unittest.mock import Mock
import pytest
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation

from r1pro_real_bridge import ros_runtime


def spin_failure(monkeypatch, error, context_active):
    ros = Mock()
    ros.spin.side_effect = error
    ros.ok.return_value = context_active
    monkeypatch.setattr(ros_runtime, "rclpy", ros)
    return ros


@pytest.mark.parametrize("error", [KeyboardInterrupt(), ExternalShutdownException(),
                                   rclpy_implementation.RCLError("the given context is not valid")])
def test_shutdown_is_clean(monkeypatch, error):
    ros = spin_failure(monkeypatch, error, False)
    node = Mock()
    ros_runtime.run_node(lambda: node)
    node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()


def test_live_errors_propagate(monkeypatch):
    ros = spin_failure(monkeypatch, rclpy_implementation.RCLError("unexpected"), True)
    node = Mock()
    with pytest.raises(rclpy_implementation.RCLError, match="unexpected"):
        ros_runtime.run_node(lambda: node)
    node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()
