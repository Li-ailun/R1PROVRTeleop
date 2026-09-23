import signal
import unittest
from unittest.mock import Mock

from r1pro_real_bridge.ocs2_emergency_stop import SupervisorStopRequest


class SupervisorStopRequestTests(unittest.TestCase):
    def test_true_request_terminates_supervisor_once(self):
        kill = Mock()
        request = SupervisorStopRequest(1234, kill_fn=kill)

        self.assertTrue(request.trigger())
        self.assertFalse(request.trigger())

        kill.assert_called_once_with(1234, signal.SIGTERM)


if __name__ == "__main__":
    unittest.main()
