#!/usr/bin/env python3

import math
import unittest

from arm_ocs2_spheres import ENTRY_FSM_SEQUENCE


class Ocs2EntrySequenceTest(unittest.TestCase):
    def test_ocs2_entry_does_not_request_home(self):
        self.assertEqual(ENTRY_FSM_SEQUENCE, (2, 3))
        self.assertNotIn(1, ENTRY_FSM_SEQUENCE)


if __name__ == "__main__":
    unittest.main()
