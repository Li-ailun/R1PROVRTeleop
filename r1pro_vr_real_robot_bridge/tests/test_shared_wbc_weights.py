import os
import re
import unittest
from pathlib import Path


class SharedWbcWeightTests(unittest.TestCase):
    def test_all_fourteen_arm_input_weights_are_equal(self):
        config = Path(os.environ["R1PRO_WBC_ROOT"]) / "config/omni_mobile_humble.info"
        text = config.read_text(encoding="utf-8")
        values = {
            int(index): float(value)
            for index, value in re.findall(
                r"\((\d+),(?:\1)\)\s+([0-9.eE+-]+)\s*;\s*(?:left|right)_arm_joint\d",
                text,
            )
        }
        self.assertEqual(set(values), set(range(4, 18)))
        self.assertTrue(all(values[index] == 0.11 for index in range(4, 18)), values)


if __name__ == "__main__":
    unittest.main()
