import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / "tools"))

try:
    import check_wheels
except ImportError as exc:
    raise unittest.SkipTest(f"pyserial missing: {exc}")


class TestCheckWheels(unittest.TestCase):
    def test_speed_uses_the_measured_ticks(self):
        samples = [(i * 0.02, (i * 20, i * -40), (0.0, 0.0)) for i in range(101)]
        turns_per_second = 1000.0 / 1320.0
        self.assertAlmostEqual(
            check_wheels.steady_speed(samples, 0, 1320.0), turns_per_second * 2 * math.pi, places=6
        )
        self.assertAlmostEqual(
            check_wheels.steady_speed(samples, 1, 1320.0), -turns_per_second * 4 * math.pi, places=6
        )

    def test_healthy_wheels_give_no_fault(self):
        self.assertIsNone(check_wheels.find_fault((2.0, 0.0), (280, 0), (140, 0), (2.0, 0.0)))
        self.assertIsNone(check_wheels.find_fault((-2.0, -2.0), (-280, -280), (-140, -140), (-2.0, -2.0)))
        self.assertIsNone(check_wheels.find_fault((2.0, 2.0), (0, 0), (None, None), (0.0, 0.0)))

    def test_faults_are_named(self):
        cases = {
            "runs away": ((2.0, 0.0), (-50, 0), (None, None), (-3.0, 0.0)),
            "counts nothing": ((0.0, 2.0), (0, 50), (0, 0), (0.0, 0.0)),
            "swapped": ((2.0, 0.0), (0, 60), (None, None), (0.0, 2.0)),
        }
        for words, case in cases.items():
            self.assertIn(words, check_wheels.find_fault(*case))


if __name__ == "__main__":
    unittest.main()
