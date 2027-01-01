import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.match_start import GYRO_WAIT, MatchStart


class TestMatchStart(unittest.TestCase):
    def setUp(self) -> None:
        self.gate = MatchStart()
        self.now = 0.0
        self.have = dict(missing="", gyro=True, choice="yellow:route", cord_in=True)

    def tick(self, count=5, **changes):
        self.have.update(changes)
        gone = []
        for _ in range(count):
            self.now += 0.02
            self.status, go = self.gate.step(self.now, **self.have)
            gone.append(go)
        return gone.count(True)

    def test_order_up_to_the_cord(self) -> None:
        self.tick(missing="encoders", gyro=False, choice="", cord_in=False)
        self.assertEqual(self.status, "WAITING:encoders")
        self.tick(missing="")
        self.assertEqual(self.status, "WAITING:gyro")
        self.tick(gyro=True)
        self.assertEqual(self.status, "CHOOSE:yellow or blue")
        self.tick(choice="blue:route")
        self.assertEqual(self.status, "WAITING:cord")
        self.assertEqual(self.tick(cord_in=True), 0)
        self.assertEqual(self.status, "READY:blue:route")
        self.assertEqual(self.tick(cord_in=False), 1)

    def test_missing_cord_never_starts(self) -> None:
        self.assertEqual(self.tick(200, cord_in=False), 0)
        self.assertEqual(self.status, "WAITING:cord")

    def test_cord_pulled_too_early_must_be_put_back(self) -> None:
        for early in (dict(missing="encoders"), dict(gyro=False), dict(choice="")):
            with self.subTest(early=early):
                self.setUp()
                self.assertEqual(self.tick(**early), 0)
                self.assertEqual(self.tick(cord_in=False), 0)
                self.assertEqual(self.tick(missing="", gyro=True, choice="yellow:route"), 0)
                self.assertEqual(self.status, "WAITING:cord")
                self.assertEqual(self.tick(cord_in=True), 0)
                self.assertEqual(self.tick(cord_in=False), 1)

    def test_bouncing_contact_does_not_start(self) -> None:
        self.tick()
        for _ in range(20):
            self.assertEqual(self.tick(2, cord_in=False), 0)
            self.assertEqual(self.tick(2, cord_in=True), 0)
        self.assertEqual(self.tick(3, cord_in=False), 1)

    def test_choice_can_change_until_the_cord_is_pulled(self) -> None:
        self.tick()
        self.tick(choice="blue:route")
        self.assertEqual(self.status, "READY:blue:route")
        self.assertEqual(self.tick(cord_in=False), 1)

    def test_broken_gyro_does_not_block_the_match(self) -> None:
        self.tick(gyro=False)
        self.assertEqual(self.status, "WAITING:gyro")
        self.now += GYRO_WAIT
        self.tick()
        self.assertEqual(self.status, "READY:yellow:route:no gyro")
        self.assertEqual(self.tick(cord_in=False), 1)

    def test_starts_only_once(self) -> None:
        self.tick()
        self.assertEqual(self.tick(200, cord_in=False), 1)
        self.tick(cord_in=True)
        self.gate.reset()
        self.assertEqual(self.tick(200, cord_in=False), 0)


if __name__ == "__main__":
    unittest.main()
