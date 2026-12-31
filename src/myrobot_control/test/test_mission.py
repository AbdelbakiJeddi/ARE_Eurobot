"""Unit tests for myrobot_control.mission."""

import pathlib
import sys
import tempfile
import unittest

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.mission import load_mission_file, load_mission_from_dict


class TestMissionLoader(unittest.TestCase):
    def test_load_named_and_inline_steps(self) -> None:
        yaml_text = """
mission: wall_run
points:
  quarry_1: {x: 0.8, y: 0.4}
  wall_zone: {x: 0.3, y: 0.9}
steps:
  - {goto: quarry_1, yaw: 0.0, hold: 0.5}
  - {goto: wall_zone, yaw: 1.5708, task: PLACE_WALL}
  - {name: throne, x: 0.0, y: 0.0, yaw: 3.14159, backward: true}
"""
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "mission.yaml"
            path.write_text(yaml_text, encoding="utf-8")
            mission = load_mission_file(path)

        self.assertEqual(mission.name, "wall_run")
        self.assertEqual(len(mission.steps), 3)
        self.assertEqual(mission.steps[0].name, "quarry_1")
        self.assertEqual((mission.steps[0].x, mission.steps[0].y), (0.8, 0.4))
        self.assertEqual(mission.steps[1].task, "PLACE_WALL")
        self.assertEqual(mission.steps[2].name, "throne")
        self.assertIsNone(mission.steps[2].task)
        self.assertEqual([s.backward for s in mission.steps], [False, False, True])

    def test_rejects_unknown_point_and_negative_hold(self) -> None:
        bad_ref = """
mission: bad
points: {a: {x: 0.0, y: 0.0}}
steps:
  - {goto: missing, yaw: 0.0}
"""
        with tempfile.TemporaryDirectory() as tmp:
            p = pathlib.Path(tmp) / "bad.yaml"
            p.write_text(bad_ref, encoding="utf-8")
            with self.assertRaises(ValueError):
                load_mission_file(p)

        for value in ("1", "'yes'"):
            with self.subTest(backward=value), self.assertRaises(ValueError):
                load_mission_from_dict(yaml.safe_load(
                    f"steps: [{{x: 0.0, y: 0.0, backward: {value}}}]"))

        bad_hold = """
mission: bad_hold
steps:
  - {x: 0.0, y: 0.0, yaw: 0.0, hold: -1.0}
"""
        with tempfile.TemporaryDirectory() as tmp:
            p = pathlib.Path(tmp) / "bad_hold.yaml"
            p.write_text(bad_hold, encoding="utf-8")
            with self.assertRaises(ValueError):
                load_mission_file(p)


if __name__ == "__main__":
    unittest.main()
