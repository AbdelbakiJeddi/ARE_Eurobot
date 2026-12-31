"""The robot model (URDF), the settings and the code must describe the same robot."""

import inspect
import math
import pathlib
import re
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml

SRC = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / "myrobot_hardware"), str(SRC / "myrobot_control")]

from myrobot_control.sim import SimRobot
from myrobot_hardware.kinematics import WheelOdometry

PACKAGE = SRC / "myrobot_description"
URDF = PACKAGE / "urdf" / "robot"
MESH_URI = "package://myrobot_description/"


def numbers(text: str) -> list[float]:
    return [float(value) for value in text.split()]


class TestRobotModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        top = ET.parse(URDF / "my_robot.urdf.xacro").getroot()
        files = [el.attrib["filename"] for el in top if el.tag.endswith("}include")]
        roots = [ET.parse(URDF / name).getroot() for name in files]
        cls.links = {el.attrib["name"]: el for root in roots for el in root.findall("link")}
        cls.joints = {el.attrib["name"]: el for root in roots for el in root.findall("joint")}
        cls.base = yaml.safe_load(
            (SRC / "myrobot_bringup" / "config" / "robot.yaml").read_text(encoding="utf-8")
        )["base_node"]["ros__parameters"]

    def wheel(self, side: str) -> tuple[float, float]:
        y = numbers(self.joints[f"{side}_wheel_joint"].find("origin").attrib["xyz"])[1]
        cylinder = self.links[f"{side}_wheel_link"].find("collision/geometry/cylinder")
        return y, float(cylinder.attrib["radius"])

    def test_wheel_size_is_the_same_everywhere(self) -> None:
        """Within 5 %: calibration on the real robot moves the settings a little."""
        (left_y, left_r), (right_y, right_r) = self.wheel("left"), self.wheel("right")
        self.assertEqual(left_r, right_r)
        model = {"wheel_radius": left_r, "wheel_separation": left_y - right_y}
        sources = {"robot.yaml": self.base}
        for cls in (WheelOdometry, SimRobot):
            args = inspect.signature(cls).parameters
            sources[cls.__name__] = {name: args[name].default for name in model}
        for source, values in sources.items():
            for name, size in model.items():
                self.assertAlmostEqual(values[name] / size, 1.0, delta=0.05, msg=f"{source}: {name}")

    def test_wheels_stand_on_the_floor(self) -> None:
        height = numbers(self.joints["base_joint"].find("origin").attrib["xyz"])[2]
        self.assertAlmostEqual(height, self.wheel("left")[1], places=6)

    def test_every_link_hangs_on_base_footprint_once(self) -> None:
        children = [el.find("child").attrib["link"] for el in self.joints.values()]
        parents = {el.find("parent").attrib["link"] for el in self.joints.values()}
        self.assertEqual(sorted(children + ["base_footprint"]), sorted(self.links))
        self.assertLessEqual(parents, set(self.links))

    def test_meshes_exist_and_none_is_left_over(self) -> None:
        used = {
            el.attrib["filename"].removeprefix(MESH_URI)
            for link in self.links.values()
            for el in link.iter("mesh")
        }
        present = {str(p.relative_to(PACKAGE)) for p in (PACKAGE / "meshes").rglob("*") if p.is_file()}
        self.assertEqual(used, present)

    def test_masses_and_inertias_are_possible(self) -> None:
        total = 0.0
        for name, link in self.links.items():
            inertial = link.find("inertial")
            if inertial is None:
                continue
            mass = float(inertial.find("mass").attrib["value"])
            ixx, iyy, izz = (float(inertial.find("inertia").attrib[k]) for k in ("ixx", "iyy", "izz"))
            self.assertGreater(mass, 0.0, name)
            self.assertGreater(min(ixx, iyy, izz), 0.0, name)
            self.assertLessEqual(2.0 * max(ixx, iyy, izz), (ixx + iyy + izz) * 1.0001, name)
            total += mass
        self.assertTrue(4.0 < total < 8.0, f"robot mass {total:.2f} kg")

    def test_gripper_starts_with_the_arms_parked(self) -> None:
        """Without joint states the arms must be drawn along the sides, not in front of the head."""
        for side, sign in (("left", 1.0), ("right", -1.0)):
            joint = self.joints[f"{side}_arm_joint"]
            self.assertIn("'fixed'", joint.attrib["type"])
            self.assertTrue(re.fullmatch(r"0 0 \$\{0 if movable else pi\}", joint.find("origin").attrib["rpy"]))
            self.assertEqual(numbers(joint.find("axis").attrib["xyz"]), [0.0, 0.0, sign])
        lift = self.joints["lift_joint"].find("limit").attrib
        self.assertEqual((float(lift["lower"]), float(lift["upper"])), (0.0, 0.105))

    def test_camera_looks_down_from_the_roof(self) -> None:
        text = (URDF / "camera.xacro").read_text(encoding="utf-8")
        value = {k: float(v) for k, v in re.findall(r'name="camera_(\w+)" value="([-\d.]+)"', text)}
        self.assertGreater(value["z"], 0.28)
        self.assertTrue(15.0 < math.degrees(value["pitch"]) < 45.0)


if __name__ == "__main__":
    unittest.main()
