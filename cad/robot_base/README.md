# Robot CAD (Eurobot 2027)

The final robot: low base, four ball casters, a vacuum head on a lift, two side arms, and the Grail fork.
Checked on the computer only. Nothing is built yet, so measure the real parts.

| | |
|---|---|
| ![Parked](renders/1_robot_parked.png) | ![Holding three boxes](renders/2_holding_3_boxes.png) |
| ![Turning the boxes](renders/3_turning_the_boxes.png) | ![From below](renders/5_base_from_below_four_casters.png) |

| File | What |
|---|---|
| `robot_v4_low_base.step` | The whole robot, 145 named parts, arms parked |
| `robot_v4_low_base.FCStd` | The same robot, to open in FreeCAD |
| `make_urdf.py` | Makes the ROS robot model from that file |
| `renders/` | Pictures |

The design itself, with the print files, laser files and parts list, is in the team's CAD folder `robot_v4_low_base`. That folder is not in this repository.

## After a design change

```bash
freecadcmd make_urdf.py          # here: freecad freecadcmd make_urdf.py
bash ../../tools/run_tests.sh
```

If `robot_v4_low_base` sits next to this repository, the script first copies the new STEP file, FreeCAD file and pictures from it. It then writes, in `src/myrobot_description` (do not edit these by hand):

- `meshes/robot_base/*.stl`
- `urdf/robot/robot_base_cad.xacro`: body, wheels, casters, IMU and lidar frames
- `urdf/robot/gripper_cad.xacro`: lift, vacuum head, side arms, Grail fork

If the wheels change, also change `wheel_radius` and `wheel_separation` in `src/myrobot_bringup/config/robot.yaml`. The tests tell you if they no longer fit the model.

## Frames

x forward, y left, z up. `base_footprint` is on the floor in the middle between the drive wheels.

| Frame | x, y, z above the floor (mm) | What |
|---|---|---|
| `base_link` | 0, 0, 33 | Wheel axle |
| `left_wheel_link`, `right_wheel_link` | 0, ±132, 33 | 66 mm silicone wheels, 20 mm wide |
| `front_left_`, `front_right_caster_wheel_link` | 112, ±75, 7.9 | CY-15A ball, on the floor |
| `rear_left_`, `rear_right_caster_wheel_link` | -100, ±75, 8.7 | CY-15A ball, 0.8 mm above the floor |
| `grip_link` | 161, 0, 165 | Middle of the three boxes, on the face that the cups hold |
| `camera_link` | 117, 0, 328.5 | Lens, 29 degrees down (`camera.xacro`) |
| `laser_link` | 33.2, 3.2, 405 | Lidar beam |
| `imu_link` | 0, 0, 123 | Free spot on the deck. **The IMU board is not in the CAD yet** |

## Moving parts

| Joint | 0 is | Range | At the start |
|---|---|---|---|
| `lift_joint` | down | 0 to 0.105 m | 0 |
| `wrist_joint` | upright | 0 to 180° | 0 |
| `left_arm_joint`, `right_arm_joint` | closed on the boxes | 0 to 180° | 180° (parked) |
| `grail_fork_joint` | down | 0 to 0.317 m | 0 |

- No node reports these joints yet, so the model shows them fixed in the start pose. Once a node publishes them on `/joint_states`, load the model with `movable_gripper:=true`.
- Turn the head only between lift 0.070 and 0.088 m. Lower, the boxes can touch the table. Higher, the head passes 350 mm.
- Open the arms before the lift moves.
- Raise the Grail fork to 0.317 m: then the roof flaps close under the Grail. Lower it slowly.

## Weight

5.8 kg, centre 27 mm in front of the axle and 131 mm above the floor. Bought parts are estimates and cables are not counted: weigh the robot and correct `MASS` in the script.
