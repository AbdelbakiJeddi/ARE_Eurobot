# Robot base (Eurobot 2027)

Parametric FreeCAD model of the robot base. Edit `PARAMETERS` in `build_robot_base.py`, rebuild from this folder.

```bash
ROBOT_BASE_EXIT=1 xvfb-run -a freecad build_robot_base.py   # colors + renders/
freecadcmd build_robot_base.py                              # headless, prints checks
```

Frame: origin = floor between drive-wheel contacts (rotation center). +X fwd, +Y left, mm.

## Layout
| Item | Part | Key dims |
|---|---|---|
| Plate | 5 mm alu, 250 x 314, R20 | underside 17.6 mm above floor |
| Drive | 2x JGB37-520 + Hall encoder, team STEP model with its bracket, 85 mm wheel | axle centered, wheels at plate edge, track 260 mm |
| Casters | 2x ball caster, 27 mm steel ball (Souilah "Roue Folle a Bille Metal 27mm"), modelled in the script | through-plate mount, X = ±98, 2x M4 @ 36 mm, barrel Ø34 hole in plate |
| Sensors | MPU6050 IMU | |
| Deck | 4x M4 standoff, 80 mm | (±113, ±145) |

## Checks (script output)
- Start perimeter 1093.7 mm (limit 1200), 106 mm margin for actuators
- 0 interferences, all 4 ground contacts at z = 0

## Verify with caliper before cutting
Every value marked `VERIFY` in the script: `WHEEL_W`, the caster (it must fit under the plate), `STM32`, `L298N`, `BATT`.

## Encoders
| Where | Part | Resolution |
|---|---|---|
| Drive motors | JGB37-520 built-in Hall, 2-ch | 11 PPR motor side x4 x gear ratio (1:30 -> 1320 counts/wheel rev) |

## URDF
Build script also writes, into `src/myrobot_description`:
- `urdf/robot/robot_base_cad.xacro` (generated, do not hand-edit)
- `meshes/robot_base/*.stl`
`my_robot.urdf.xacro` includes it; it is now the only robot model file.
Bought-part masses = estimates in `MASS_FIXED`; weigh and edit.
