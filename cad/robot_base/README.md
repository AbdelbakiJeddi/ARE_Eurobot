# Robot base (Eurobot 2026)

Parametric FreeCAD model of the robot base. Edit `PARAMETERS` in `build_robot_base.py`, rebuild from this folder.

```bash
ROBOT_BASE_EXIT=1 xvfb-run -a freecad build_robot_base.py   # colors + renders/
freecadcmd build_robot_base.py                              # headless, prints checks
```

Frame: origin = floor between drive-wheel contacts (rotation center). +X fwd, +Y left, mm.

## Layout
| Item | Part | Key dims |
|---|---|---|
| Plate | 5 mm alu, 250 x 314, R20 | underside 20.9 mm above floor |
| Drive | 2x JGB37-520 + Hall encoder, 85 mm wheel | axle centered, wheels at plate edge, track 260 mm |
| Casters | 2x Pololu #955 (3/4" metal ball), official STEP in vendor/ | X = ±105, 2x M2 @ 15.5 mm |
| Sensors | MPU6050 IMU | |
| Electronics | RPi 5, Arduino Mega, 3S 2200 LiPo, driver zone, power zone | |
| Deck | 4x M4 standoff, 80 mm | (±113, ±145) |

## Checks (script output)
- Start perimeter 1093.7 mm (limit 1200), 106 mm margin for actuators
- 0 interferences, all 4 ground contacts at z = 0

## Verify with caliper before cutting
`GB_L`, `MOT_D`, `MOT_L`, `ENC_CAP_L`, `BOSS_D/L`, `WHEEL_W`, battery + driver size.

## Encoders
| Where | Part | Resolution |
|---|---|---|
| Drive motors | JGB37-520 built-in Hall, 2-ch | 11 PPR motor side x4 x gear ratio (1:30 -> 1320 counts/wheel rev) |

## URDF
Build script also writes, into `src/myrobot_description`:
- `urdf/robot/robot_base_cad.xacro` (generated, do not hand-edit)
- `meshes/robot_base/*.stl`
`my_robot.urdf.xacro` includes it. Old `my_robot_homemade.xacro` kept, include commented out.
Bought-part masses = estimates in `MASS_FIXED`; weigh and edit.
