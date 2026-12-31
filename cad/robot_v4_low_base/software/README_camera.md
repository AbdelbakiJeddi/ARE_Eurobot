# Camera and wall detection

Same camera and bracket as before, updated for the vacuum head and the side arms.

## Task 3: camera
| | A. Fixed on the roof (chosen) | B. On the moving head |
|---|---|---|
| Lens position | x=117, y=0, z=328.5, 29 degrees down | x=152, y=0, z=235, 11 degrees down |
| Lens to wall to see all of it, Camera Module 3 Wide | 184 mm (use 215) | 248 mm |
| Same with Camera Module 2 | 350 mm, tilt 20 | 371 mm |
| Cable | does not move | bends with 105 mm of lift and the wrist |
| In the head's swept circle | no | yes |

**Chosen: A, with the Raspberry Pi Camera Module 3 Wide** (102 x 67 degrees). It sees the wall from closer, nothing moves, it adds no weight to the head, and the picture never turns.

- No camera on this robot can see the whole wall once it is at x=160: it is too close and the cups touch it. So the picture is taken 175 mm earlier, with the wall's near face at x=335. There it covers 320 x 330 mm plus 30 mm on each side, with 4 degrees to spare. The parked arms do not hide any of it.
- The bracket uses the four roof screws of the two rod caps, 4 mm longer. Its top is at z=347.6, below the 350 limit and below the lidar's beam.
- **Cable:** down behind the camera, under the bracket, over the roof to the free slot at (29, -100), then down to the Pi 5. That is about 400 mm: buy the 500 mm cable with the 22-pin end. If your v4 roof has no slot there, make a 20 x 6 mm one.
- Camera Module 2 also fits: print `camera_bracket_for_v2_camera` and take the picture 350 mm from the wall.

**Software.** Each stone has ArUco tag 13 (4x4, 80 mm) on its long faces. `wall_pose.py` finds the three tags and fits one position to all of them:
1. Drive until the wall is about 218 mm from the lens, lift at 0, arms parked. Stop and take a picture.
2. No tag, or fewer than three: not a wall seen from its long side. Look from another side.
3. Tag turned a quarter: the stone stands on its end. Skip it.
4. Yaw above 2 degrees or offset above 10 mm: turn and shift the robot, then look again. Smaller errors are fine: the side arms centre the stack.
5. Otherwise open the arms and drive the distance it gives.

On 40 simulated pictures the worst error was 1.2 mm in distance, 0.8 mm sideways and 0.24 degrees. A real camera must be calibrated first, and will do a little worse.

