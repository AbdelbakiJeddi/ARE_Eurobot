# Robot panel

One web page to plan a mission, watch the robot and tune it. It is off in a match.

## Try it on a computer, without ROS and without a robot

```bash
sudo apt install python3-yaml python3-numpy
python3 src/myrobot_panel/myrobot_panel/server.py
```

Open <http://localhost:8080>. A simulated robot takes the place of the real one. Its wheels are an example motor: use those numbers only to try the page.

## On the robot

1. Flash the tuning version of the motor board ([how](../myrobot_hardware/firmware/stm32f407_robot_control/README.md)). Its green LED blinks fast.
2. Start the robot: `ros2 launch myrobot_bringup real_robot.launch.py mode:=tuning` (add `launch_camera:=true` for the camera page).
3. Open `http://<address of the Raspberry Pi>:8080` on a laptop in the same Wi-Fi.

If it does not find this repo, add `project_dir:=/path/to/ARE_Eurobot`. Anyone in the same Wi-Fi can open the page, so use the team's own Wi-Fi.

For a match: flash the match version, check that the LED blinks slowly, and start with `mode:=match` (the default). The page does not run then.

## Pages

| Page | What it does |
| --- | --- |
| Strategy | draw the route, choose the actions, simulate it, save it as a mission file in `myrobot_bringup/missions` |
| Live | start a saved mission, compare wanted and real, save the log as CSV |
| Wheel tuning | test a wheel, measure kS and kV, save to `gains.h` |
| Drive tuning | three short tests for four navigator values, save to `navigator.yaml` |
| Camera | the picture with the found tags and the estimated wall position |

- The simulation runs the real `NavFSM` with the saved `navigator.yaml`, on a perfect robot that arrives exactly.
- A mission always uses the saved values. Values you try in a test are not saved until you press Save.
- An opened mission keeps the `start` of its file, and changing the colour mirrors it. A new mission starts in the middle of the home zone.
- After saving `gains.h`, build and flash. After saving `navigator.yaml`, run `colcon build`.
- **Stop the robot** stops the mission, the test and the wheels. A wheel or drive test also stops when the page is closed. This does not replace the emergency button.
- Walls are W1 to W10 and castles C1 to C5, counted from the own side. Blue is the mirrored route.

## Not on the real robot yet

`PICK_WALL`, `PLACE_WALL`, `CORRECT_TAG`, `CORRECT_EDGE`, the step back and going home in time are only simulated. The real robot just drives to these waypoints.

## Files

| File | Job |
| --- | --- |
| `table.py` | table, walls and robot shape, collisions, finding a free way |
| `simulate.py` | plays a mission with the real navigator |
| `files.py` | reads and writes missions, `gains.h` and `navigator.yaml`, with limits |
| `robot.py` | recording of a run, the simulated robot |
| `panel_node.py` | the same robot functions, over ROS |
| `server.py` | web server, no extra library |
| `web/` | the page. `arena.jpg`, the table picture from the official rules, is not in the repo: put your own copy here, or the map stays plain; `archivo.woff2` is a free font |
