# Robot v4, low base, box gripper

v4 upper body, camera holder, low base, and a new gripper that holds, carries and turns three boxes.
Checked on the computer only. Nothing is built. Ask someone qualified to check it before you build it or run it near people.

Axes: x forward, y left, z up, in mm. 0 = table under the wheel axle.

| File | What |
|---|---|
| `assembly/robot_v4_low_base.step` / `.FCStd` | Whole robot, arms parked |
| `assembly/robot_holding_3_boxes.step` | The same robot holding three boxes, ready to drive |
| `parts/`, `laser_dxf/` | Every part of the robot: printed, laser cut and bought |
| `parts_list.csv` | What to print, cut and buy |
| `renders/` | Pictures |
| `pami/`, `graal/`, `print/` | The PAMI, the Grail, and the Grail print plate |
| `software/` | Wall detection with the camera |
| `simple_wheels/` | Hub and open mould for the 66 mm and 41 mm (PAMI) wheels |
| `tests/` | Movement test and its results |
| `source/` | Input files of the build script. Do not delete |
| `build_low_base.py` | Builds everything. Sizes are at the top |

**After a design change**, also run `../robot_base/make_urdf.py`. It updates the robot model (URDF) in the robot software from `assembly/robot_v4_low_base.step`.

## The gripper

| Part | Job |
|---|---|
| **Vacuum head**, on the lift and the wrist | 6 bought 20 mm cups, 2 per box, on a flat 6 mm plywood plate. Takes, lifts, turns and releases the boxes. Each box has its own pump, valve and sensor, so you can drop one and keep the others |
| **Rubber rails** on the head | The cups pull the boxes back about 4 mm onto two flat rails, so the stack cannot swing on soft cups |
| **Two side arms**, on the body | Rigid arms with one rubber pad per box. They centre the stack, hold it while the vacuum takes it, and hold it again while the robot drives |

**Why two equal cups per box.** On the gate the head must stay below 350 mm, so only a 20 mm cup fits at the top. All rows use the same cup, so every box gets the same hold and you buy one type. Two cups pull less than three, but still about 9 times the weight of a box at -50 kPa.

### Sequence

Arm angle: 0 = closed on the boxes, 8 = just open, 180 = parked. Both arms can move together.

| Step | Lift | Arms | Vacuum |
|---|---|---|---|
| 1. Drive to the stack until the cups touch it (its face is then at x = 161) | 0 | 180 | off |
| 2. Close both arms. They centre the stack | 0 | 0 | off |
| 3. Vacuum on. Wait until all three sensors read about -35 kPa or lower | 0 | 0 | on |
| 4. Open to 8, lift 15, close again | 15 | 0 | on |
| 5. **Drive.** The boxes are 15 mm off the table and held twice | 15 | 0 | on |
| 6. In the zone: stop, park the arms, lift | 78 (70 to 88) | 180 | on |
| 7. Turn 90 degrees | 78 | 180 | on |
| 8. Lower, vent the box you want to leave, drive back | 0 | 180 | off |

- Never lift with the arms closed: they rub on the boxes and can pull them off the cups.
- Turn only between lift 70 and 88. Lower, the boxes can touch the table. Higher, the head passes 350 mm.
- Turned 90 degrees, the boxes hang 5 mm above the table and drop that far when you vent them. In simulation they stay standing.
- **Gate:** lift 104 with the head upright. The bottom of the top box is then at 324, 4 mm above the pillars. Lower to 100 and vent. Above 104 the head passes the 350 mm limit.
- While you carry boxes, the two front corner distance sensors see them. Ignore those two.
- The boxes reach 270 mm in front of the axle, so a turn on the spot needs a free circle of about 630 mm.

### Building it
- **Head:** nothing here is printed. Cut the plate, the round spacer and four rail strips from 6 mm plywood.
  1. Glue two rail strips on top of each other on each side of the plate. Glue two layers of 2 mm rubber (4 mm in total) on each rail.
  2. Push each cup thread through its 5.3 mm hole and screw the hose elbow on from behind. The elbow clamps the cup. Use thread seal.
  3. Put the spacer between the plate and the wrist hub, large hole over the servo screws. Four M3 x 16 with washers go through both.
  4. Join the two elbows of one row with a T piece: one row = one box = one pump, valve and sensor. The two windows in the plate let the hoses through.
- **Arms:** print them flat on the back. The servo disc goes under the arm with four M3 x 8. The steel pin at the top also keeps the arm down on the servo.
- **Brackets:** each servo bracket has two M4 screws in the base plate and two in the side panel. The base plate and both side panels are new: use the new DXF files.
- **Hoses** (not drawn in the CAD): bundle the three hoses with spiral wrap. Lead them down through the gap in front of the deck to a clip on the base plate, just in front of the battery. Leave about 300 mm free between the clip and the head. Pull the loop back over the battery with a thin elastic cord, so it never hangs out at the front. Move the lift and the head by hand through the whole range before you use the motors.
- **Spares:** print one extra arm and one extra top bracket for each side. The top bracket is weaker than the arm: by calculation it may break at roughly 60 N sideways on the pin, for example in a crash.
- **Wiring:** pump and vent valve of one box share one output of an L298N board. Then power off = release. Check that your valve opens the hose to the air when it has no power. One board does all three boxes. It takes about 2 V, so test the vacuum with the board in place.
- **Sensors:** three analog vacuum sensors need three free Pico ADC pins, and must stay below 3.3 V.

### Numbers (calculated, not measured)
| | |
|---|---|
| Pull on one box (2 cups) at -50 kPa | about 8 N. A box weighs 0.9 N |
| Safety against the bottom box tipping off | 3.2 at -50 kPa, 2.3 at -35 kPa, 1.3 at -20 kPa |
| Safety against the top box tipping off, alone at the gate | 2.1 at -50 kPa, 1.5 at -35 kPa. **At -20 kPa it falls (0.8)** |
| Arms alone, vacuum lost | hold about 6 N by friction (0.5 assumed). Three boxes weigh 2.7 N |
| Arm servo | about 4 kg.cm of the 9 to 11 of an MG996R |
| Arm bending (stress calculation, PETG) | 0.1 mm in a normal grip. Under 1 mm if the servo stalls on one pad, with about 3 MPa of stress. Printed PETG takes about 20 or more |
| Space around the robot (rule F.3) | 1182 mm at the start (limit 1200), 1365 mm at most while the arms move (limit 1400) |

With three held boxes counted, the perimeter would be 1431 mm. **Ask the referees (ATR) whether held boxes count.**

### Tested in simulation
Physics model with estimated weights, friction 0.6 on boxes and pads, and about 7 to 8 N of suction per box (two cups at about -45 to -50 kPa). Real tests must confirm it.

| Held by | Movement | Boxes slipped |
|---|---|---|
| Cups and arms | Start and stop at 1 and at 3 m/s2 | 0 |
| Cups and arms | Half turn on the spot in 1.2 s | 1 mm |
| Cups only | Start and stop at 3 m/s2 | 1 mm |
| Cups only, weak pump (-20 kPa) | Start and stop at 1 m/s2 | **The bottom box fell.** Keep the arms closed while driving, and test the pump first |
| Arms only, vacuum lost | 1 and 3 m/s2, quarter turn | 3 mm or less in 3 s |

The arms also centre the stack: 20 mm to the side, or 15 mm and 4 degrees turned, ends within 1 mm of the middle.

### Test first
1. **Servos:** the arms need 180 degrees to park. Many MG996R only turn about 120. The robot still meets the 1200 mm start limit with the arms parked at 160, but not below.
2. **Pads:** press one pad 4 mm on a kitchen scale. It should read about 150 to 250 g. If it reads more, use shorter pieces.
3. **Vacuum:** put one cup on a real box, on the sticker and on bare cardboard, and read the sensor. Bare cardboard leaks.
4. **Hold:** hang three boxes on the head for 60 seconds, then shake the robot by hand.
5. **Grail lift:** turn the motor by hand first, all the way up and down with the Grail on the fork. Then use the motor.

## Grail lift
The old fork jammed: in simulation it stopped at 55 mm, under the arch of the rear panel. What changed:

| Part | Change |
|---|---|
| **Fork** | Wall 3 mm further back, no round corner above the prongs, wider prongs, and two M3 screws low in the wall to adjust it |
| **Rear panel** | Now two halves, open up to the roof. A strip 40 mm high joins them on the outside, at the top |
| **Roof flaps** | The ridge is sloped, so it steers the foot of the Grail to the middle |

- **Adjust the fork before the first try.** Put it on the rail with no Grail. Turn the two M3 screws in until the tips of the prongs stand 1.0 to 1.9 mm higher than their base. With the Grail on it they are then about level. In simulation the lift jams at 202 mm without this.
- The fork travels 317 mm. Come down slowly: the flaps must close under the Grail first.
- **Motor:** the N20 must turn both ways, so it has its own L298N board. The code for it is not written yet.
- In simulation 14 of 14 cases worked: loose and tight fork, smooth and rough plastic, a turned Grail, a Grail 0.6 mm too big or too small, and one of 120 g. The rougher the plastic, the harder the motor works: 3 to 8 N in most cases, 15 N in the worst.
- **The lift does not work in real life until you have tried it.** Print the fork and flaps first and test them by hand.

## Base
- Plate top 13.05 mm, underside 7.05 mm above the table. Motors on top. Posts 286 mm (were 237). Deck and roof did not move.
- **Four CY-15A casters** on printed spacers: front (112, +-75) touch the table, rear (-100, +-75) hang 0.8 mm above it.
- Do not close the rear gap: at 0.3 mm the casters carry the robot and the drive wheels slip.
- Movement test with three boxes held: 0.03 degrees of rocking at 1 m/s2 with a smooth start. The wheels start to slip at about 2.5 m/s2. **Drive at 1 m/s2 or less with boxes.**

## Simple silicone wheel
Three prints: hub (PETG), mould base and mould ring (PLA). No lid, syringe or vents.
1. Rub a thin film of petroleum jelly on the base and the inside of the ring. Keep it off the hub.
2. Put the hub on the base, small-hole side up as printed: the wide shallow recess goes on the round boss. Clamp it with one M6 x 25 bolt and nut (66 mm wheel). Cover the middle with tape.
3. Slide the ring over the step of the base.
4. Pour silicone slowly at one point into the 6 mm gap until it is full. Tap the mould for a minute. Scrape the top flat with a ruler.
5. When cured, pull the ring off, undo the bolt, push the wheel off the base. Trim the edge.

About 25 g per 66 mm wheel (Shore 35A-40A), 15 g per 41 mm wheel, with some spare.
Grooves in the hub lock the silicone, so no glue is needed.
The 66 mm wheel bolts to a bought 6 mm flange coupling (drawn: 22 mm flange, 4 x M3 on 16 mm, 12 mm long) with 4 x M3. **Measure yours first.** The 41 mm hub pushes onto the N20 D shaft.

## Measure before cutting
Motor bracket shaft height (19.95 drawn; it sets the plate height), caster height (21), flange coupling, battery (1 mm of free space behind it), servo range, the L298N boards (43 x 43 mm), and one real suction cup with its hose fitting:
- **Cup** (drawn: 20 mm, 20.2 mm high, M5 thread). If the height is different, change `CUP_H` and `RUBBER` so that `SQUEEZE` stays between 3 and 4.5 mm. If the thread is different, change the 5.3 mm holes before you cut the plate.
- **Hose fitting:** it may stick out 8 mm at most behind the plate. A longer one hits the deck when the head turns.
