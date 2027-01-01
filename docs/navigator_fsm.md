# Navigator state machine

`navigator_node` runs this for every goal it receives. Code: `src/myrobot_control/myrobot_control/fsm.py`.
Parameters: `src/myrobot_control/config/navigator.yaml`.

```mermaid
stateDiagram-v2
    direction TB
    [*] --> ALIGN: new goal
    [*] --> SETTLE: new goal, already within pos_tol

    ALIGN --> DRIVE: facing the goal
    ALIGN --> IDLE: turn timed out

    DRIVE --> SETTLE: within pos_tol, passed the point, or pushed off course
    DRIVE --> IDLE: no drive progress

    SETTLE --> ORIENT: stopped within pos_tol
    SETTLE --> ALIGN: pushed, or stopped off the point
    SETTLE --> IDLE: no corrections left

    ORIENT --> IDLE: facing the final yaw
    ORIENT --> IDLE: final turn timed out

    IDLE --> [*]

    note right of ALIGN
        Turns in place to face the goal.
    end note
    note right of DRIVE
        Drives straight at the profiled speed,
        steering to hold the line to the goal.
    end note
    note right of SETTLE
        Finishes the stop, waits for a measured stop,
        then checks the distance to the goal.
    end note
    note right of ORIENT
        Turns in place to the final yaw.
    end note
```

A goal sent with `backward: true` runs the same states, but the robot turns its back to the goal and drives in reverse. The final yaw is still where its front points.

A goal only succeeds from **ORIENT**. From any state it fails and goes to **IDLE** when the odometry goes stale or the goal is cancelled.

## States

| State | What the robot does | Commanded |
|---|---|---|
| ALIGN | Turns in place to face the goal point | turn rate only |
| DRIVE | Drives straight with the speed profiler, steering to hold the line | speed and turn rate |
| SETTLE | Finishes the stop, waits for a measured stop, then checks the distance | speed to zero |
| ORIENT | Turns in place to the final yaw | turn rate only |
| IDLE | Waits for a goal | zero |

## Stopping on the point

The speed follows `v = -a·dt + √((a·dt)² + 2·a·d)`. The `a·dt` part leaves room for the distance driven before the next command. The motors also react late, so the distance `d` is counted `brake_lead` (0.1 s) of driving shorter than it is. Raise `brake_lead` if the robot rolls past the point, lower it if it crawls at the end.

DRIVE ends within `pos_tol`, or when the robot is near the point (3 × `pos_tol`) but moving away from it. SETTLE then waits for a real stop and measures:

- within `pos_tol`: ORIENT.
- pushed more than `realign_threshold` off course: ALIGN again. This is not limited.
- stopped off the point: ALIGN again, at most `max_corrections` (2) times. It drives backwards if the point is behind.

## When a goal fails

| From | Condition |
|---|---|
| any | no odometry for `odom_timeout` |
| ALIGN, ORIENT | state lasts longer than `max_state_time` |
| DRIVE | less than `progress_epsilon` closer in `progress_timeout` |
| SETTLE | still off the point after `max_corrections` corrections |
| any | goal cancelled |
| any | blocked: the robot is told to move but almost does not |

## Blocked

The robot is blocked when, for `blocked_time` (0.3 s), it moves slower than `blocked_ratio` (25 %) of the wanted speed. This is checked while driving faster than `blocked_min_v` (0.1 m/s) or turning faster than `blocked_min_w` (0.5 rad/s), so a slow touch of a wall never counts. The result then has `blocked: true`.

It cannot see wheels that spin in place while driving, because the encoders still count.

## Nearly there

The feedback field `nearly_there` becomes true when about `nearly_there_time` (0.5 s) of driving and final turning is left. Stopping and checking come on top, so the goal usually ends a little later. It can become false again after a bump: use it to prepare something, not to touch stones.

## Rerun the simulation

```bash
python3 tools/sim_nav.py
```
