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

    DRIVE --> SETTLE: within pos_tol
    DRIVE --> BRAKE: heading error above realign_threshold
    DRIVE --> IDLE: no drive progress

    BRAKE --> ALIGN: stopped

    SETTLE --> ORIENT: stopped within pos_tol
    SETTLE --> CREEP: stopped off the point
    SETTLE --> IDLE: no creep attempts left

    CREEP --> SETTLE: close enough, passed it, or timed out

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
    note right of BRAKE
        Ramps the speed down to zero and waits
        until the robot has really stopped.
    end note
    note right of SETTLE
        Finishes the stop, waits for a measured stop,
        then checks the distance to the goal.
    end note
    note right of CREEP
        Faces the goal, then drives at creep_speed.
        Backwards if the goal is behind the robot.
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
| BRAKE | Ramps the speed down to zero before a re-align | decreasing speed |
| SETTLE | Finishes the stop, waits for a measured stop, then checks the distance | speed to zero |
| CREEP | Faces the goal, then moves slowly toward it (backwards if it is behind) | small speed, turn rate |
| ORIENT | Turns in place to the final yaw | turn rate only |
| IDLE | Waits for a goal | zero |

## When a goal fails

| From | Condition |
|---|---|
| any | no odometry for `odom_timeout` |
| ALIGN, ORIENT | state lasts longer than `max_state_time` |
| DRIVE | no distance progress for `progress_timeout` while driving |
| SETTLE | still off the point after `max_creeps` attempts |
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
