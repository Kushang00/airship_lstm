# `flight_executor.py` — Async Flight State Machine

Owns the entire flight sequence from MAVSDK connect to post-disarm log.  
Imports only `logger_streams` — no waypoint math, no argparse.  
Called by `airship_logger.main()` via `asyncio.run(fx.run(...))`.

---

## Code structure

```
flight_executor.py
│
├── Constants
│   ├── MAVLink connection strings
│   ├── Flight timing constants
│   └── Waypoint convergence constants
│
├── get_px4_param_int(drone, name)          async — MAVSDK param read
├── stream_position_setpoint(drone, sp, t)  async — OFFBOARD heartbeat loop
│
├── Telemetry one-shot readers
│   ├── wait_for_position(drone)            async — EKF health gate
│   ├── wait_until_armed(drone)             async — arm state gate
│   ├── get_current_ned(drone)              async — single NED position read
│   └── get_current_attitude_deg(drone)     async — single attitude read
│
├── Pre-flight gates (block until safe to arm)
│   ├── wait_for_stable_attitude(drone, lock, ...)   async
│   └── wait_for_ekf_stable(drone, lock, ...)        async
│
├── Mission logic
│   └── wait_for_waypoint_reached(drone, lock, wp, ...)  async
│
├── connect_mavlink()                       sync — pymavlink connection
│
└── run(waypoints, fly, use_ros2, ...)      async — main entry point
```

---

## Constants reference

### MAVLink connection strings

```python
MAVLINK_CONNECTION          = "udp:127.0.0.1:14540"   # onboard port — preferred
MAVLINK_CONNECTION_FALLBACK = "udpin:0.0.0.0:14550"   # GCS port — fallback
```

`connect_mavlink()` tries these in order.  Change them for real-vehicle flights:

| Scenario | `MAVLINK_CONNECTION` value |
|----------|---------------------------|
| SITL same machine (default) | `udp:127.0.0.1:14540` |
| Real vehicle over WiFi | `udp:192.168.1.100:14540` |
| USB telemetry radio | `/dev/ttyUSB0,57600` |
| TCP via MAVProxy bridge | `tcp:192.168.1.100:5760` |

**Always prefer port 14540 (onboard) over 14550 (GCS).**  
Port 14540 streams `SERVO_OUTPUT_RAW`, `ACTUATOR_CONTROL_TARGET`, and `ATTITUDE_TARGET` at full rate.  Port 14550 does not stream these by default.

### Flight timing constants

| Constant | Value | Meaning |
|----------|-------|---------|
| `OFFBOARD_RATE_HZ` | 20 | Setpoints sent per second in OFFBOARD mode. PX4 requires ≥ 2 Hz to stay in OFFBOARD; 20 Hz matches the log resampling grid. |
| `ARM_SETTLE_S` | 5.0 s | Wait after arming before capturing arm position. Motors spin up and the frame vibrates — EKF needs time to re-settle before we record the reference position. |
| `SETPOINT_WARMUP_S` | 1.0 s | Send the first setpoint at 20 Hz for 1 s **before** calling `offboard.start()`. PX4 requires at least one setpoint in the buffer before OFFBOARD mode can be entered. |
| `FINAL_OBSERVATION_S` | 5.0 s | Hold at the last waypoint for 5 s after convergence before stopping OFFBOARD. Gives the logger 5 extra seconds of converged hover data at the final position. |
| `POST_DISARM_LOG_S` | 60.0 s | Continue logging for 60 s after motors stop. Captures servo cool-down, EKF final state, and any delayed status messages from PX4. |
| `EKF_STABLE_S` | 5.0 s | Number of **consecutive** seconds `local_position_ok` must be True before arming. |

### Waypoint convergence constants — training vs test

These are intentionally different from the test/deployment criteria:

| Constant | Training value | Test value | Why different |
|----------|---------------|------------|---------------|
| `WAYPOINT_CONV_RADIUS_M` | 3.0 m | 2.0 m | Training tolerates airship underactuation; we want data near the goal, not a perfect stop. |
| `WAYPOINT_CONV_ALT_M` | 1.5 m | 1.0 m | Slightly relaxed for same reason. |
| `WAYPOINT_HOLD_S` | 3.0 s | 5.0 s | 3 s of converged dwell is enough for LSTM training windows; test requires stricter confirmation. |
| `WAYPOINT_CONV_TIMEOUT_S` | 50.0 s | 120.0 s | Training: advance if stuck — partial data is still valuable. Test: wait longer for precision. |
| `WAYPOINT_SPEED_THRESH_MPS` | 0.25 m/s | not used | Speed gate prevents false convergence during fast overshoot. Test missions use distance-only. |

---

## Function-by-function reference

### `get_px4_param_int(drone, name, timeout_s=5.0)` → `Optional[int]`

Reads one integer PX4 parameter via MAVSDK.  Tries two strategies in order:

```
1. drone.param.get_param_int(name)   — direct typed call (fast, MAVSDK ≥ 1.4)
2. scan drone.param.get_all()         — iterates the full param list (slow fallback)
```

Returns `None` if both timeout.  Used in `run()` to warn if `CA_R_REV != 4`.

### `stream_position_setpoint(drone, setpoint, duration_s)` — async

Sends the same `PositionNedYaw` setpoint at `OFFBOARD_RATE_HZ` for `duration_s`.  
Used for two purposes in `run()`:
- **Warmup** (1 s before `offboard.start()`): fills PX4's setpoint buffer
- **Final hold** (5 s after last waypoint converges): observation window at final position

Does not check convergence — it just sends and sleeps in a loop.

### `wait_for_position(drone)` — async

Reads `drone.telemetry.health()` stream and returns as soon as both  
`is_global_position_ok` and `is_local_position_ok` are `True`.  
Called once at startup before anything else — if EKF has no position estimate,  
no further action is meaningful.

### `wait_until_armed(drone, timeout_s=10.0)` — async

Polls `drone.telemetry.armed()` stream.  
Raises `RuntimeError("Arm timeout")` if armed state is not seen within `timeout_s`.  
Called immediately after `drone.action.arm()` to confirm the arm command succeeded.

### `get_current_ned(drone)` → `(north_m, east_m, down_m)` — async

Reads the **next** sample from `drone.telemetry.position_velocity_ned()` and returns.  
Single-shot — returns immediately after receiving one sample.  
Used to snapshot arm position and to check distance to waypoints.

### `get_current_attitude_deg(drone)` → `(roll_deg, pitch_deg, yaw_deg)` — async

Reads the **next** sample from `drone.telemetry.attitude_euler()` and returns.  
Used to capture `arm_yaw_deg` (assigned to hover-up waypoint heading)  
and to log `cur_yaw` after each waypoint.

### `wait_for_stable_attitude(drone, lock, ...)` — async

**Pre-arm gate.** Blocks until ALL of these hold simultaneously:

```
|roll|  < roll_limit  (default 5°)
|pitch| < pitch_limit (default 5°)
spd_xy  < vel_limit   (default 0.25 m/s)
```

Checks every `check_interval_s` (0.5 s).  Raises `RuntimeError` after `timeout_s` (90 s).

**Why the speed gate matters for an airship:**  
At `ASP_BUOY_RATIO ≈ 0.95` the vehicle is nearly neutrally buoyant.  When unarmed it drifts freely with any air current.  If you arm while drifting at 0.5 m/s, the arm position (`arm_n, arm_e`) is a moving target — the relative waypoints will be wrong by the drift distance accumulated before OFFBOARD starts.  The speed gate ensures the arm position is a stable spatial reference.

```
Logs every check:
  event pre_arm_waiting roll=2.3 pitch=-1.1 spd_xy=0.42 limits=±5°/±5°/0.25m/s
  event pre_arm_waiting roll=1.8 pitch=-0.9 spd_xy=0.18 limits=±5°/±5°/0.25m/s
  event pre_arm_stable  roll=1.2 pitch=-0.7 spd_xy=0.09
```

### `wait_for_ekf_stable(drone, lock, stable_s=5.0, timeout_s=60.0)` → `bool` — async

Waits until `local_position_ok` has been continuously `True` for `stable_s` seconds.

```
Timeline:
  t=0    EKF starts  →  ok_since = None
  t=2    local_ok=True  →  ok_since = t=2
  t=4    local_ok=False → RESET, ok_since = None  (EKF blip)
  t=5    local_ok=True  →  ok_since = t=5
  t=10   t - ok_since = 5.0 s  →  STABLE, return True
```

Returns `False` on timeout (does not raise — flight continues with a warning log).  
This prevents arming into an EKF that is still converging after Gazebo spawn.

### `wait_for_waypoint_reached(drone, lock, wp, ...)` → `bool` — async

The main per-waypoint loop.  Simultaneously:
1. Streams setpoints to `wp` at 20 Hz (keeps OFFBOARD alive)
2. Checks the three-part convergence criterion every loop iteration

**Convergence criterion** (all three must hold for `min_dwell_s = 3 s`):

```
dist_xy = sqrt((n - wp.north_m)² + (e - wp.east_m)²)  <  conv_radius_m (3 m)
|dz|    = |d - wp.down_m|                               <  conv_alt_m   (1.5 m)
speed   = sqrt(vn² + ve² + vd²)                         <  speed_thresh (0.25 m/s)
```

**Why a speed gate?**  
Without it the airship can pass through the goal radius at 1 m/s, triggering the 3 s timer mid-overshoot, and advance to the next waypoint before it has actually decelerated.  The LSTM would then see the beginning of the next leg mixed with the tail of the previous one.

**Dwell timer resets on excursion:**  
If the airship enters the goal sphere, starts the 3 s timer, then drifts back out (e.g. a large overshoot), `dwell_start` resets to `None`.  The full 3 s must be accumulated in a single continuous stay.

**Timeout fallback:**

```
timeout elapsed AND dist < 5 m  →  advance (log: waypoint_timeout_advance)
timeout elapsed AND dist ≥ 5 m  →  advance (log: waypoint_timeout_fail)
```

Both advance to keep the mission moving.  The log event distinguishes "close enough" timeouts (useful data) from genuine failures (airship stuck far away — data for that leg should be discarded in pre-processing).

Returns `True` for normal convergence, `False` for timeout.

### `connect_mavlink()` → `(conn, conn_str)` — sync

Tries `MAVLINK_CONNECTION` then `MAVLINK_CONNECTION_FALLBACK` in order.  
For each, calls `mavutil.mavlink_connection()` and waits up to 5 s for a heartbeat.  
Raises `RuntimeError` if both fail.

**Why pymavlink in addition to MAVSDK?**  
MAVSDK does not expose raw MAVLink message streams or the full parameter set via typed APIs.  pymavlink provides:
- `SERVO_OUTPUT_RAW` — exact PWM values to each motor/servo channel
- `ACTUATOR_CONTROL_TARGET` — normalised actuator demands (−1 to +1)
- `ATTITUDE_TARGET` — attitude setpoint quaternion
- `HIGHRES_IMU` — raw IMU at 50 Hz
- Bulk parameter download via `PARAM_REQUEST_LIST`

All of these are fed to `logger_streams.log_mavlink_messages()`.

### `run(waypoints, fly, use_ros2, trial_metadata)` — async

The top-level coroutine.  Called once per trial by `asyncio.run()` in `airship_logger.main()`.

---

## Full `run()` sequence

```mermaid
flowchart TD
    A["MAVSDK connect\nudpin://0.0.0.0:14540\nwait for connection_state"] --> B

    B["ROS2: Px4Ros2Logger.start()\n(skip if --no-ros2)"] --> C

    C["pymavlink: connect_mavlink()\nudp:127.0.0.1:14540\nwait for heartbeat"] --> D

    D["request_mavlink_streams()\nset 50 Hz for SERVO_OUTPUT_RAW,\nACTUATOR_CONTROL_TARGET, etc."] --> E

    E["wait_for_mavlink_param_cache()\nbulk download of all PX4 params\n~200 params in ~5–10 s"] --> F

    F["Start 12 async log tasks\nlog_position_velocity, log_attitude,\nlog_flight_mode, log_armed,\nlog_mavlink_messages, ...\nAll run concurrently in background"] --> G

    G["wait_for_position()\nblock until EKF has position estimate"] --> H

    H["wait_for_ekf_stable()\nwait 5 consecutive seconds of\nlocal_position_ok=True"] --> I

    I{fly=True?}
    I -- no / --no-fly --> NOFLYLOOP["asyncio.sleep(3600)\nlog until Ctrl-C\nfinally: cancel tasks"]
    I -- yes --> J

    J["get_px4_param_int('CA_R_REV')\nexpected 4 (M2 reversal for yaw)\nwarn if not — does not abort"] --> K

    K["wait_for_stable_attitude()\n|roll|<5° AND |pitch|<5°\nAND spd_xy<0.25 m/s\ntimeout 90 s"] --> L

    L["drone.action.arm()\nwait_until_armed()\nlog 'armed'"] --> M

    M["asyncio.sleep(ARM_SETTLE_S=5 s)\nMotors spin up, EKF re-settles"] --> N

    N["get_current_ned() → arm_n, arm_e, arm_d\nget_current_attitude_deg() → arm_yaw_deg\nlog 'arm_position'"] --> O

    O["Build absolute_wps:\n  arm + each offset WP\n  WP[0] yaw = arm_yaw_deg  (hover-up)\n  WP[1..N] yaw = leg bearing"] --> P

    P["stream_position_setpoint(WP0, 1 s)\n20 Hz for 1 s before OFFBOARD\nfills PX4 setpoint buffer"] --> Q

    Q["drone.offboard.start()\nlog 'offboard_started'"] --> R

    R["FOR each waypoint in absolute_wps:\n  log waypoint_start\n  wait_for_waypoint_reached()\n  log waypoint_end reached=0/1"] --> S

    S["stream_position_setpoint(last_WP, 5 s)\nFINAL_OBSERVATION_S hold\nlog 'phase_obs_start'"] --> T

    T["drone.offboard.stop()\nlog 'offboard_stopped'"] --> U

    U["Wait for LandedState.ON_GROUND\n(passive descent on neutral buoyancy)"] --> V

    V["drone.action.disarm()\nlog 'disarmed'"] --> W

    W["asyncio.sleep(POST_DISARM_LOG_S=60 s)\ncapture motor cool-down, EKF final state"] --> X

    X["FINALLY block\ncancel all 12 log tasks\nros2.log_summary()\nros2.stop()"]
```

---

## The two asyncio locks

```python
lock     = threading.Lock()   # guards LOG_FILE writes
mav_lock = threading.Lock()   # guards pymavlink send/recv calls
```

`lock` is passed to every `logger_streams` function.  All 12 background log tasks share it.  It prevents interleaved partial lines in the log file when multiple coroutines try to write simultaneously.

`mav_lock` is passed only to pymavlink operations.  pymavlink's `recv_match()` and `mav.send()` are not thread-safe — the lock prevents collision between the parameter cache download and the continuous `log_mavlink_messages()` monitor.

---

## `CA_R_REV` check — warning, not abort

`CA_R_REV` is the PX4 control allocator's motor reversibility bitmask.  Each bit corresponds to one motor channel.  Value 4 in binary is `0b0100` — motor 2 (M2) is reversible.

```
M2 reversed (CA_R_REV=4) → differential thrust between M1 and M2 → yaw controllable
M2 not reversed           → yaw authority near zero → airship spins on heading changes
```

The check reads the live parameter — not the cached value — and logs `param_warn` if the value is not 4, then **continues the flight**.  This allows the same code to run on frames with a different motor configuration without requiring a code change.  If you are flying `cloudship` or `cloudship_tilt`, set `CA_R_REV=4` before flying:

```
param set CA_R_REV 4
param save
```

**If motor position, sequence, or reversibility changes on a new frame**, only `flight_executor.py` needs a code edit (the `!= 4` condition on the warn check).  `logger_streams.py` already fetches and logs `CA_R_REV` in `PARAMS_TO_FETCH` regardless, so the logged value will always reflect whatever was set.

---

## What the `finally` block guarantees

```python
finally:
    for t in log_tasks:
        t.cancel()
    await asyncio.gather(*log_tasks, return_exceptions=True)
    if ros2:
        ros2.log_summary()
        ros2.stop()
```

This runs regardless of how `run()` exits:
- Normal completion
- `param_warn` from `CA_R_REV` mismatch (logged but flight continues)
- `RuntimeError` from arm timeout
- Keyboard interrupt (`Ctrl-C`)
- Any unhandled exception mid-flight

The 12 background log tasks are cancelled cleanly.  `ros2.log_summary()` writes a final `ros2_rx_summary` line showing how many messages each topic produced during the flight — useful for diagnosing ROS2 connectivity issues without re-flying.

The log file is **never deleted** by `finally`.  Even a failed trial that raised an exception mid-flight leaves a valid `.txt` file containing all data up to the failure point.

---

## Async patterns used in this file

### Pattern 1 — one-shot read: consume the very next sample and return

```python
async def get_current_ned(drone):
    async for pv in drone.telemetry.position_velocity_ned():
        return pv.position.north_m, pv.position.east_m, pv.position.down_m
        # ↑ returns on the first sample — the async for loop never runs a second iteration
```

The `async for` here is NOT a continuous loop. It opens the stream, gets one item, and the `return` exits both the loop and the function. Used whenever you need a single snapshot (arm position, current attitude).

### Pattern 2 — gate: block until a condition becomes true, then return

```python
async def wait_for_position(drone):
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_local_position_ok:
            return      # ← exits as soon as the condition is met; all subsequent samples ignored
        # if not ok, loop continues — yields back to event loop each iteration
```

Each iteration of the `async for` is one `await` point. While waiting for the next health sample, the event loop can run other tasks (log tasks, etc.). The gate never blocks the whole process — it just pauses `run()` at that line.

### Pattern 3 — timed gate with reset: consecutive-seconds condition

```python
async def wait_for_ekf_stable(drone, lock, stable_s=5.0, timeout_s=60.0):
    ok_since = None
    deadline = loop.time() + timeout_s
    async for health in drone.telemetry.health():
        now = loop.time()
        if health.is_local_position_ok:
            if ok_since is None:
                ok_since = now          # start counting
            elif now - ok_since >= stable_s:
                return True             # 5 consecutive seconds seen
        else:
            ok_since = None             # reset — blip breaks the streak
        if now > deadline:
            return False
```

The consecutive-seconds requirement prevents arming into momentary EKF recoveries. Each new sample is an `await` point — other tasks run between samples.

### Pattern 4 — continuous background logger: run forever until cancelled

```python
async def log_health(drone, lock):
    async for health in drone.telemetry.health():
        await log_line(lock, f"{_ts()} health ...")
        # loops forever — exits only when task.cancel() is called from finally
```

This is what all 12 background log tasks do. They sit in an infinite `async for`, yielding after each write. `task.cancel()` injects `CancelledError` into the coroutine at the next `await`, which exits the loop cleanly.

### Pattern 5 — send-and-check loop (used in `wait_for_waypoint_reached`)

```python
while True:
    await drone.offboard.set_position_ned(wp)   # send setpoint — await point
    await asyncio.sleep(period_s)               # yield for 50 ms — other tasks run here
    n, e, d = await get_current_ned(drone)      # read one position sample
    # check convergence ...
```

Two `await` points per iteration. Both yield to the event loop, so the 12 background log tasks can write between every setpoint send. This is why logging remains continuous even while the waypoint loop is running.

---

## What happens when health or EKF goes bad

This is the key architectural point: **the 12 background log tasks are passive observers — they never abort the flight. Only `run()` makes decisions.**

### Before arming — precondition gates (blocking)

```
wait_for_position()    →  blocks run() entirely until EKF has a position
wait_for_ekf_stable()  →  blocks run() until 5 consecutive seconds of local_ok=True
wait_for_stable_attitude() → blocks run() until attitude and speed thresholds met
```

If EKF is bad at this stage, `run()` is paused at the gate line. The 12 log tasks are already running and logging the bad health. Nothing bad happens — the airship just sits on the ground and logs until the EKF converges.

```
Timeline (EKF bad at startup):

  t=0   run() calls wait_for_ekf_stable() — blocks here
  t=0   log_health() task: logs health ekf_ok=False  ← passive, just logs
  t=0   log_position_velocity() task: logs pos data  ← passive, just logs
  ...
  t=8   EKF converges, local_ok=True for 5 s
  t=13  wait_for_ekf_stable() returns True
  t=13  run() continues to CA_R_REV check → arming → OFFBOARD
```

### After arming — mid-flight EKF loss

Once `run()` passes the gates and enters the waypoint loop, **there is no active EKF monitoring in flight_executor.py**. If EKF goes bad mid-flight:

- `log_health()` task logs it (passive)
- `run()` does not see it — it is inside `wait_for_waypoint_reached()` streaming setpoints
- **PX4 itself handles it**: PX4's EKF failsafe will switch the flight mode (e.g. to position hold or land) — this exits OFFBOARD mode
- `drone.offboard.start()` / setpoint calls will raise `OffboardError` when PX4 rejects them
- That exception propagates up through `run()`, hits the `finally` block, tasks are cancelled, log is saved

So mid-flight EKF loss is handled by PX4's own failsafe, not by this code. This is intentional — the companion computer should not try to recover from EKF failure in flight; the flight controller is better placed to do that.

### Summary: who handles what

| Condition | Where handled | Action |
|-----------|--------------|--------|
| EKF bad at startup | `wait_for_ekf_stable()` gate | blocks arming until stable |
| EKF blip then recovers at startup | `wait_for_ekf_stable()` reset logic | resets 5 s counter, keeps waiting |
| EKF bad at startup, never recovers | `wait_for_ekf_stable()` timeout | returns False, flight continues with warning |
| Attitude unstable pre-arm | `wait_for_stable_attitude()` gate | blocks arming until stable |
| Attitude unstable, never stabilises | `wait_for_stable_attitude()` timeout | raises RuntimeError, finally runs |
| EKF loss mid-flight | PX4 failsafe | exits OFFBOARD; exception propagates to finally |
| Any unhandled exception in run() | `try/finally` | cancel 12 tasks, log summary, stop ROS2 |
| Keyboard interrupt (Ctrl-C) | `try/finally` | same |

---

## Concurrent state machine — event loop view

This flowchart shows how `run()` and the 12 log tasks share the single asyncio thread.

```mermaid
flowchart TD
    subgraph EVENTLOOP["asyncio event loop (single thread)"]
        direction TB

        subgraph STATEMACHINE["run() — sequential state machine"]
            SM1["connect MAVSDK + pymavlink\nstart ROS2 logger"] --> SM2
            SM2["start 12 log tasks\n(they begin running immediately)"] --> SM3
            SM3["GATE: wait_for_position()\npaused here until EKF ok\n→ log tasks run freely during wait"] --> SM4
            SM4["GATE: wait_for_ekf_stable()\npaused until 5s consecutive\n→ log tasks run freely during wait"] --> SM5
            SM5["CA_R_REV warn check\nwait_for_stable_attitude()\n→ log tasks run freely during wait"] --> SM6
            SM6["arm() → ARM_SETTLE_S sleep\n→ log tasks run freely during sleep"] --> SM7
            SM7["OFFBOARD start\nwaypoint loop:\n  send setpoint (await)\n  sleep 50 ms (await)\n  read position (await)\n  check convergence\n→ log tasks run at every await"] --> SM8
            SM8["final hold → offboard.stop()\nwait for ON_GROUND\ndisarm → POST_DISARM sleep"] --> SM9
            SM9["finally:\ncancel all 12 tasks"]
        end

        subgraph LOGTASKS["12 background log tasks (all passive — only log, never abort)"]
            LT1["log_position_velocity()\nasync for pv in telemetry.position_velocity_ned()\n→ runs at every await in run()"]
            LT2["log_health()\nasync for h in telemetry.health()\n→ logs EKF ok/bad continuously\n→ does NOT abort run()"]
            LT3["log_mavlink_messages()\npolls pymavlink in executor thread\n→ SERVO_OUTPUT_RAW, IMU, etc."]
            LT4["log_flight_mode / log_armed\nlog_in_air / log_landed_state\nlog_angular_velocity / log_attitude\nfetch_and_log_parameters\nlog_mavlink_rx_summary\nlog_ros2_rx_summary"]
        end
    end

    STATEMACHINE -- "every await in run() yields\ncontrol to event loop" --> LOGTASKS
    LOGTASKS -- "each task completes one log write\nthen yields back" --> STATEMACHINE
```

**Key insight:** every `await` in `run()` is a scheduled yield. The event loop picks the next runnable task — typically one of the 12 log tasks — runs it until its next `await`, then returns to `run()`. No task blocks any other. The health log task seeing a bad EKF value has no mechanism to interrupt `run()` — it just writes a line to the log file and loops back.

---

## Async architecture: how the 12 log tasks coexist with the flight state machine

```
asyncio event loop (single thread)
│
├── run() coroutine          ← the flight state machine
│   Runs sequentially: arm → OFFBOARD → waypoints → land
│   Each await yields to the event loop
│
├── log_position_velocity()  ← streams from telemetry.position_velocity_ned()
├── log_attitude()           ← streams from telemetry.attitude_euler()
├── log_flight_mode()        ← streams from telemetry.flight_mode()
├── log_armed()              ← streams from telemetry.armed()
├── log_in_air()             ← streams from telemetry.in_air()
├── log_landed_state()       ← streams from telemetry.landed_state()
├── log_health()             ← streams from telemetry.health()
├── log_angular_velocity()   ← streams from telemetry.attitude_angular_velocity_body()
├── log_mavlink_messages()   ← polls pymavlink recv_match() in executor thread
├── log_mavlink_rx_summary() ← sleeps 3 s then writes one summary line
├── log_ros2_rx_summary()    ← sleeps 4 s then calls ros2.log_summary()
└── fetch_and_log_parameters() ← reads PARAMS_TO_FETCH from pymavlink cache
```

All 12 tasks plus `run()` share the single asyncio thread.  MAVSDK telemetry streams are purely async (no blocking).  pymavlink's `recv_match()` is blocking — it runs in a `ThreadPoolExecutor` via `loop.run_in_executor()` inside `log_mavlink_messages()` so it does not block the event loop.

`Px4Ros2Logger` runs in a **separate daemon thread** (not the asyncio thread).  Its callbacks write to `LOG_FILE` via `log_line_sync()` using the shared `lock`.

---

## cursor_changes

Changes in this file from the Cursor USB/serial collection session (2026-08-03):

- Added constant `MAVSDK_CONNECTION = "udpin://0.0.0.0:14540"` (same value that
  was previously hardcoded inside `run()`)
- `connect_mavlink(conn_strs=None)` — optional list override; default still
  `(MAVLINK_CONNECTION, MAVLINK_CONNECTION_FALLBACK)`
- `run(..., mavsdk_conn=MAVSDK_CONNECTION, mavlink_conns=None)` — connection
  overrides threaded from `airship_logger` when `--serial` is used
- Print which MAVSDK / pymavlink targets are being used
- **Default SITL behaviour unchanged** when overrides are omitted

USB/WSL PTY path does **not** open serial inside this file; `airship_logger`
starts `serial_link.SerialUdpLink` and keeps this module on UDP.  See
[Readme_serial_link.md](Readme_serial_link.md).

