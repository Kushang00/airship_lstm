# `logger_streams.py` — All Logging Infrastructure

Single responsibility: **write to the log file**. No mission logic, no flight decisions.  
Imported by `flight_executor.py`. Never imports from `mission_generator` or `flight_executor`.  
`airship_logger.main()` sets `LOG_FILE` before calling `fx.run()` — that is the only setup step.

---

## Code structure

```
logger_streams.py
│
├── Module-level state
│   ├── LOG_FILE: str                  ← set by airship_logger.main()
│   ├── Rate constants (RATE_*_S)      ← per-message type decimation
│   └── PARAMS_TO_FETCH list           ← all ASP_*, AS_*, ASVO_*, CA_R_REV
│
├── Core logging helpers
│   ├── _ts()                          → ISO timestamp string
│   ├── log_line_sync(lock, line)      sync — thread-safe file append
│   ├── log_line(lock, line)           async wrapper around log_line_sync
│   ├── log_event(lock, name, detail)  async — writes "event <name> <detail>"
│   ├── _quat_euler_deg(q)             → (roll, pitch, yaw) — quaternion conversion
│   └── _fmt_ros2_line(tag, **fields)  → formatted ROS2 log line string
│
├── MAVLink parameter helpers
│   ├── _param_name_from_id(param_id)          → str — decode bytes/string name
│   ├── fetch_mavlink_param_sync(...)           sync blocking — read one param
│   ├── get_cached_mavlink_param(mav_conn, name)→ cached value or None
│   ├── wait_for_mavlink_param_cache_sync(...)  sync blocking — bulk download
│   ├── wait_for_mavlink_param_cache(...)       async wrapper (runs in executor)
│   └── fetch_mavlink_param(...)                async wrapper (runs in executor)
│
├── Px4Ros2Logger class
│   ├── __init__(lock, decimate_us)
│   ├── start() → bool                 creates rclpy node + daemon thread
│   ├── stop()                         destroys node + shuts down rclpy
│   └── log_summary()                  writes ros2_rx_summary to log file
│
├── MAVSDK telemetry coroutines (all Pattern 4 — run forever until cancelled)
│   ├── log_position_velocity(drone, lock)
│   ├── log_attitude(drone, lock)
│   ├── log_angular_velocity(drone, lock)
│   ├── log_flight_mode(drone, lock)
│   ├── log_armed(drone, lock)
│   ├── log_in_air(drone, lock)
│   ├── log_landed_state(drone, lock)
│   └── log_health(drone, lock)
│
├── MAVLink infrastructure
│   ├── request_mavlink_streams(mav_conn)   sync — MAV_CMD_SET_MESSAGE_INTERVAL
│   └── log_mavlink_messages(...)           async — continuous poll + dispatch
│
└── One-shot summaries and snapshot
    ├── log_mavlink_rx_summary(lock, rx_counts)
    ├── log_ros2_rx_summary(ros2, lock)
    └── fetch_and_log_parameters(mav_conn, lock, mav_lock)
```

---

## The `LOG_FILE` global — critical ordering constraint

```python
LOG_FILE: str = "airship_logger_default.txt"   # default; overwritten by main()
```

`airship_logger.main()` does this before calling `fx.run()`:

```python
ls.LOG_FILE = args.log_file        # MUST happen first
fx.run(waypoints, ...)             # every log_line_sync() reads LOG_FILE at call time
```

`log_line_sync` opens `LOG_FILE` on every call — it does not cache the handle. This means changing `LOG_FILE` mid-run is safe, but `LOG_FILE` must be set before the first log write.  
**If you forget to set it, all writes go to `airship_logger_default.txt` in the working directory.**

---

## Rate constants and why they differ

All raw PX4 streams come in at 50–200 Hz. Writing every sample would bloat the log with data the LSTM cannot use. Rate constants cap how often each type is written.

| Constant | Value | Effective rate | Reasoning |
|----------|-------|---------------|-----------|
| `RATE_SERVO_RAW_S` | 0.02 s | 50 Hz | Servo PWM values change fast; capture every transition |
| `RATE_ATT_QUAT_S` | 0.02 s | 50 Hz | Full quaternion used for precise rotation tracking |
| `RATE_HIGHRES_IMU_S` | 0.02 s | 50 Hz | IMU is the highest-bandwidth sensor; need full rate |
| `RATE_ACTUATOR_CTRL_S` | 0.02 s | 50 Hz | Actuator demands change at controller rate |
| `RATE_SYS_STATUS_S` | 5.0 s | 0.2 Hz | Battery/CPU — slow changes only, no training value |
| `ROS2_DECIMATE_US` | 20 000 µs | 50 Hz | Per-topic decimate inside `Px4Ros2Logger` callbacks |
| `MAVSDK_POS_DECIMATE_S` | 0.02 s | 50 Hz | NED position used directly as LSTM feature |
| `MAVSDK_ATT_DECIMATE_S` | 0.02 s | 50 Hz | Euler attitude used directly as LSTM feature |
| `MAVSDK_RATE_DECIMATE_S` | 0.1 s | 10 Hz | Yaw-rate only (spin detection) — 10 Hz sufficient |

Post-processing in `trim_and_derive.py` resamples everything to a **uniform 20 Hz grid**. Capturing at 50 Hz gives 2.5× headroom so the resampler has enough points to interpolate cleanly with no gaps at 20 Hz.

---

## `PARAMS_TO_FETCH` — what is logged and why

Parameters are written once at startup as a snapshot. They do not change during flight.  
The snapshot lets you reconstruct exactly which controller gains were active for each trial.

| Group | Parameters | Purpose |
|-------|-----------|---------|
| Position control | `ASP_BUOY_RATIO`, `ASP_Z_*`, `ASP_XY_*`, `ASP_Z_VEL_MAX_*`, `ASP_XY_VEL_MAX` | Altitude and XY hold gains — directly affect the trajectory data being collected |
| Force limits | `ASP_Z_FORCE_UP`, `ASP_Z_FORCE_DN`, `ASP_XY_FORCE_MAX` | Clamp flight envelope |
| Tilt geometry | `ASP_TILT_MAX`, `ASP_PHI_NEUTRAL`, `ASP_T_NEUTRAL` | Servo → thrust mapping |
| Approach | `ASP_ENDING_VEL`, `ASP_ARR_FP_EN`, `ASP_ARR_ZONE_FP` | Waypoint arrival behaviour |
| Attitude | `AS_ATT_*`, `AS_ROLLRATE_P`, `AS_PITCHRATE_*`, `AS_YAWRATE_*` | Inner-loop rate controller |
| Servo tilt | `ASVO_TILT_HOV`, `ASVO_TILT_MIN`, `ASVO_TILT_MAX`, `ASVO_TILT_RATE` | Transition tilt profile |
| Safety | `CA_R_REV`, `COM_PREARM_MODE` | Motor reversibility, prearm mode |

---

## Core logging helpers

### `log_line_sync(lock, line)` — sync, thread-safe

```python
def log_line_sync(lock: threading.Lock, line: str) -> None:
    with lock:                          # blocks until lock is free
        with open(LOG_FILE, "a") as f:
            f.write(line + "\n")
```

Opens and closes the file on every call. This is intentional — it ensures data reaches disk even if the process is killed mid-flight. No buffering that could be lost on crash.

Called from:
- `Px4Ros2Logger` callbacks (daemon thread — **not** the asyncio thread)
- `log_mavlink_messages()` `_process()` function (runs in executor thread)
- `fetch_and_log_parameters()` initial print

### `log_line(lock, line)` — async wrapper

```python
async def log_line(lock: threading.Lock, line: str) -> None:
    log_line_sync(lock, line)
```

An `async def` that calls a sync function. Does not yield — it just allows `await log_line(...)` in async contexts without needing `run_in_executor`. Safe because the file write is fast (microseconds).

### `log_event(lock, name, detail)` — async

Writes a named flight phase marker:

```
2026-07-31T14:23:05.123456 event armed
2026-07-31T14:23:05.234567 event waypoint_start index=1 n=12.30 e=4.50 d=-8.00 d_to_wp_xy=14.2
2026-07-31T14:23:11.456789 event waypoint_end index=1 reached=1 pos_n=12.11 pos_e=4.38 pos_d=-7.93 yaw=47.2deg
```

All state transitions in `flight_executor.run()` use `log_event` — the log file is a complete sequential history of the state machine.

### `_quat_euler_deg(q)` → `(roll, pitch, yaw)`

Converts a quaternion `[w, x, y, z]` to ZYX Euler angles in degrees. Used by ROS2 callbacks that receive `VehicleAttitude` (quaternion) and `VehicleAttitudeSetpoint` (quaternion) — both need to be in the same Euler representation as the MAVSDK attitude lines.

### `_fmt_ros2_line(tag, **fields)` → `str`

```python
_fmt_ros2_line("att", ts=1234567, roll="-1.234", pitch="0.512", yaw="47.300")
# → "2026-07-31T14:23:05.123456 ros2 att ts=1234567 roll=-1.234 pitch=0.512 yaw=47.300"
```

All ROS2 lines share the same prefix format so `trim_and_derive.py` can parse them with one regex.

---

## MAVLink parameter helpers

### Why there are sync and async versions of the same function

```
fetch_mavlink_param_sync()          sync, blocking — can be called from any thread
fetch_mavlink_param()               async — runs the sync version in an executor thread
wait_for_mavlink_param_cache_sync() sync, blocking — bulk download (~200 params)
wait_for_mavlink_param_cache()      async — runs in executor, does not block event loop
```

pymavlink's `recv_match()` is **blocking** — it sits in a loop waiting for bytes from the socket. Calling it from the asyncio event loop thread would freeze all 12 log tasks while waiting. Running it in an executor thread solves this:

```python
async def wait_for_mavlink_param_cache(mav_conn, mav_lock, timeout_s):
    loop = asyncio.get_event_loop()
    return await loop.run_in_executor(          # offload blocking call to thread pool
        None,
        lambda: wait_for_mavlink_param_cache_sync(mav_conn, mav_lock, timeout_s))
    # ↑ event loop is free to run log tasks while this blocks in a worker thread
```

### `get_cached_mavlink_param(mav_conn, name)` — fast, no network

pymavlink stores received `PARAM_VALUE` messages in `mav_conn.params`. After `wait_for_mavlink_param_cache()` completes, all parameters are available locally. `get_cached_mavlink_param` reads from this dict — no MAVLink round trip.

Used in `flight_executor.run()` as a fast fallback when `get_px4_param_int` via MAVSDK times out.

### Two-request pattern in `fetch_mavlink_param_sync`

```python
for _ in range(2):
    mav_conn.mav.param_request_read_send(...)   # send twice
```

PX4 can silently drop a single `PARAM_REQUEST_READ` if the parameter channel is busy. Sending twice costs nothing and prevents false timeouts.

---

## `Px4Ros2Logger` class

### Architecture

```
airship_logger.main()
  └── asyncio.run(fx.run(...))
        └── Px4Ros2Logger.start()
              creates rclpy Node + MultiThreadedExecutor
              starts daemon thread: "airship_ros2_logger"
                └── execu.spin()   ← ROS2 callbacks fire here, NOT in asyncio thread
                      ├── cb_att()      → log_line_sync(lock, ...)
                      ├── cb_loc_pos()  → log_line_sync(lock, ...)
                      └── cb_motors()   → log_line_sync(lock, ...)
```

ROS2 callbacks run in the daemon thread. They call `log_line_sync` (sync, thread-safe) with the shared `lock`. The asyncio event loop never sees them directly.

### Decimation inside callbacks — `should_emit`

```python
def should_emit(tag: str, t_us: int) -> bool:
    prev = last_us.get(tag, -(10**18))
    if t_us - prev < dec_us:   # dec_us = 20_000 µs = 50 Hz minimum gap
        return False
    last_us[tag] = t_us
    return True
```

`t_us` is the PX4 hardware timestamp on the message — not wall-clock time. This means decimation is based on when PX4 generated the data, not when the callback fired. Avoids logging bursts during ROS2 scheduling hiccups.

### Mandatory vs optional topics

**Always subscribed (15 topics):**

| ROS2 topic | Tag in log | What it contains |
|------------|-----------|-----------------|
| `/fmu/out/vehicle_attitude` | `ros2 att` | Quaternion → roll/pitch/yaw (deg) |
| `/fmu/out/vehicle_attitude_setpoint` | `ros2 att_sp` | Target attitude quaternion + thrust body |
| `/fmu/out/vehicle_rates_setpoint` | `ros2 rates_sp` | Target roll/pitch/yaw rates + thrust body |
| `/fmu/out/vehicle_torque_setpoint` | `ros2 torque_sp` | Torque demand XYZ |
| `/fmu/out/vehicle_thrust_setpoint` | `ros2 thrust_sp` | Thrust demand XYZ + magnitude |
| `/fmu/out/vehicle_local_position` | `ros2 loc_pos` | NED position + velocity |
| `/fmu/out/vehicle_local_position_setpoint` | `ros2 loc_pos_sp` | NED position target + velocity target + yaw |
| `/fmu/out/manual_control_setpoint` | `ros2 manual` | RC stick inputs (0 in OFFBOARD) |
| `/fmu/out/vehicle_control_mode` | `ros2 ctrl_mode` | Which control loops are active |
| `/fmu/out/vehicle_status` | `ros2 status` | arming_state, nav_state |
| `/fmu/out/actuator_armed` | `ros2 act_armed` | armed, prearmed, lockdown flags |
| `/fmu/out/actuator_motors` | `ros2 motors` | Normalised motor demands m0–m7 |
| `/fmu/out/actuator_servos` | `ros2 servos` | Normalised servo demands s0–s3 |
| `/fmu/out/control_allocator_status` | `ros2 ca_status` | Unallocated torque/thrust residuals |
| `/fmu/out/rate_ctrl_status` | `ros2 rate_int` | Rate controller integrator state |

**Optional topics (present only in Arch 13 px4_msgs build):**

| ROS2 topic | Tag in log | `hasattr` guard |
|------------|-----------|-----------------|
| `/fmu/out/actuator_outputs` | `ros2 act_out` | `pm.ActuatorOutputs` |
| `/fmu/out/actuator_outputs_sim` | `ros2 act_out_sim` | `pm.ActuatorOutputs` |
| `/fmu/out/airship_servo_control_status` | `ros2 asvo` | `pm.AirshipServoControlStatus` |
| `/fmu/out/airship_geometry_intent` | `ros2 intent` | `pm.AirshipGeometryIntent` |
| `/fmu/out/airship_tilt_setpoint` | `ros2 tilt_sp` | `pm.AirshipTiltSetpoint` |

The `hasattr` check allows the code to run on a standard px4_msgs build without the Arch 13 custom messages. Missing topics are silently skipped, not an error.

### `AirshipGeometryIntent` mode names

```python
_NAMED_POS = {0: "HOVER_UP", 1: "CRUISE_FWD", 2: "CRUISE_BACK", 3: "HOVER_DOWN"}
# logged as: ros2 intent ts=... mode=1 mode_name=CRUISE_FWD authority=0.87
```

### `AirshipTiltSetpoint` VTOL state names

```python
_VTOL_NAMES = {0:"HOVER", 1:"TRANS_CRUISE", 2:"CRUISE", 3:"TRANS_HOVER",
               6:"HOVER_DOWN", 7:"BRAKE_HOVER", 11:"SOFT_DECEL", 13:"HARD_BRAKE"}
# logged as: ros2 tilt_sp ts=... tilt=0.1234 phi_deg=-78.8 vtol=1 name=TRANS_CRUISE
```

`phi_deg = tilt_normalized * 90.0 - 90.0`: converts normalised tilt (0=horizontal, 1=vertical) to physical servo angle in degrees.

---

## `request_mavlink_streams(mav_conn)`

Sets stream intervals on PX4 using `MAV_CMD_SET_MESSAGE_INTERVAL` (command ID 511).  
Called once after pymavlink connects, before log tasks start.

```
MAVLink ID  Message type                   Interval    Rate
─────────────────────────────────────────────────────────────
30          ATTITUDE                       20 000 µs   50 Hz
31          ATTITUDE_QUATERNION            20 000 µs   50 Hz
83          ATTITUDE_TARGET                20 000 µs   50 Hz
140         ACTUATOR_CONTROL_TARGET        20 000 µs   50 Hz
32          LOCAL_POSITION_NED             20 000 µs   50 Hz
85          POSITION_TARGET_LOCAL_NED      50 000 µs   20 Hz
36          SERVO_OUTPUT_RAW               20 000 µs   50 Hz
375         ACTUATOR_OUTPUT_STATUS         20 000 µs   50 Hz
105         HIGHRES_IMU                    20 000 µs   50 Hz
193         EKF_STATUS_REPORT           1 000 000 µs    1 Hz
253         STATUSTEXT                          0       always
251         NAMED_VALUE_FLOAT                   0       always
130         SYS_STATUS                  5 000 000 µs  0.2 Hz
```

Interval `0` means "send whenever available" — used for event-driven messages that PX4 sends on change only.

**Why this step is needed:** By default, PX4 only streams a limited set of MAVLink messages to GCS port (14550). The onboard port (14540) needs explicit rate requests for many message types, especially `SERVO_OUTPUT_RAW` and `ACTUATOR_CONTROL_TARGET`.

---

## `log_mavlink_messages(mav_conn, lock, rx_counts, mav_lock)` — async

The highest-complexity function in the file. Polls pymavlink at ~200 Hz and dispatches to per-type log handlers.

### The poll-in-executor pattern

```python
def _process() -> None:
    with rx_lock:
        msg = mav_conn.recv_match(blocking=False)   # non-blocking — returns None immediately if no message
    if not msg:
        return
    # ... dispatch by message type

while True:
    await loop.run_in_executor(None, _process)   # run one poll in thread pool
    await asyncio.sleep(0.005)                   # yield 5 ms — other tasks run here
```

Two yields per iteration:
1. `run_in_executor` — yields while the thread pool runs `_process`
2. `asyncio.sleep(0.005)` — explicit 5 ms pause to prevent monopolising the event loop

At 50 Hz PX4 output, a message arrives every 20 ms. Polling at 200 Hz means at most 4 polls per message — no messages are missed.

### Message types handled

| MAVLink message | Log tag | Rate cap |
|-----------------|---------|----------|
| `ATTITUDE` | `att` | none (every message) |
| `ATTITUDE_QUATERNION` | `att_quat` | `RATE_ATT_QUAT_S` (50 Hz) |
| `ATTITUDE_TARGET` | `att_target` | none |
| `ACTUATOR_CONTROL_TARGET` | `act_ctrl_target` | `RATE_ACTUATOR_CTRL_S` (50 Hz) |
| `LOCAL_POSITION_NED` | `local_pos` | none |
| `POSITION_TARGET_LOCAL_NED` | `pos_target` | none |
| `SERVO_OUTPUT_RAW` | `servo_raw` | `RATE_SERVO_RAW_S` (50 Hz) |
| `ACTUATOR_OUTPUT_STATUS` | `actuator_out` | none |
| `HIGHRES_IMU` | `highres_imu` | `RATE_HIGHRES_IMU_S` (50 Hz) |
| `EKF_STATUS_REPORT` | `ekf` | none (1 Hz from stream request) |
| `STATUSTEXT` | `statustext` | none (event-driven) |
| `NAMED_VALUE_FLOAT` | `px4_debug` | keyword-filtered (see below) |
| `DEBUG` | `debug` | none |
| `DEBUG_VECT` | `debug_vect` | none |
| `SYS_STATUS` | `sys_status` | `RATE_SYS_STATUS_S` (0.2 Hz) |
| `COMMAND_LONG` | `cmd_long` | none |
| `COMMAND_ACK` | `cmd_ack` | none |

### `NAMED_VALUE_FLOAT` keyword filter

```python
keywords = ("servo", "tilt", "theta", "err", "int", "sp",
            "pos", "vel", "thr", "buoy", "torq", "force")
if any(kw in name.lower() for kw in keywords):
    log it
```

PX4 debug channels emit many `NAMED_VALUE_FLOAT` messages. Only the ones whose names match airship-relevant keywords are logged, to avoid filling the log with unrelated debug values.

---

## `log_mavlink_rx_summary` and `log_ros2_rx_summary`

Both are one-shot coroutines that sleep for a few seconds then write a summary line.

```python
async def log_mavlink_rx_summary(lock, rx_counts):
    await asyncio.sleep(3.0)    # wait 3 s for messages to accumulate
    parts = " ".join(f"{k}={v}" for k, v in sorted(rx_counts.items()))
    await log_line(lock, f"{_ts()} mavlink_rx_summary {parts}")
    # also warns if critical types are missing:
    # mavlink_rx_warn missing_critical=SERVO_OUTPUT_RAW,ATTITUDE_TARGET
```

Critical types checked for presence:

```
ACTUATOR_CONTROL_TARGET   — if missing: act_ctrl_target lines will be absent
ATTITUDE_TARGET           — if missing: att_target lines will be absent
SERVO_OUTPUT_RAW          — if missing: servo PWM data absent (check port 14540)
POSITION_TARGET_LOCAL_NED — if missing: pos_target lines absent
```

These lines appear near the top of every log file and are the fastest way to diagnose a connection problem without re-flying.

---

## `fetch_and_log_parameters(mav_conn, lock, mav_lock)`

Writes a parameter snapshot block to the log:

```
2026-07-31T14:23:00.100 === PARAMETER SNAPSHOT ===
2026-07-31T14:23:00.101 param ASP_BUOY_RATIO = 0.950000
2026-07-31T14:23:00.102 param ASP_XY_VEL_MAX = 1.000000
2026-07-31T14:23:00.103 param CA_R_REV = 4.000000
...
2026-07-31T14:23:00.800 === END PARAMETERS ===
```

Strategy: try `get_cached_mavlink_param` first (fast, no network). Fall back to `fetch_mavlink_param` (1.5 s timeout per param) only if the cache does not have it.  
In practice the bulk cache download (`wait_for_mavlink_param_cache`) runs before this coroutine starts, so almost all params are served from cache.

---

## MAVSDK telemetry coroutines

All eight follow the same pattern (Pattern 4 — continuous background logger):

```python
async def log_health(drone, lock):
    async for h in drone.telemetry.health():        # infinite stream
        await log_line(lock,
            f"{_ts()} health "
            f"local_pos={int(h.is_local_position_ok)} "
            f"global_pos={int(h.is_global_position_ok)} "
            f"gyro={int(h.is_gyrometer_calibration_ok)} "
            f"accel={int(h.is_accelerometer_calibration_ok)}")
        # loop back → wait for next telemetry sample → write again → ...
```

**Decimation on high-rate streams:**

`log_position_velocity` and `log_attitude` use a wall-clock `last_t` gate:

```python
now = datetime.datetime.now().timestamp()
if now - last_t < MAVSDK_POS_DECIMATE_S:   # 0.02 s gap required
    continue                                # skip this sample
last_t = now
```

`log_angular_velocity` uses a coarser gate (`MAVSDK_RATE_DECIMATE_S = 0.1 s`) because it logs yaw-rate only — spin detection does not need 50 Hz.

`log_flight_mode`, `log_armed`, `log_in_air`, `log_landed_state` have **no rate cap** — these are state-change streams. MAVSDK only emits them when the value changes, so they are naturally low-rate.

---

## Full data flow: what arrives in the log file

```
Log file line prefix → source
─────────────────────────────────────────────────────────────────────────
TIMESTAMP event ...           → log_event() — flight state machine markers
TIMESTAMP mavsdk_pos_vel ...  → log_position_velocity() — MAVSDK 50 Hz
TIMESTAMP mavsdk_att ...      → log_attitude() — MAVSDK 50 Hz
TIMESTAMP mavsdk_yaw_rate ... → log_angular_velocity() — MAVSDK 10 Hz
TIMESTAMP flight_mode ...     → log_flight_mode()
TIMESTAMP armed ...           → log_armed()
TIMESTAMP in_air ...          → log_in_air()
TIMESTAMP landed_state ...    → log_landed_state()
TIMESTAMP health ...          → log_health()
TIMESTAMP att ...             → log_mavlink_messages() ← MAVLink ATTITUDE
TIMESTAMP att_quat ...        → log_mavlink_messages() ← ATTITUDE_QUATERNION
TIMESTAMP att_target ...      → log_mavlink_messages() ← ATTITUDE_TARGET
TIMESTAMP act_ctrl_target ... → log_mavlink_messages() ← ACTUATOR_CONTROL_TARGET
TIMESTAMP local_pos ...       → log_mavlink_messages() ← LOCAL_POSITION_NED
TIMESTAMP pos_target ...      → log_mavlink_messages() ← POSITION_TARGET_LOCAL_NED
TIMESTAMP servo_raw ...       → log_mavlink_messages() ← SERVO_OUTPUT_RAW
TIMESTAMP actuator_out ...    → log_mavlink_messages() ← ACTUATOR_OUTPUT_STATUS
TIMESTAMP highres_imu ...     → log_mavlink_messages() ← HIGHRES_IMU
TIMESTAMP ekf ...             → log_mavlink_messages() ← EKF_STATUS_REPORT
TIMESTAMP statustext ...      → log_mavlink_messages() ← STATUSTEXT
TIMESTAMP px4_debug ...       → log_mavlink_messages() ← NAMED_VALUE_FLOAT (filtered)
TIMESTAMP sys_status ...      → log_mavlink_messages() ← SYS_STATUS
TIMESTAMP ros2 att ...        → Px4Ros2Logger cb_att()
TIMESTAMP ros2 att_sp ...     → Px4Ros2Logger cb_att_sp()
TIMESTAMP ros2 rates_sp ...   → Px4Ros2Logger cb_rates_sp()
TIMESTAMP ros2 torque_sp ...  → Px4Ros2Logger cb_torque_sp()
TIMESTAMP ros2 thrust_sp ...  → Px4Ros2Logger cb_thrust_sp()
TIMESTAMP ros2 loc_pos ...    → Px4Ros2Logger cb_loc_pos()
TIMESTAMP ros2 loc_pos_sp ... → Px4Ros2Logger cb_loc_pos_sp()
TIMESTAMP ros2 motors ...     → Px4Ros2Logger cb_motors()
TIMESTAMP ros2 servos ...     → Px4Ros2Logger cb_servos()
TIMESTAMP ros2 ca_status ...  → Px4Ros2Logger cb_ca()
TIMESTAMP ros2 asvo ...       → Px4Ros2Logger cb_asvo() (Arch 13 only)
TIMESTAMP ros2 intent ...     → Px4Ros2Logger cb_intent() (Arch 13 only)
TIMESTAMP ros2 tilt_sp ...    → Px4Ros2Logger cb_tilt_sp() (Arch 13 only)
TIMESTAMP param ...           → fetch_and_log_parameters()
TIMESTAMP mavlink_rx_summary  → log_mavlink_rx_summary() (once, at t+3 s)
TIMESTAMP ros2_rx_summary     → log_ros2_rx_summary() (once, at t+4 s)
```

---

## Three writing contexts and thread safety

```
┌─────────────────────────────────────────────────────────────┐
│  asyncio event loop thread                                   │
│                                                             │
│  run() coroutine         → log_line()  → log_line_sync()    │
│  log_position_velocity() → log_line()  → log_line_sync()    │
│  log_health()            → log_line()  → log_line_sync()    │
│  log_mavlink_messages()  → asyncio.create_task(log_line())  │
│  (all other MAVSDK tasks)                                   │
└─────────────────────────────────────────────────────────────┘
              ↕  both use the same lock
┌─────────────────────────────────────────────────────────────┐
│  ROS2 daemon thread  "airship_ros2_logger"                  │
│                                                             │
│  cb_att()            → log_line_sync()                      │
│  cb_loc_pos()        → log_line_sync()                      │
│  ... (all 15+ callbacks)                                    │
└─────────────────────────────────────────────────────────────┘
```

`log_line_sync` uses a `threading.Lock` (`lock`) that is created in `flight_executor.run()` and passed to every logger function. The lock is the single serialisation point for the file. Without it, two threads could write simultaneously and produce a garbled line.

`log_mavlink_messages` internally uses a second lock (`mav_lock`) only for pymavlink `recv_match()` — to prevent the bulk param download and the continuous poll from interleaving pymavlink socket reads. This lock is never held while writing to the log file.
