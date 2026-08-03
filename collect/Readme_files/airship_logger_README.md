# `airship_logger.py` — LSTM Data Collection Entry Point

The only file you interact with from the command line.  
Contains no flight logic, no logging code, and no waypoint math — those live in the three modules it imports.

---

## Why roll/pitch/yaw are in the INPUT but only x/y/z are in the OUTPUT

This is the most common source of confusion.  The short answer:

> **The task is trajectory prediction — where will the airship be, not how it will be tilted.**

### Longer explanation

The feature vector fed **into** the LSTM is 18-dimensional and includes roll, pitch, sin\_yaw, cos\_yaw (indices 6–9):

```
INPUT (18 features per timestep, 40 timesteps = 2 s of history)
  position   : x, y, z
  velocity   : vx, vy, vz
  attitude   : roll, pitch, sin_yaw, cos_yaw
  setpoints  : x_sp, y_sp, z_sp
  actuators  : thrust_x, thrust_z, torque_z, servo_tilt, thr_ok
```

The LSTM output is only **3 values per timestep** (80 timesteps = 4 s forward):

```
OUTPUT (3 values per timestep)
  Δx, Δy, Δz   — residual displacement from the last known position
```

**Why roll is excluded from the output:**  
Roll is constrained by the buoyancy envelope.  At `ASP_BUOY_RATIO ≈ 0.95` the vehicle is nearly spherically buoyant — roll never exceeds ~10° during normal flight and always returns to near-zero when thrust is removed.  Predicting Δroll 4 s ahead adds noise without improving positional accuracy.

**Why pitch is excluded from the output:**  
Pitch is directly coupled to the servo tilt angle (`servo_tilt` feature).  The downstream path planner does not need to know future pitch — it needs to know future position.  Pitch at time `t+k` can be estimated from `servo_tilt` at `t+k` if needed, but it is never the primary planning variable.

**Why yaw is excluded from the output:**  
Two reasons:
1. **Wraparound**: raw yaw has a 0°/360° discontinuity.  You would need to predict `sin(yaw)` and `cos(yaw)` separately, doubling the angular output size to 2 values per step.
2. **Redundancy for position**: a trajectory planner needs future `(x, y, z)`.  Future yaw is a secondary quantity — it can be reconstructed approximately as `atan2(Δy, Δx)` from the predicted position sequence itself.

**The practical consequence:**  
If you need future attitude (e.g. for obstacle avoidance that also checks the nose direction), add a second output head to the model for `sin_yaw_future, cos_yaw_future`.  Do not mix it into the primary position prediction — it will distort the loss scaling because angular residuals (radians) are not on the same scale as positional residuals (metres).

```
3-DOF output (current)            6-DOF output (future extension)
───────────────────────           ────────────────────────────────
Δx, Δy, Δz  per step             Δx, Δy, Δz per step
                                  sin_yaw, cos_yaw per step  ← second head
                                  (separate loss weight needed)
```

---

## Role in the pipeline

```
YOU  →  airship_logger.py  (CLI, log path, headers)
              │
              ├── mission_generator.py   (what waypoints to fly)
              ├── flight_executor.py     (how to fly them)
              └── logger_streams.py      (what to log while flying)
```

`airship_logger.py` is the only file that knows about all three modules at once.  It wires them together and then hands off to `flight_executor.run()`.

---

## Code structure

```
airship_logger.py
│
├── Imports
│   ├── stdlib        : argparse, asyncio, datetime, math, pathlib.Path
│   ├── mavsdk        : PositionNedYaw  (waypoint type only — no flight calls here)
│   └── collect.*     : logger_streams as ls
│                       flight_executor as fx
│                       mission_generator: safe_random_waypoints,
│                                          random_circle_params,
│                                          random_line_params
│
├── _REPO_ROOT        module-level Path — parent of collect/
│                     used to build data/raw/ paths
│
├── _ned_bearing(x0, y0, x1, y1) → float
│   Pure math helper.  Returns compass bearing in degrees (0=North, CW).
│   Formula: atan2(east_delta, north_delta) in NED where x=North, y=East.
│   Used by _build_waypoints to face the airship in the direction of travel.
│
├── _build_waypoints(args, seed) → list[PositionNedYaw]
│   Calls mission_generator functions.
│   Returns NED OFFSET waypoints (relative to arm position, not absolute).
│   Always inserts hover-up as waypoints[0] with yaw_deg=0.0 placeholder.
│   flight_executor.run() adds arm_n/arm_e/arm_d and replaces hover yaw.
│
└── main()
    Called by __main__ block.
    ① parse args
    ② validate/negate hover_alt if positive
    ③ compute seed
    ④ build log file path  →  set logger_streams.LOG_FILE    ← MUST be first
    ⑤ write 6-line # header to the file
    ⑥ call _build_waypoints() to get offset list
    ⑦ asyncio.run(flight_executor.run(...))   ← blocks until flight ends
```

### Critical ordering constraint

```python
# ① Set LOG_FILE before anything logs
ls.LOG_FILE = log_path

# ② Write header (synchronous — file must already exist)
with open(log_path, "w") as f:
    f.write("# ...")

# ③ ONLY THEN call flight_executor — it will spawn logger_streams coroutines
#    that call log_line_sync() which opens LOG_FILE for appending
asyncio.run(fx.run(...))
```

If `ls.LOG_FILE` is not set before `fx.run()`, all logging writes to
`"airship_logger_default.txt"` in the current working directory.  That is
the module-level default in `logger_streams.py` and is intentionally obvious
so the mistake is noticed immediately.

### What `_build_waypoints` does NOT do

- It does not call MAVSDK — no drone connection happens here
- It does not add the arm position — all returned coordinates are offsets
- It does not set logging rates or start ROS2 — that is `flight_executor.run()`
- It does not validate that waypoints are within Gazebo world bounds (that
  is enforced upstream by `CONSTRAINTS["max_leg_xy_m"]` in `mission_generator`)

### Imports that must be available at launch

| Import | Package | Notes |
|--------|---------|-------|
| `mavsdk.offboard.PositionNedYaw` | `mavsdk` | Type only — no connection made here |
| `collect.logger_streams` | this repo | Sets `LOG_FILE` on the module object |
| `collect.flight_executor` | this repo | Reads `fx.WAYPOINT_CONV_RADIUS_M` etc. for log header |
| `collect.mission_generator` | this repo | No PX4 deps — always importable |

`mavsdk` and `pymavlink` are imported inside `flight_executor` and `logger_streams`, not here.  The import of `collect.flight_executor` at the top of this file triggers those imports immediately, so if `mavsdk` is not installed you will see the error at startup, not mid-flight.

---

## CLI reference

```bash
python -m collect.airship_logger [options]
```

| Flag | Type | Default | Description |
|------|------|---------|-------------|
| `--trial-id` | int | **required** | Trial number. Drives the RNG seed (`seed = trial_id × 1000`) and the output filename. |
| `--mission-type` | str | `randwp` | `randwp`, `circle`, `line`, `figure8`, `spiral`, `rectangle` |
| `--n-waypoints` | int | `5` | Number of random goal waypoints for `randwp`. Ignored for parametric types. |
| `--seed` | int | `trial_id × 1000` | Override RNG seed. Use only for debugging. |
| `--hover-alt` | float | `-8.0` | Initial hover altitude in NED metres (negative = above ground). Positive values are negated automatically. |
| `--no-fly` | flag | off | Connect and log but never arm. Safe for testing MAVLink/ROS2 connectivity. |
| `--no-ros2` | flag | off | Skip `Px4Ros2Logger`. Use when Micro-XRCE-DDS agent is not running. |
| `--log-file` | str | auto | Override the output `.txt` path. Auto path: `data/raw/trial_NNN_TYPE_seedSEED.txt` |

### Usage examples

```bash
# Standard 5-waypoint training trial
python -m collect.airship_logger --trial-id 1

# 10 waypoints, higher hover altitude
python -m collect.airship_logger --trial-id 2 --n-waypoints 10 --hover-alt -10

# Circle mission
python -m collect.airship_logger --trial-id 3 --mission-type circle

# Test MAVLink + ROS2 connectivity without arming
python -m collect.airship_logger --trial-id 99 --no-fly

# Test with no ROS2 (uXRCE agent not started yet)
python -m collect.airship_logger --trial-id 99 --no-fly --no-ros2

# Re-run a specific trial with exact same waypoints
python -m collect.airship_logger --trial-id 5 --seed 5000
```

---

## What this file actually does — step by step

```mermaid
flowchart TD
    A["python -m collect.airship_logger\n--trial-id 5 --n-waypoints 4"] --> B

    B["argparse.parse_args()\nValidate hover_alt sign"] --> C

    C["Compute seed\nseed = trial_id × 1000 = 5000\n(unless --seed override)"] --> D

    D["Build log file path\ndata/raw/trial_005_randwp_seed5000.txt\n(unless --log-file override)"] --> E

    E["Set logger_streams.LOG_FILE = log_path\nMUST happen before flight_executor.run()"] --> F

    F["Write 6-line # header to log file\ntrial_id, mission_type, seed,\nn_waypoints, hover_alt,\ngoal_radius, dwell_s, timeout_s"] --> G

    G["_build_waypoints(args, seed)\ncalls mission_generator\nreturns list of PositionNedYaw offsets"] --> H

    H["asyncio.run(\n  flight_executor.run(\n    waypoints, fly, use_ros2, trial_meta\n  )\n)"]
```

The `asyncio.run()` call blocks until the full flight is complete (or an exception propagates).  Everything after that point is in `flight_executor.py`.

---

## `_build_waypoints()` — how each mission type becomes a waypoint list

Every mission type starts with the same **hover-up waypoint** at `(0, 0, hover_alt)`.  This is always `waypoints[0]` and represents a pure vertical climb from the arm position.

`flight_executor.run()` converts these offsets to absolute NED positions by adding `arm_n, arm_e, arm_d` to each point.

### Heading rule

Each waypoint's `yaw_deg` is the compass bearing of the leg from the **previous point to that point** — computed by `_ned_bearing(x0, y0, x1, y1)`:

```
bearing = atan2(east_delta, north_delta)   [degrees, 0=North, CW positive]
```

Exception: the hover-up (index 0) carries `yaw_deg=0.0` as a placeholder.  `flight_executor` replaces it with the arm yaw so the airship does not rotate toward North during the climb.

### Per mission type

```
randwp
──────
  safe_random_waypoints(n, trial_id) → raw list of N+1 (x,y,z,spd) tuples
  raw[0] = (0,0,−8,0.5)  ← internal origin, discarded
  raw[1..N] = mission goals with leg-bearing yaw

  waypoints = [hover_up, WP1, WP2, ..., WPN]
  Total: N+1 items in the list


line
──────
  random_line_params(trial_id) → {heading_deg, speed, length}
  forward point  = (length·cos(hdg), length·sin(hdg), hover_alt)
  return point   = (0, 0, hover_alt)  with reverse bearing

  waypoints = [hover_up, forward_end, origin_return]
  Total: 3 items


circle / figure8 / spiral
──────────────────────────
  random_circle_params(trial_id) → {radius, omega, clockwise, altitude}
  4 cardinal points computed at N/E/S/W of the circle
  Note: airship flies STRAIGHT LINES between cardinal points, not true arcs
        (true arc streaming via sp_circle() is not yet wired)

  waypoints = [hover_up, N_cardinal, E_cardinal, S_cardinal, W_cardinal, origin]
  Total: 6 items
  z = p["altitude"]  (may differ from hover_alt — airship changes altitude
                       during the hover_up → N_cardinal transition)
```

---

## Log file format and location

### Auto-generated path

```
{repo_root}/data/raw/trial_{NNN}_{TYPE}_seed{SEED}.txt

Examples:
  data/raw/trial_001_randwp_seed1000.txt
  data/raw/trial_047_circle_seed47001.txt
  data/raw/trial_099_line_seed42.txt   (if --seed 42 was used)
```

### Header (first 6 lines, all starting with `#`)

```
# /home/ac02/airship_lstm/data/raw/trial_001_randwp_seed1000.txt
# format: <ISO-ts> <topic> <field>=<value> ...
# event lines mark flight phases
# generated: 2024-01-15T10:23:00.123456
# trial_id=1 mission_type=randwp seed=1000 n_waypoints=5 hover_alt_ned=-8.0
# goal_radius_m=3.0 goal_alt_m=1.5 dwell_s=3.0 timeout_s=50.0
```

### Body lines

```
2024-01-15T10:23:45.123 ros2 loc_pos ts=1705316625000000 x=1.23 y=-0.57 z=-8.01 vx=0.43 vy=-0.12 vz=0.04
2024-01-15T10:23:45.127 ros2 servos ts=1705316625020000 s0=-0.98 s1=0.02 s2=-0.00 s3=0.00
2024-01-15T10:23:45.131 event waypoint_start index=1 n=10.2 e=11.4 d=-9.8 d_to_wp_xy=15.3
2024-01-15T10:23:45.145 mavsdk_pos_vel n=1.23 e=-0.57 d=-8.01 vn=0.43 ve=-0.12 vd=0.04
2024-01-15T10:23:45.151 att_ctrl group=0 roll_torque=0.001 pitch_torque=-0.000 yaw_torque=0.023 thrust_z=-0.67
```

`event` lines are the phase markers used by `parse_log.py` to assign the `phase` column in the processed CSV.

---

## Connection overview and changing the transport

`airship_logger.py` sets up two independent connections to PX4, both handled by the modules it delegates to:

```
                        PX4 SITL process
                              │
               ┌──────────────┼──────────────┐
               │              │              │
       port 14540        port 14540     uXRCE-DDS
      (onboard)          (onboard)       bridge
               │              │              │
        MAVSDK System    pymavlink        ROS2 DDS
      (flight control)  (raw params,  (50 Hz topic
                         servo data,   subscriptions)
                         MAVLink msgs)
               │              │              │
      flight_executor   logger_streams   Px4Ros2Logger
```

### MAVSDK connection (flight control)

```python
# In flight_executor.run():
await drone.connect(system_address="udpin://0.0.0.0:14540")
```

This is a MAVSDK `System` object.  For SITL it listens on all interfaces port 14540.  For a real vehicle over WiFi or LAN, change this to:

```python
await drone.connect(system_address="udp://192.168.1.100:14540")
```

### pymavlink connection (parameters + raw MAVLink monitoring)

```python
# In flight_executor.py constants:
MAVLINK_CONNECTION          = "udp:127.0.0.1:14540"
MAVLINK_CONNECTION_FALLBACK = "udpin:0.0.0.0:14550"
```

`connect_mavlink()` tries these two strings in order.  pymavlink connection strings support all transports:

| Transport | String format | When to use |
|-----------|---------------|-------------|
| UDP unicast to SITL | `udp:127.0.0.1:14540` | Default — SITL on same machine |
| UDP listen (any source) | `udpin:0.0.0.0:14550` | Fallback, GCS port |
| UDP to real vehicle WiFi | `udp:192.168.1.100:14540` | Vehicle on local network |
| TCP to companion computer | `tcp:192.168.1.100:5760` | MAVProxy/router bridge |
| USB/serial | `/dev/ttyUSB0,57600` | USB telemetry radio or direct USB |
| Serial on Windows | `COM3,57600` | Windows USB telemetry |

**To use a different transport**, change the two constants at the top of `flight_executor.py`:

```python
# Example: vehicle connected via WiFi at 192.168.4.1
MAVLINK_CONNECTION          = "udp:192.168.4.1:14540"
MAVLINK_CONNECTION_FALLBACK = "tcp:192.168.4.1:5760"
```

Or pass a CLI `--mav-conn` flag (not yet implemented — would need to thread it through `airship_logger.main()` → `flight_executor.run()`).

**Important**: the onboard port 14540 streams `ACTUATOR_CONTROL_TARGET`, `SERVO_OUTPUT_RAW`, and `ATTITUDE_TARGET` at full rate.  The GCS port 14550 does not stream these by default.  Always prefer 14540 for data collection.

### ROS2 / Micro-XRCE-DDS

No connection string is needed — `Px4Ros2Logger` uses the ROS2 DDS discovery mechanism.  It works as long as:
1. The Micro-XRCE-DDS agent is running (`MicroXRCEAgent udp4 -p 8888`)
2. PX4 has `uxrce_dds_client start` running
3. The `px4_msgs` ROS2 package is built in your workspace

Use `--no-ros2` if any of these are not satisfied.  MAVLink-only logging still captures all actuator and servo data.

---

## cursor_changes

Changes in this file from the Cursor USB/serial collection session (2026-08-03):

- Added CLI flags `--serial PATH` and `--baud N` (default `115200`)
- On `--serial`: import and `start()` `collect.serial_link.SerialUdpLink`, then
  `stop()` in a `finally` block around `asyncio.run(fx.run(...))`
- Pass `mavsdk_conn=fx.MAVSDK_CONNECTION` and
  `mavlink_conns=(fx.MAVLINK_CONNECTION_FALLBACK,)` into `fx.run` so pymavlink
  listens on UDP 14550 while the fan-out feeds both 14540 and 14550
- Print a warning when `--serial` is used without `--no-ros2`
- Append `# serial=… baud=…` to the raw log header in serial mode
- Usage docstring updated with a serial example
- **Defaults without `--serial` are unchanged** (SITL UDP)

Note: the older comment in this README that `--mav-conn` is “not yet
implemented” is superseded for the USB case by `--serial` + `serial_link.py`.
See [Readme_serial_link.md](Readme_serial_link.md).

