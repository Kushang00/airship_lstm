# `collect/` — LSTM Data Collection

Four files that together replace the original monolithic
`basic_waypoints_copy.py` for LSTM training data collection.

```
collect/
├── airship_logger.py     CLI entry point (argparse, log header, wires modules)
├── flight_executor.py    Async flight state machine (arm → OFFBOARD → land)
├── logger_streams.py     All logging (ROS2, MAVLink, MAVSDK telemetry, params)
├── mission_generator.py  Pure math (waypoints, parametric shapes, RNG)
└── serial_link.py        Serial↔UDP fan-out for USB / WSL PTY (--serial only)
```

No file imports from a "later" file in that list (except `airship_logger`
optionally importing `serial_link` when `--serial` is passed).  
`logger_streams` → no imports from this repo.  
`flight_executor` → imports only `logger_streams`.  
`serial_link` → no imports from this repo.  
`airship_logger` → imports all of the above.

---

## Quick Start

```bash
# Source PX4/ROS2 environment first
source ~/dev_ws/install/setup.bash

# Collect trial 1 with 5 random waypoints
python -m collect.airship_logger --trial-id 1

# Collect trial 2 with 10 waypoints
python -m collect.airship_logger --trial-id 2 --n-waypoints 10

# Test logging only, do not arm
python -m collect.airship_logger --trial-id 3 --no-fly

# Circle mission, no ROS2 (useful if uXRCE agent is not running)
python -m collect.airship_logger --trial-id 4 --mission-type circle --no-ros2

# Real FC over WSL USB bridge (see WSL_bridge.md + Readme_serial_link.md)
python -m collect.airship_logger --trial-id 1 --serial ~/ttyUSB0 --no-fly --no-ros2
```

Logs go to: `data/raw/trial_NNN_TYPE_seedSEED.txt`

---

## CLI Options

| Flag | Default | Meaning |
|------|---------|---------|
| `--trial-id N` | *required* | Integer trial number; also drives the RNG seed |
| `--mission-type TYPE` | `randwp` | `randwp`, `circle`, `line`, `figure8`, `spiral`, `rectangle` |
| `--n-waypoints N` | `5` | Number of random waypoints for `randwp` missions (see §Waypoint Count) |
| `--hover-alt M` | `-8.0` | Hover altitude in NED metres for the initial climb waypoint (e.g. `-10.0` = 10 m AGL). Pass positive values and they are negated automatically. |
| `--seed S` | `trial_id × 1000` | Override RNG seed for exact reproducibility |
| `--no-fly` | off | Log only — connect and log telemetry but never arm |
| `--no-ros2` | off | Skip `Px4Ros2Logger` (use if uXRCE-DDS agent is not running) |
| `--log-file PATH` | auto | Override the output `.txt` path |
| `--serial PATH` | off | USB/WSL PTY path (e.g. `~/ttyUSB0`); starts `serial_link` fan-out. Omit for SITL. See [Readme_serial_link.md](Readme_serial_link.md) |
| `--baud N` | `115200` | Serial baud when `--serial` is set |

---

## Waypoint Count (`--n-waypoints`)

`--n-waypoints N` controls how many **mission waypoints** `safe_random_waypoints`
generates.

```
python -m collect.airship_logger --trial-id 5 --n-waypoints 4
→ mission has 4 lateral goal waypoints

python -m collect.airship_logger --trial-id 6 --n-waypoints 10
→ mission has 10 lateral goal waypoints
```

Internally, `safe_random_waypoints(n=N)` returns `N+1` tuples:

```
index 0 : (0.0, 0.0, -8.0, 0.5)   ← hover origin — NOT a mission waypoint
index 1 : (x1,  y1,  z1,  spd1)   ← mission waypoint 1
index 2 : (x2,  y2,  z2,  spd2)   ← mission waypoint 2
...
index N : (xN,  yN,  zN,  spdN)   ← mission waypoint N
```

`airship_logger._build_waypoints()` strips `raw[0]` (the hover origin) with
`raw[1:]` and passes the N goal tuples to `flight_executor.run()`.

**Practical tradeoffs:**

| N | Approx flight time | LSTM windows per trial |
|---|-------------------|----------------------|
| 3 | ~3–4 min | ~150–200 |
| 5 | ~5–7 min | ~300–400 |
| 8 | ~8–12 min | ~500–700 |
| 10 | ~10–15 min | ~600–900 |

Each waypoint leg takes 20–50 seconds depending on distance and speed.
More waypoints = more diverse heading changes per trial but longer flight time.

---

## Seeding and Reproducibility

Default seed: `seed = trial_id × 1000`.

```
trial_id=1  → seed=1000
trial_id=47 → seed=47000
```

Multiplying by 1000 leaves a gap between adjacent trial seeds.  If you need
to generate sub-variants of a trial (e.g., to debug a specific waypoint
layout), use `--seed 1001`, `--seed 1002`, etc. — these fall between
`trial 1` (seed 1000) and `trial 2` (seed 2000) and will never collide with
the default seed for any other trial.

**Same `--trial-id` always produces the same waypoints.**
Running `--trial-id 5` twice on different days produces identical waypoints.
This is intentional: you can re-fly a failed trial and get the same spatial
coverage.

Override with `--seed` only for debugging or when you need a specific seed
that is independent of trial numbering:

```bash
python -m collect.airship_logger --trial-id 99 --seed 42
```

The log header records both `trial_id` and `seed`:
```
# trial_id=99 mission_type=randwp seed=42 n_waypoints=5
```

---

## Hover-Up, Hover-Down, and What They Are

### Hover-up: explicit first waypoint

The first waypoint in **every** mission type is a pure vertical climb to
`--hover-alt` (default −8 m NED = 8 m AGL), directly above the arm position:

```
waypoints[0] = PositionNedYaw(0.0, 0.0, hover_alt, 0.0)
```

`wait_for_waypoint_reached()` applies the normal convergence criterion
(3 m radius, 1.5 m altitude, 0.25 m/s speed gate, 3 s dwell) to this
waypoint exactly as it does for lateral mission waypoints.  The airship
must fully converge at hover altitude before the first lateral leg begins.

Use `--hover-alt` to change the initial climb height per trial:

```bash
# standard 8 m hover
python -m collect.airship_logger --trial-id 1

# higher hover, useful for larger circle missions
python -m collect.airship_logger --trial-id 2 --mission-type circle --hover-alt -12.0

# positive value is accepted and negated automatically
python -m collect.airship_logger --trial-id 3 --hover-alt 10
```

In `airship_logger._build_waypoints()`, `safe_random_waypoints(n=N)` still
returns `raw[0] = (0, 0, -8, 0.5)` as an internal origin reference, but it
is replaced by the explicit `hover_alt` waypoint.  The random mission
waypoints `raw[1:]` start from the internal origin (all x/y/z values are
offsets from arm position), so changing `hover_alt` does not change the
spatial layout of the lateral legs.

**Why keeping this separate matters for the LSTM:**  
The climb segment and the first lateral leg involve fundamentally different
dynamics (pure vertical vs combined thrust + tilt).  Mixing them into one
implied first leg would contaminate the start of every trial with
climb-mode data.  Having a dedicated hover-up waypoint means
`trim_and_derive.py`'s `TRIM_START_S=12` trim cleanly removes the arm
transient and the early climb, leaving only converged hover-at-altitude
data and lateral mission legs in the processed CSV.

### Hover-down and landing

After the final observation hold (`FINAL_OBSERVATION_S = 5 s`), the code
calls `offboard.stop()`.  This exits OFFBOARD mode and PX4 reverts to its
previous mode (typically position hold).  The script then waits for
`LandedState.ON_GROUND`.

**There is no explicit hover-down setpoint.**  The original
`basic_waypoints_copy.py` sent a descent setpoint to bring the airship to
a lower hover altitude before landing.  Here, landing depends on PX4 knowing
to descend on its own, which happens if the airship is configured for
`ASP_BUOY_RATIO < 1.0` so it sinks passively when thrust is removed.

Again, a known gap.  If the airship hovers indefinitely after OFFBOARD stop,
add an explicit descend setpoint before `offboard.stop()`.

### HOVER_UP / CRUISE_FWD / CRUISE_BACK / HOVER_DOWN in the logs

These names come from PX4's `AirshipGeometryIntent` message, which
describes the **servo tilt control mode** — not the flight phase.  They
are logged by `logger_streams.Px4Ros2Logger` when the
`/fmu/out/airship_geometry_intent` topic fires:

```
mode=0  → HOVER_UP      servo tilted so thrust points upward
mode=1  → CRUISE_FWD    servo tilted for forward cruise thrust
mode=2  → CRUISE_BACK   servo tilted for reverse cruise thrust
mode=3  → HOVER_DOWN    servo tilted downward (emergency descent)
```

These are PX4 internal state labels for the Arch 13 airship firmware.  They
describe what the servo tilt controller is doing, not which waypoint you are
flying to.  They are preserved exactly from `basic_waypoints_copy.py` and
are valuable training features because they tell you which physical
configuration the airship was in during each logged sample.

The tilt setpoint topic (`/fmu/out/airship_tilt_setpoint`) adds VTOL-style
names:

```
HOVER, TRANS_CRUISE, CRUISE, TRANS_HOVER, HOVER_DOWN, BRAKE_HOVER,
SOFT_DECEL, HARD_BRAKE
```

Both sets of names appear in the raw `.txt` log and survive into the
processed CSV as the `servos` feature column (the actual tilt signal is
`servos s0`).

---

## Crash and Mission Failure Handling

If the airship crashes or OFFBOARD is lost mid-flight:

1. The `asyncio` exception propagates up to `run()`.
2. The `finally` block in `run()` cancels all log tasks and stops ROS2.
3. The log file is **not deleted** — it exists but ends abruptly.
4. The last line will be a `waypoint_start` event without a matching
   `waypoint_end` for that leg.

**What happens to the log file:**

`trim_and_derive.py` applies `MIN_DURATION_S = 30` as a quality gate.  A
crashed trial that lasted < 30 s of usable post-trim data will be rejected
automatically.  A trial that crashed at waypoint 4 of 5 (after > 30 s of
clean data) will pass the gate — you get data for the first 3–4 legs even
if the final leg is missing.

**No hover-down or disarm happens on crash** because the airship is no
longer responsive to MAVSDK commands.  PX4's own failsafe takes over.  The
`disarmed` event will not appear in the log.

**How to identify crashed logs:**
```python
# In parse_log.py post-processing: look for incomplete event pairs
with open(log_path) as f:
    events = [l for l in f if "event" in l]
if not any("disarmed" in e for e in events):
    print("WARNING: log missing disarm event — possible crash")
```

---

## Differences from `basic_waypoints_copy.py`

> `basic_waypoints_copy.py` lives at
> `PX4-Autopilot-itvt/src/modules/control_allocator/logs/` and must
> never be modified.  All LSTM-specific work lives here.

| Aspect | `basic_waypoints_copy.py` | This repo (`airship_logger.py` + modules) |
|--------|--------------------------|-------------------------------------------|
| **File count** | 1 monolithic file (~1469 lines) | 4 focused files (total ~900 lines) |
| **Waypoints** | Hardcoded list | Generated by `mission_generator.py` from `--trial-id` |
| **ROS2 logging rate** | `ROS2_DECIMATE_US = 500_000` (2 Hz) | `ROS2_DECIMATE_US = 20_000` (50 Hz raw → 20 Hz after parse) |
| **Convergence radius** | 2.0 m (strict test criterion) | 3.0 m (training: tolerates airship underactuation) |
| **Convergence dwell** | 5.0 s | 3.0 s |
| **Convergence timeout** | 120 s | 50 s (+ forced advance if within 5 m) |
| **Speed gate** | Not present | `spd < 0.25 m/s` prevents advance during overshoot |
| **Hover-up phase** | Explicit dedicated climb phase | Implicit (first mission WP drives climb) |
| **Hover-down phase** | Explicit descent before disarm | Not yet implemented (OFFBOARD stop only) |
| **Log file** | Single hardcoded path | `data/raw/trial_NNN_TYPE_seedSEED.txt` |
| **Log header** | No header | 6-line `#`-prefixed header with all trial metadata |
| **Parameter snapshot** | Not present | `fetch_and_log_parameters()` at startup |
| **CLI** | None — edit constants in file | `argparse` CLI with `--trial-id`, `--n-waypoints`, etc. |
| **Mission types** | None — one hardcoded shape | `randwp`, `circle`, `line`, `figure8`, `spiral`, `rectangle` |

**What is preserved exactly from `basic_waypoints_copy.py`:**
- All MAVSDK telemetry coroutines (`log_position_velocity`, `log_attitude`, etc.)
- All 17+ ROS2 topic subscriptions in `Px4Ros2Logger`
- The `HOVER_UP` / `CRUISE_FWD` / `CRUISE_BACK` / `HOVER_DOWN` named-position logging
- All VTOL state names in tilt setpoint logging
- The MAVLink message monitor (`log_mavlink_messages`) with all message types
- `request_mavlink_streams()` stream interval settings (50 Hz for key topics)
- `fetch_mavlink_param_sync()` and the full `PARAMS_TO_FETCH` list
- `CA_R_REV == 4` pre-flight safety check (abort if M2 cannot reverse → no yaw)
- `wait_for_ekf_stable()` consecutive-seconds gate (prevents arming into EKF startup noise)
- `wait_for_stable_attitude()` pre-arm attitude + velocity gate
- Log format: space-separated `key=value` per line, one per topic fire

---

## File Responsibilities (No Overlap)

### `mission_generator.py` — pure math

No MAVSDK, ROS2, or MAVLink imports.  Can be imported and unit-tested on any
machine.

Exports:
- `CONSTRAINTS` — safety bounds dict
- `safe_random_waypoints(n, trial_id)` — random polar-sampled waypoints
- `sp_line()`, `sp_circle()`, `sp_figure8()`, `sp_spiral()`, `sp_rectangle()` — parametric setpoints
- `random_circle_params()`, `random_line_params()` — parameter randomisers
- `waypoint_leg_info()` — debug printer

### `logger_streams.py` — all logging infrastructure

No mission or waypoint logic.

Exports:
- `LOG_FILE` — module-level str; set by `airship_logger.main()` before use
- Rate constants, `PARAMS_TO_FETCH` list
- `log_line_sync()`, `log_line()`, `log_event()` — core writers
- `fetch_mavlink_param_sync()`, `get_cached_mavlink_param()`, `wait_for_mavlink_param_cache_sync()` — param helpers
- `Px4Ros2Logger` — subscribes to 15–20 uXRCE-DDS topics, decimates at 50 Hz
- `log_position_velocity()`, `log_attitude()`, …, `log_health()` — MAVSDK coroutines
- `log_mavlink_messages()` — polls all MAVLink types, rate-limits
- `request_mavlink_streams()` — sets 50 Hz intervals via `MAV_CMD_SET_MESSAGE_INTERVAL`
- `fetch_and_log_parameters()` — startup parameter snapshot
- `log_mavlink_rx_summary()`, `log_ros2_rx_summary()` — diagnostic summaries

### `flight_executor.py` — flight state machine

Imports only `logger_streams`.  No waypoint generation.

Exports:
- Connection and timing constants (`OFFBOARD_RATE_HZ`, `ARM_SETTLE_S`, etc.)
- Convergence constants (`WAYPOINT_CONV_RADIUS_M`, `WAYPOINT_HOLD_S`, etc.)
- `get_px4_param_int()`, `connect_mavlink()`
- `wait_for_position()`, `wait_until_armed()`, `wait_for_ekf_stable()`, `wait_for_stable_attitude()`
- `get_current_ned()`, `get_current_attitude_deg()`
- `stream_position_setpoint()`, `wait_for_waypoint_reached()`
- `run(waypoints, fly, use_ros2, trial_metadata)` — main coroutine

### `airship_logger.py` — entry point only

Argparse, log file path, log header, waypoint construction from `mission_generator`
output, calls `flight_executor.run()`.  Contains no physics, no logging coroutines,
no MAVLink code.

---

## Full Flight Sequence (training run)

```
airship_logger.main()
  │
  ├─ Configure LOG_FILE, write 6-line header
  ├─ _build_waypoints() → N offsets from mission_generator
  │
  └─ flight_executor.run(waypoints)
       │
       ├─ MAVSDK connect (udpin://0.0.0.0:14540)
       ├─ Px4Ros2Logger.start()    ← logger_streams
       ├─ connect_mavlink()         ← pymavlink udp:127.0.0.1:14540
       ├─ request_mavlink_streams() ← set 50 Hz for SERVO_OUTPUT_RAW etc.
       ├─ wait_for_mavlink_param_cache()  ← bulk param download
       │
       ├─ TELEMETRY TASKS STARTED (all async, run concurrently)
       │   log_position_velocity, log_attitude, log_angular_velocity,
       │   log_flight_mode, log_armed, log_in_air, log_landed_state,
       │   log_health, log_mavlink_messages, log_mavlink_rx_summary,
       │   log_ros2_rx_summary, fetch_and_log_parameters
       │
       ├─ wait_for_position()
       ├─ wait_for_ekf_stable()    ← 5 s consecutive valid EKF
       │
       ├─ [--no-fly: wait and return]
       │
       ├─ get_px4_param_int("CA_R_REV") == 4 check (abort if not)
       ├─ wait_for_stable_attitude()   ← |roll|<5°, |pitch|<5°, spd<0.25 m/s
       ├─ drone.action.arm()
       ├─ wait_until_armed()
       ├─ sleep ARM_SETTLE_S=5 s
       │
       ├─ capture arm_position (NED) → all WPs become absolute
       │
       ├─ stream_position_setpoint(wps[0], SETPOINT_WARMUP_S=1 s)
       ├─ drone.offboard.start()
       │
       ├─ FOR each waypoint:
       │   log waypoint_start
       │   wait_for_waypoint_reached()   ← 3 m + 0.25 m/s + 3 s dwell
       │   log waypoint_end
       │
       ├─ final observation hold (FINAL_OBSERVATION_S=5 s)
       ├─ drone.offboard.stop()
       │
       ├─ wait for LandedState.ON_GROUND
       ├─ drone.action.disarm()
       ├─ sleep POST_DISARM_LOG_S=60 s  ← 60 s extra log after motors stop
       │
       └─ FINALLY: cancel tasks, ros2.log_summary(), ros2.stop()
```

---

## Convergence Criterion Explained

Each waypoint runs `wait_for_waypoint_reached()`.  Advancing to the next
waypoint requires **all three** to hold simultaneously for 3 seconds:

```
dist_xy < 3.0 m       horizontal distance to goal
|dz|    < 1.5 m       altitude error
speed   < 0.25 m/s    airship is decelerating, not passing through
```

Without the speed gate, the airship can pass through the goal radius at
full speed and trigger a false convergence.  At `ASP_XY_VEL_MAX = 1 m/s`,
the airship can cross a 6 m diameter circle in ~6 seconds without slowing.

**Timeout fallback:** if 50 seconds pass without convergence:
- dist < 5 m → advance anyway (logged as `waypoint_timeout_advance`)
- dist ≥ 5 m → leg is marked failed (logged as `waypoint_timeout_fail`),
  still advance to avoid a stuck mission

The 50 s / 5 m fallback is intentionally generous because the airship
has underactuation (limited yaw authority).  The LSTM training pipeline
does not require perfect convergence — it requires representative dynamics
data.

---

## Log File Format

One line per topic fire, space-separated `key=value`:

```
2024-01-15T10:23:45.123456 ros2 loc_pos ts=1705316625000000 x=1.234 y=-0.567 z=-8.012 vx=0.432 vy=-0.123 vz=0.045
2024-01-15T10:23:45.127890 ros2 servos ts=1705316625020000 s0=-0.987 s1=0.023 s2=-0.002 s3=0.001
2024-01-15T10:23:45.131234 event waypoint_start index=0 n=3.450 e=-1.230 d=-8.000 d_to_wp_xy=14.2
2024-01-15T10:23:45.145678 mavsdk_pos_vel n=1.234 e=-0.567 d=-8.012 vn=0.432 ve=-0.123 vd=0.045
2024-01-15T10:23:45.151234 att_ctrl group=0 roll_torque=0.0012 pitch_torque=-0.0003 yaw_torque=0.0234 thrust_z=-0.6700
```

`event` lines mark flight phases used by `parse_log.py` to assign the
`phase` column.  `parse_log.py` reads all lines, builds per-topic streams,
and resamples to a 20 Hz grid.

---

## cursor_changes

Changes made in the Cursor session that introduced USB/WSL serial collection
and a small preprocess/parse fix (2026-08-03).

### New files
- `collect/serial_link.py` — exclusive serial↔UDP fan-out (`SerialUdpLink`)
- `collect/Readme_files/Readme_serial_link.md` — docs for the module above
- `data/raw/trial_000_randwp_seed0.txt` — short dummy raw log for preprocess smoke tests
- `WSL_bridge.md` (repo root) — Windows COM → WSL `~/ttyUSB0` TCP serial bridge notes

### `collect/airship_logger.py`
- Added CLI `--serial PATH` and `--baud N` (default 115200)
- When `--serial` is set: start `SerialUdpLink`, pass `mavlink_conns=(MAVLINK_CONNECTION_FALLBACK,)`, stop link in `finally`
- Warn if `--serial` without `--no-ros2`
- Log header gains `# serial=… baud=…` when serial mode is used
- SITL path (no `--serial`) unchanged

### `collect/flight_executor.py`
- Added `MAVSDK_CONNECTION = "udpin://0.0.0.0:14540"` (was a hardcoded literal in `run()`)
- `connect_mavlink(conn_strs=None)` accepts an optional override list; default still tries 14540 then 14550
- `run(..., mavsdk_conn=MAVSDK_CONNECTION, mavlink_conns=None)` — optional connection overrides; defaults preserve SITL behaviour

### `preprocess/parse_log.py` (see also preprocess Readme)
- Keep `event` name/detail as strings (phase tagging was broken when coerced to float → NaN)
- Build the 20 Hz grid from **sensor** topics only (exclude `event` from `t_start`/`t_end`)

### Related docs updated
- This file: tree + CLI table + serial quick-start example
- `airship_logger_README.md`, `flight_executor_README.md`, `Readme_parse_log.md` — each has a `cursor_changes` section

