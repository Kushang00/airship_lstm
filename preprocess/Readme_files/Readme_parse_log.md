# parse_log.py

Converts raw `.txt` logger output (from `airship_logger.py`) into a uniform 20 Hz CSV file where all ROS2 topics are aligned to the same time grid.

---

## Problem: why alignment is needed

The logger writes each ROS2 topic at its own native rate:

| Topic | Native rate | Fields |
|---|---|---|
| `att` | ~200 Hz | roll, pitch, yaw |
| `loc_pos` | ~100 Hz | x, y, z, vx, vy, vz |
| `loc_pos_sp` | ~50 Hz | x_sp, y_sp, z_sp |
| `thrust_sp` | ~50 Hz | thrust_x, thrust_y, thrust_z |
| `torque_sp` | ~50 Hz | torque_x, torque_y, torque_z |
| `servos` | ~50 Hz | s0 (servo_tilt) |
| `ca_status` | ~50 Hz | thr_ok |

Raw lines look like this:

```
2024-08-01T10:22:31.054  ros2 att ts=1722504151.054 roll=0.012 pitch=-0.003 yaw=1.571
2024-08-01T10:22:31.060  ros2 loc_pos ts=1722504151.060 x=3.41 y=1.22 z=-7.50 vx=0.11 vy=0.03 vz=0.00
2024-08-01T10:22:31.075  ros2 servos ts=1722504151.075 s0=-0.93
```

They are not aligned to each other — each row belongs to exactly one topic.

---

## Pipeline

```mermaid
flowchart TD
    A["data/raw/trial_NNN_TYPE_seedSEED.txt\n(raw logger output)"] --> B

    B["Step 1: Parse lines by topic\nusing per-topic regex patterns\n→ one DataFrame per topic\n  with 'time_s' column"]

    B --> C["Step 2: Build common 20 Hz time grid\n0.05 s steps\nfrom global t_start to t_end"]

    C --> D["Step 3: Interpolate each topic\nonto the shared grid\n(linear interpolation)"]

    D --> E["Step 4: Forward-fill short gaps\n≤ 3 samples (0.15 s)\nLarger gaps → NaN"]

    E --> F["Step 5: Tag rows with phase label\n'pre_flight' / 'dynamic' / 'post_flight'\nbased on 'event' lines in the log"]

    F --> G["data/raw/trial_NNN_TYPE_seedSEED.csv\n(uniform 20 Hz, all topics merged)"]
```

---

## Output CSV columns

| Column | Source topic | Notes |
|---|---|---|
| `time_s` | wall clock | seconds since first line in file |
| `phase` | `event` lines | `pre_flight`, `dynamic`, `post_flight` |
| `x`, `y`, `z` | `loc_pos` | NED position (m) |
| `vx`, `vy`, `vz` | `loc_pos` | NED velocity (m/s) |
| `roll`, `pitch`, `yaw` | `att` | Euler angles (rad) |
| `x_sp`, `y_sp`, `z_sp` | `loc_pos_sp` | commanded setpoint (m) |
| `thrust_x`, `thrust_y`, `thrust_z` | `thrust_sp` | body-frame force demand |
| `torque_x`, `torque_y`, `torque_z` | `torque_sp` | body-frame torque demand |
| `servo_tilt` | `servos` s0 | normalized tilt, −1 to +1 |
| `thr_ok` | `ca_status` | 1 = not saturated, 0 = saturated |

> `yaw` is kept raw here. `sin_yaw` / `cos_yaw` are added by the next step (`trim_and_derive.py`).

---

## Regex pattern format

Each topic uses a compiled regex that captures values in column order:

```python
"loc_pos": (
    ["x", "y", "z", "vx", "vy", "vz"],
    re.compile(
        r"ros2 loc_pos ts=\S+ "
        r"x=(\S+) y=(\S+) z=(\S+) "
        r"vx=(\S+) vy=(\S+) vz=(\S+)"
    ),
),
```

To add a new logged field, add a new entry to `_PATTERNS` with matching column names and regex capture groups.

---

## Usage

```bash
# Single file
python preprocess/parse_log.py data/raw/trial_001_randwp_seed0.txt

# Batch — all .txt files in a folder
python preprocess/parse_log.py data/raw/
```

Output is written to the same directory as the input, with the `.txt` extension replaced by `.csv`.

---

## Interpolation vs. forward-fill

- **Interpolation** (linear) is used first — handles topics that fire slightly off the 20 Hz grid.
- **Forward-fill** covers up to 3 consecutive missing samples (0.15 s) — handles brief dropouts.
- Gaps wider than 3 samples become `NaN` and will cause `trim_and_derive.py` to flag or reject the trial.

---

## What comes next

`parse_log.py` → **[trim_and_derive.py](Readme_trim_and_derive.md)** → build_windows.py → normalize.py

---

## cursor_changes

Changes in `preprocess/parse_log.py` from the Cursor session (2026-08-03)
that also added USB serial collection and a dummy raw log for smoke tests:

1. **Event fields kept as strings**  
   Previously every captured group was coerced with `float(...)`, so
   `event_name` values like `offboard_started` became `NaN` and
   `add_phase_column()` never matched.  Event rows now store name/detail as
   strings; sensor topics still parse as floats.

2. **20 Hz grid uses sensor topics only**  
   `build_20hz_grid()` ignores the `event` DataFrame when computing
   `t_start` / `t_end`.  Early connect events no longer create leading empty
   rows before the first `loc_pos` / `att` / … sample.

Smoke-test input created in the same session:

```
data/raw/trial_000_randwp_seed0.txt
```

```bash
python3 preprocess/parse_log.py data/raw/trial_000_randwp_seed0.txt
python3 preprocess/trim_and_derive.py data/raw/trial_000_randwp_seed0.csv
```

