# `preprocess/` — From Raw Flight Logs to LSTM Tensors

First-time overview of the preprocessing package.  
Per-script details live in [`Readme_files/`](Readme_files/).

This stage sits between **data collection** (`collect/`) and **training** (`model/`):

```
collect/          →  data/raw/*.txt
preprocess/       →  data/raw/*.csv  →  data/processed/*.csv  →  data/lstm_ready/*.npy
model/            →  train / evaluate
```

All commands below assume you are in the **repo root** (`airship_lstm/`).

---

## What this package does (in one paragraph)

The logger writes messy, multi-rate text lines (ROS2 / MAVSDK / events).  
Preprocess turns those into clean, fixed-rate training samples: each sample is  
**2 s of history (18 features)** predicting **4 s of future position residuals (Δx, Δy, Δz)**.  
Only the usable mid-flight “dynamic” segment of each trial is kept; bad trials are rejected;  
surviving windows are split into train/val/test and feature-normalized.

---

## Folder structure

```
preprocess/
├── README.md                          ← this file (start here)
├── parse_log.py                       Step 1 — .txt → aligned 20 Hz CSV
├── trim_and_derive.py                 Step 2 — trim + quality gate → processed CSV
├── build_windows.py                   Step 3 — sliding windows → X/y .npy
├── normalize.py                       Step 4 — StandardScaler on X only
└── Readme_files/
    ├── Readme_parse_log.md
    ├── Readme_trim_and_derive.md
    ├── Readme_build_windows.md
    └── Readme_normalize.md
```

Related data / metadata (outside this folder):

```
data/raw/           raw .txt logs + parse_log .csv
data/processed/     trimmed CSVs that passed quality checks
data/lstm_ready/    X_*.npy, y_*.npy, scaler.pkl
metadata/
  trial_log.csv     which trials exist, split, quality  ← required for step 3
  dataset_stats.json summary written by steps 3–4
```

---

## End-to-end pipeline

```mermaid
flowchart LR
  A["data/raw/\ntrial_*.txt"] --> B["1. parse_log.py"]
  B --> C["data/raw/\ntrial_*.csv\n20 Hz, all phases"]
  C --> D["2. trim_and_derive.py"]
  D --> E["data/processed/\ntrial_*.csv\ndynamic only"]
  E --> F["Register in\nmetadata/trial_log.csv"]
  F --> G["3. build_windows.py"]
  G --> H["data/lstm_ready/\nX_*.npy y_*.npy"]
  H --> I["4. normalize.py"]
  I --> J["data/lstm_ready/\nnormalized X_*.npy\n+ scaler.pkl"]
  J --> K["model/train.py"]
```

| Step | Script | Input | Output | Why |
|------|--------|-------|--------|-----|
| 1 | `parse_log.py` | `*.txt` | `data/raw/*.csv` | Align multi-rate topics onto one 20 Hz grid |
| 2 | `trim_and_derive.py` | raw `*.csv` | `data/processed/*.csv` | Keep cruise dynamics; reject bad trials |
| — | *(manual)* | PASS printout | `metadata/trial_log.csv` row | Tell later steps which trials/splits to use |
| 3 | `build_windows.py` | processed CSVs + trial log | `X_*.npy`, `y_*.npy` | Cut overlapping 2 s → 4 s windows |
| 4 | `normalize.py` | raw `X_*.npy` | overwritten `X_*.npy` + `scaler.pkl` | Zero-mean / unit-std features (train fit only) |

Steps **must run in order**. Steps 3–4 rebuild the full dataset from whatever is registered as `quality=pass`.

---

## First-time walkthrough

### 0. Dependencies

```bash
pip install numpy pandas scikit-learn
# optional for smoke test with dummy log already in repo:
# data/raw/trial_000_randwp_seed0.txt
```

### 1. Parse one (or all) raw logs

```bash
# single file
python3 preprocess/parse_log.py data/raw/trial_001_randwp_seed1000.txt

# or everything under data/raw/
python3 preprocess/parse_log.py data/raw/
```

Creates `data/raw/trial_001_randwp_seed1000.csv` next to the `.txt`.

### 2. Trim and quality-check

```bash
python3 preprocess/trim_and_derive.py data/raw/trial_001_randwp_seed1000.csv
# or: python3 preprocess/trim_and_derive.py data/raw/
```

- **PASS** → writes `data/processed/trial_001_randwp_seed1000.csv` and prints duration / RMS track error  
- **FAIL** → nothing written to `processed/`; reason printed (too short, NaN gap, tracking error, …)

### 3. Register the trial

Edit `metadata/trial_log.csv` (see [`metadata/README.md`](../metadata/README.md)).  
A trial **not listed** (or listed with `quality=fail`) is invisible to `build_windows.py`.

Example row after a PASS:

```csv
id,date,type,seed,n_waypoints,duration_s,max_track_err_m,split,quality
1,2026-08-03,randwp,1000,5,142.3,1.8,train,pass
```

Suggested split mix across trials: ~70% train / 15% val / 15% test.

### 4. Build windows (full dataset)

```bash
python3 preprocess/build_windows.py
```

Writes:

```
data/lstm_ready/X_train.npy   # (N, 40, 18)
data/lstm_ready/y_train.npy   # (N, 80, 3)
data/lstm_ready/X_val.npy
data/lstm_ready/y_val.npy
data/lstm_ready/X_test.npy
data/lstm_ready/y_test.npy
```

Re-running is safe: it rebuilds everything from scratch from all `pass` trials.

### 5. Normalize features

```bash
python3 preprocess/normalize.py
```

- Fits `StandardScaler` on **train only**  
- Overwrites all `X_*.npy` with normalized values  
- Saves `data/lstm_ready/scaler.pkl` (required at inference)  
- Does **not** scale `y` (residuals stay in metres)

Then train:

```bash
python3 model/train.py --epochs 150 --batch 256
```

---

## Core ideas (logic you need to know)

### Logging stack — what each system contributes

Three systems run concurrently during data collection. Only ROS2 feeds the parser.

- **ROS2 / uXRCE-DDS** — the sole source of all 18 LSTM features. `parse_log.py` only matches lines prefixed `ros2 ...`. Topics: `vehicle_local_position`, `vehicle_local_position_setpoint`, `vehicle_attitude`, `vehicle_thrust_setpoint`, `vehicle_torque_setpoint`, `actuator_servos`, `control_allocator_status`.
- **MAVSDK** — flies the mission (arm, OFFBOARD setpoints, waypoint convergence). Writes `mavsdk_pos_vel` / `mavsdk_att` / `mavsdk_yaw_rate` lines as diagnostic backup. No patterns for these exist in `parse_log.py`; they are ignored.
- **pymavlink** — sets MAVLink stream rates, logs raw MAVLink messages, downloads the PX4 parameter snapshot. All written as `mavlink_...` lines; also ignored by the parser.

A log with `event ros2_disabled` near the top has **zero parseable sensor data** — `build_20hz_grid` will raise `ValueError` immediately. Check for `event ros2_started` before running any preprocess step.

### Multi-rate → 20 Hz

Raw logs interleave topics at different rates (`att` ~200 Hz, `loc_pos` ~100 Hz, …).  
`parse_log.py` parses per topic, then **linearly interpolates** onto a shared 0.05 s grid.  
Short gaps (≤ 3 samples) are forward-filled; larger gaps stay NaN.

Phase labels come from `event` lines (`offboard_started` / `offboard_stopped` → `dynamic` / `hover_down`).  
USB/MAVSDK-only logs may lack ROS2 columns; then parse still runs but many feature columns can be NaN and fail later quality checks unless those fields were logged another way.

### Keep only “dynamic” cruise

A trial has arm / climb / cruise / land. Training uses:

1. Rows with `phase == "dynamic"`  
2. Drop first **12 s** and last **8 s** of that phase (settle / approach)  
3. Require ≥ **30 s** left after trim  
4. Tracking RMS (pos vs setpoint) &lt; **3 m**  
5. No long NaN gaps in feature columns  

### Windows and targets

At 20 Hz:

| Symbol | Length | Meaning |
|--------|--------|---------|
| `IN_LEN` | 40 (2 s) | Encoder input history |
| `OUT_LEN` | 80 (4 s) | Prediction horizon |
| Stride | 1 sample | Dense overlapping windows |

**Input `X`:** 18 features per timestep  
`x,y,z, vx,vy,vz, roll,pitch,sin_yaw,cos_yaw, x_sp,y_sp,z_sp, thrust_x,thrust_z, torque_z, servo_tilt, thr_ok`

**Target `y`:** position **residuals** relative to the last known position in the input window:

```
y[t] = position_future[t] − position_at_end_of_X
```

So `y` is in metres (typically within a few metres over 4 s). No inverse transform needed at inference.

Windows never cross trial boundaries. After extraction they are pooled by split; the model does not see trial IDs.

### Normalization rules

- Scale **X** only, fit on **train** only  
- Never refit on val/test  
- Keep `scaler.pkl` with the model checkpoint for deployment  

---

## Smoke test (dummy log in repo)

A short synthetic log is included for pipeline checks:

```bash
python3 preprocess/parse_log.py data/raw/trial_000_randwp_seed0.txt
python3 preprocess/trim_and_derive.py data/raw/trial_000_randwp_seed0.csv
```

`trial_000` is sized to pass trim gates for a smoke test. For a real dataset you still need several longer flights registered in `trial_log.csv` before `build_windows.py` is useful.

---

## Common failures

| Symptom | Likely cause |
|---------|----------------|
| `parse_log` CSV full of NaN / empty features | Log missing ROS2 topics (e.g. USB `--no-ros2` run) — LSTM feature set expects those columns |
| `trim_and_derive` FAIL: too short | Flight &lt; ~50 s dynamic, or missing `offboard_started`/`stopped` so phase never becomes `dynamic` |
| `trim_and_derive` FAIL: tracking RMS | Position far from setpoints (bad EKF / setpoint logging) |
| `build_windows` ERROR: trial_log not found | Create/fill `metadata/trial_log.csv` |
| `build_windows` produces empty arrays | No rows with `quality=pass`, or processed CSV missing |
| Train loss weird after re-collect | Forgot to re-run steps 3–4 after adding trials; or ran `normalize` twice on already-scaled X |

---

## Detailed docs

| Topic | Doc |
|-------|-----|
| Align / interpolate / phase | [Readme_files/Readme_parse_log.md](Readme_files/Readme_parse_log.md) |
| Trim, sin/cos yaw, quality gates | [Readme_files/Readme_trim_and_derive.md](Readme_files/Readme_trim_and_derive.md) |
| Window geometry, residuals, splits | [Readme_files/Readme_build_windows.md](Readme_files/Readme_build_windows.md) |
| StandardScaler / `scaler.pkl` | [Readme_files/Readme_normalize.md](Readme_files/Readme_normalize.md) |
| Trial registry | [../metadata/README.md](../metadata/README.md) |
| How logs are collected | [../collect/Readme_files/README.md](../collect/Readme_files/README.md) |

---

## Design constraints (do not violate casually)

1. **Order is fixed** — parse → trim → register → windows → normalize → train.  
2. **No leakage** — scaler fit on train only; windows stay inside one trial.  
3. **`y` stays in metres** — do not standardize targets.  
4. **`trial_log.csv` is the source of truth** for inclusion and split assignment.  
5. Re-run **build_windows + normalize** after every new batch of accepted trials.
