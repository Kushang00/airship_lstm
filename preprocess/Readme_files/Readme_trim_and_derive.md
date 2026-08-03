# trim_and_derive.py

Removes hover bookends from flight data, computes `sin_yaw` / `cos_yaw`, and applies quality checks. Outputs only the clean, dynamic-phase rows used for LSTM training.

---

## Why trimming is needed

A typical trial timeline looks like this:

```
|── pre_flight ──|─────────────── dynamic ───────────────|── post_flight ──|
                 |← 12 s transient →|  usable window  |← 8 s →|
                 trim start                             trim end
```

- **`pre_flight`**: vehicle is arming, climbing to initial altitude — not representative of cruise dynamics.
- **`post_flight`**: vehicle is landing or decelerating — adds distribution mismatch at training time.
- **Bookend transients** (first 12 s, last 8 s of dynamic phase): even within the dynamic phase, the vehicle is still settling after takeoff or preparing for landing.

Only the middle section is used for LSTM windows.

---

## Pipeline

```mermaid
flowchart TD
    A["data/raw/trial_NNN_TYPE_seedSEED.csv\n(output of parse_log.py, 20 Hz, all phases)"] --> B

    B["Step 1: Keep rows where\nphase == 'dynamic'"] --> C

    C["Step 2: Re-zero timestamps\nwithin dynamic phase\nt_rel = t - t[0]"] --> D

    D["Step 3: Trim bookends\nDrop first 12 s\nDrop last 8 s"] --> E

    E{"Min duration\n≥ 30 s?"} -->|No| FAIL["FAIL\nToo short after trimming"]
    E -->|Yes| F

    F["Step 4: Compute sin_yaw / cos_yaw\nfrom raw yaw if not already present"] --> G

    G["Step 5: NaN gap check\nReject if any feature has\na gap > 0.5 s (10 samples)"] -->|Gap too large| FAIL2["FAIL\nNaN gap in column X"]
    G -->|OK| H

    H["Step 6: Tracking error check\nRMS of (pos − setpoint)\nmust be < 3 m"] -->|Error too large| FAIL3["FAIL\nRMS tracking error > 3 m"]
    H -->|OK| I

    I["PASS\nWrite to data/processed/\ntrial_NNN_TYPE_seedSEED.csv"]
```

---

## Quality thresholds

| Check | Threshold | Rationale |
|---|---|---|
| Minimum usable duration | 30 s | At stride=1, 20 Hz → ~620 windows; below this training signal is negligible |
| NaN gap tolerance | 0.5 s (10 samples) | Larger gaps indicate sensor dropout; LSTM cannot interpolate across them |
| Max RMS tracking error | 3 m | Missions that diverge badly add noise; airship should track within 3 m |

---

## Why sin/cos yaw — not raw yaw

Yaw is a circular quantity. Raw yaw has a discontinuity at the ±π wrap:

```
Heading slowly west, crossing 180°:

Raw yaw:    3.10  3.12  3.14  −3.14  −3.12  ...
                              ↑
                  6.28 rad jump — actual change was 0.04 rad

sin(yaw):   0.04  0.02  0.00  −0.00  −0.02  ...  ← smooth, bounded [−1, +1]
cos(yaw):  −1.00 −1.00 −1.00  −1.00  −1.00  ...  ← smooth, bounded [−1, +1]
```

The LSTM computes gradients over the sequence. A 6.28 jump looks like an extreme event and corrupts weight updates. `sin_yaw` + `cos_yaw` together encode any heading uniquely with no discontinuity anywhere. Recover the original yaw with `atan2(sin_yaw, cos_yaw)` when needed.

---

## Feature columns in output CSV

```python
FEATURE_COLS = [
    "x", "y", "z",             # NED position (m)
    "vx", "vy", "vz",          # NED velocity (m/s)
    "roll", "pitch",            # Euler angles (rad)
    "sin_yaw", "cos_yaw",       # circular yaw encoding
    "x_sp", "y_sp", "z_sp",    # commanded setpoint (m)
    "thrust_x", "thrust_z",    # body-frame force demands
    "torque_z",                 # yaw torque demand
    "servo_tilt",               # normalized tilt −1 to +1
    "thr_ok",                   # actuator saturation flag
]  # 18 features total
```

`thrust_y`, `torque_x`, `torque_y` are dropped — they carry negligible signal for this vehicle configuration.

---

## Output

Clean CSV with only the usable dynamic-phase rows, uniform 20 Hz, 18 feature columns + `time_s`.

```
data/processed/trial_001_randwp_seed0.csv
data/processed/trial_002_circle_seed42.csv
...
```

Trials that fail any check print `FAIL: <reason>` and produce no output file. Register passing trials in `metadata/trial_log.csv` with `quality = pass`.

---

## Usage

```bash
# Single file
python preprocess/trim_and_derive.py data/raw/trial_001_randwp_seed0.csv

# Batch — all .csv files in a folder
python preprocess/trim_and_derive.py data/raw/
```

---

## What comes next

parse_log.py → **trim_and_derive.py** → **[build_windows.py](Readme_build_windows.md)** → normalize.py
