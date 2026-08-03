# build_windows.py

Extracts sliding windows from all processed trial CSVs and assembles the final train / val / test `.npy` arrays consumed by the LSTM.

---

## Window geometry

```
One trial timeline (20 Hz, dynamic phase only):

 t=0      t=2s     t=6s
  ├── IN ──┤─── OUT ────┤
  │ 40 ts  │  80 ts     │   window 0
     ├── IN ──┤─── OUT ────┤
     │ 40 ts  │  80 ts     │   window 1  (stride = 1 sample = 0.05 s)
        ├── IN ──┤─── OUT ────┤
        ...
```

| Parameter | Value | Duration |
|---|---|---|
| `IN_LEN` | 40 timesteps | 2 s of history fed to LSTM encoder |
| `OUT_LEN` | 80 timesteps | 4 s prediction horizon |
| Stride | 1 sample | Maximum overlap — ~620 windows per 30 s trial |
| Minimum trial length | 120 timesteps | IN_LEN + OUT_LEN |

A 90-second trial yields approximately **1,680 windows**.

---

## Pipeline

```mermaid
flowchart TD
    A["metadata/trial_log.csv\n(quality == 'pass' rows only)"] --> B

    B["For each passing trial:\nload data/processed/trial_NNN.csv"] --> C

    C["Drop rows with any NaN\nin the 18 feature columns"] --> D

    D["extract_windows(df)\nsliding_window_view → X\nresidual positions → y"] --> E

    E{"Split label\nin trial_log?"} -->|train| F1["buckets['train']"]
    E -->|val| F2["buckets['val']"]
    E -->|test| F3["buckets['test']"]

    F1 & F2 & F3 --> G["np.concatenate across all trials\nper split"]

    G --> H["Save to data/lstm_ready/\nX_train.npy  y_train.npy\nX_val.npy    y_val.npy\nX_test.npy   y_test.npy"]
```

---

## Output array shapes

| File | Shape | Dtype | Description |
|---|---|---|---|
| `X_train.npy` | `(N_train, 40, 18)` | float32 | Input windows, raw (not yet normalized) |
| `y_train.npy` | `(N_train, 80, 3)` | float32 | Target Δx, Δy, Δz in metres |
| `X_val.npy` | `(N_val, 40, 18)` | float32 | |
| `y_val.npy` | `(N_val, 80, 3)` | float32 | |
| `X_test.npy` | `(N_test, 40, 18)` | float32 | |
| `y_test.npy` | `(N_test, 80, 3)` | float32 | |

---

## Target encoding — position residuals

The LSTM predicts **relative displacement**, not absolute position:

```
y[i, t, :] = position[t_present + t + 1] − position[t_present]
           = [Δx, Δy, Δz]  in metres
```

```
Example window:

 X[i]                              y[i]
 ┌──────────────────┐              ┌──────────────────┐
 │ t=0 … t=39       │ last pos →  │ Δ at t=40        │
 │ 40 × 18 features │ anchor      │ Δ at t=41        │
 └──────────────────┘             │ ...              │
                                  │ Δ at t=119       │
                                  │ 80 × 3 residuals │
                                  └──────────────────┘
```

**Physical bound:** at `ASP_XY_VEL_MAX = 1.0 m/s`, the maximum displacement in 4 s is:

$$|Δx|, |Δy| \leq 1.0 \text{ m/s} \times 4 \text{ s} = 4 \text{ m}$$

The y arrays are in raw metres — no inverse transform is needed at inference.

---

## Boundary rule

Windows are extracted **within each trial separately**. They are never allowed to span across two trials. After all trials are processed, the window pools are concatenated. The LSTM has no information about which trial a window came from.

```
Trial A windows:  [────────────] [────────────] ...
Trial B windows:                                  [────────────] ...

Concatenated:     [────────────] [────────────] ... [────────────] ...
                  ↑ shuffled before training ↑
```

---

## Re-run behaviour

`build_windows.py` always rebuilds the full dataset from scratch. It does not do incremental updates. Re-running after adding new trials is safe and correct and takes ~30 s for a typical dataset.

---

## Feature columns (18 total)

```python
FEATURE_COLS = [
    "x", "y", "z",
    "vx", "vy", "vz",
    "roll", "pitch", "sin_yaw", "cos_yaw",
    "x_sp", "y_sp", "z_sp",
    "thrust_x", "thrust_z",
    "torque_z",
    "servo_tilt",
    "thr_ok",
]
```

---

## Inputs required

- `metadata/trial_log.csv` — must exist with columns `id`, `type`, `seed`, `split`, `quality`
- `data/processed/trial_NNN_TYPE_seedSEED.csv` — one file per passing trial

---

## Usage

```bash
python preprocess/build_windows.py
```

Run from the `airship_lstm/` root directory.

---

## What comes next

parse_log.py → trim_and_derive.py → **build_windows.py** → **[normalize.py](Readme_normalize.md)**
