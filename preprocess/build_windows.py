"""
build_windows.py — Sliding-window extraction from processed trial CSVs.

Input:  data/processed/*.csv  (trimmed, uniform 20 Hz, sin/cos yaw)
        metadata/trial_log.csv (split assignments)
Output: data/lstm_ready/X_train.npy  (N_train, IN_LEN, N_FEATURES)
        data/lstm_ready/y_train.npy  (N_train, OUT_LEN, 3)
        data/lstm_ready/X_val.npy
        data/lstm_ready/y_val.npy
        data/lstm_ready/X_test.npy
        data/lstm_ready/y_test.npy

This script ALWAYS processes the full dataset (not just new trials).
Re-running it is safe and correct — it rebuilds everything from scratch in ~30 s.

Window geometry
---------------
  IN_LEN  = 40  timesteps = 2 s at 20 Hz  → LSTM encoder input
  OUT_LEN = 80  timesteps = 4 s at 20 Hz  → prediction horizon
  stride  = 1   (maximum overlap; ~1680 windows per 90 s trial)

Boundary rule
-------------
  Windows are extracted within each trial only — never across trial boundaries.
  After extraction, windows from all trials are concatenated into one pool
  per split.  The LSTM never sees which trial a window came from.

Output targets
--------------
  y[i] = position RESIDUALS relative to the last known position in X[i]:
    y[i, t, :] = [Δx, Δy, Δz] = position[t_future] - position[t_present]
  Range: ≤ ±4 m at 4 s horizon (ASP_XY_VEL_MAX = 1.0 m/s × 4 s)
  No inverse transform needed at inference — y is already in metres.

Usage
-----
  python preprocess/build_windows.py
"""

import datetime
import json
import sys
import numpy as np
import pandas as pd
from pathlib import Path

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

IN_LEN  = 40    # 2 s of history
OUT_LEN = 80    # 4 s of prediction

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
N_FEATURES = len(FEATURE_COLS)   # 18

PROCESSED_DIR    = Path("data/processed")
OUTPUT_DIR       = Path("data/lstm_ready")
TRIAL_LOG_PATH   = Path("metadata/trial_log.csv")
STATS_PATH       = Path("metadata/dataset_stats.json")

# ---------------------------------------------------------------------------
# Window extraction
# ---------------------------------------------------------------------------

def extract_windows(df: pd.DataFrame) -> tuple[np.ndarray, np.ndarray]:
    """
    Extract all valid sliding windows from a single trial DataFrame.

    Returns
    -------
    X : (N_windows, IN_LEN,  N_FEATURES)  — normalised later by normalize.py
    y : (N_windows, OUT_LEN, 3)           — Δx, Δy, Δz residuals in metres
    """
    states  = df[FEATURE_COLS].values.astype(np.float32)   # (T, 18)
    pos_abs = df[["x", "y", "z"]].values.astype(np.float32)# (T,  3)

    T = len(states)
    total_len = IN_LEN + OUT_LEN
    if T < total_len:
        return np.empty((0, IN_LEN, N_FEATURES), dtype=np.float32), \
               np.empty((0, OUT_LEN, 3),         dtype=np.float32)

    n_windows = T - total_len + 1
    X = np.lib.stride_tricks.sliding_window_view(
        states, (IN_LEN, N_FEATURES)
    ).reshape(n_windows, IN_LEN, N_FEATURES)

    # Residuals: future absolute positions minus the last known absolute position
    last_pos = pos_abs[IN_LEN - 1 : T - OUT_LEN]       # (n_windows, 3)
    fut_pos  = np.stack([
        pos_abs[i + IN_LEN : i + IN_LEN + OUT_LEN]
        for i in range(n_windows)
    ])                                                    # (n_windows, OUT_LEN, 3)
    y = fut_pos - last_pos[:, np.newaxis, :]             # (n_windows, OUT_LEN, 3)

    return X.copy(), y.astype(np.float32)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> None:
    if not TRIAL_LOG_PATH.exists():
        print(f"ERROR: {TRIAL_LOG_PATH} not found.  "
              f"Run collect trials and register them first.")
        sys.exit(1)

    trial_log = pd.read_csv(TRIAL_LOG_PATH)
    passing   = trial_log[trial_log["quality"] == "pass"]

    buckets: dict[str, tuple[list, list]] = {
        "train": ([], []),
        "val":   ([], []),
        "test":  ([], []),
    }

    total_windows = 0
    for _, row in passing.iterrows():
        fname = f"trial_{int(row['id']):03d}_{row['type']}_seed{row['seed']}.csv"
        fpath = PROCESSED_DIR / fname
        if not fpath.exists():
            print(f"  SKIP (file not found): {fname}")
            continue

        df = pd.read_csv(fpath)
        # Drop rows with any NaN in feature columns
        df = df.dropna(subset=FEATURE_COLS).reset_index(drop=True)

        X, y = extract_windows(df)
        if len(X) == 0:
            print(f"  SKIP (too short): {fname}")
            continue

        split = str(row["split"]).strip()
        if split not in buckets:
            print(f"  SKIP (unknown split '{split}'): {fname}")
            continue

        buckets[split][0].append(X)
        buckets[split][1].append(y)
        total_windows += len(X)
        print(f"  {split:5s}  {fname}  windows={len(X)}")

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for split, (X_list, y_list) in buckets.items():
        if not X_list:
            print(f"  WARNING: no data for split '{split}'")
            continue
        X_arr = np.concatenate(X_list, axis=0)
        y_arr = np.concatenate(y_list, axis=0)
        np.save(OUTPUT_DIR / f"X_{split}.npy", X_arr)
        np.save(OUTPUT_DIR / f"y_{split}.npy", y_arr)
        print(f"Saved {split}: X={X_arr.shape}  y={y_arr.shape}")

    print(f"\nTotal windows across all splits: {total_windows}")
    print("Run normalize.py next.")

    # Update dataset_stats.json so metadata reflects the current build
    n_sequences = {
        split: int(len(X_list[0]) if len(X_list) == 1 else
                   sum(len(x) for x in X_list))
        for split, (X_list, _) in buckets.items()
        if X_list
    }
    # Recount from saved files (handles the concatenation case correctly)
    n_sequences_saved = {}
    for split in ("train", "val", "test"):
        p = OUTPUT_DIR / f"X_{split}.npy"
        if p.exists():
            n_sequences_saved[split] = int(np.load(p, mmap_mode="r").shape[0])

    stats = {
        "version":                  "v0.1",
        "generated":                datetime.datetime.utcnow().isoformat(timespec="seconds") + "Z",
        "n_trials_total":           int(len(trial_log)),
        "n_trials_pass":            int(len(passing)),
        "n_sequences":              n_sequences_saved,
        "feature_dim":              N_FEATURES,
        "input_len":                IN_LEN,
        "output_len":               OUT_LEN,
        "scaler_fit_on_n_sequences": n_sequences_saved.get("train", 0),
        "notes":                    "",
    }
    with open(STATS_PATH, "w") as f:
        json.dump(stats, f, indent=2)
    print(f"Updated {STATS_PATH}")


if __name__ == "__main__":
    main()
