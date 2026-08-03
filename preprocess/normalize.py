"""
normalize.py — Fit StandardScaler on X_train; transform all splits.

Input:  data/lstm_ready/X_train.npy   (raw, from build_windows.py)
        data/lstm_ready/X_val.npy
        data/lstm_ready/X_test.npy
Output: data/lstm_ready/X_train.npy   (overwritten with normalized values)
        data/lstm_ready/X_val.npy
        data/lstm_ready/X_test.npy
        data/lstm_ready/scaler.pkl    (StandardScaler — required for inference)

Rules
-----
  - Fit ONLY on X_train.  Never fit on val or test.
  - y files (residuals in metres) are NOT scaled — predict raw metres directly.
  - scaler.pkl is a deployment artifact alongside model weights.
    Load it at inference with pickle.load(); call .transform(), never .fit().

Usage
-----
  python preprocess/normalize.py
"""

import datetime
import json
import pickle
import sys
import numpy as np
from pathlib import Path
from sklearn.preprocessing import StandardScaler

LSTM_READY  = Path("data/lstm_ready")
SCALER_PATH = LSTM_READY / "scaler.pkl"
STATS_PATH  = Path("metadata/dataset_stats.json")

FEATURE_NAMES = [
    "x", "y", "z",
    "vx", "vy", "vz",
    "roll", "pitch", "sin_yaw", "cos_yaw",
    "x_sp", "y_sp", "z_sp",
    "thrust_x", "thrust_z",
    "torque_z",
    "servo_tilt",
    "thr_ok",
]


def main() -> None:
    X_train = np.load(LSTM_READY / "X_train.npy")   # (N, 40, 18)
    N, T_in, F = X_train.shape
    print(f"X_train: {X_train.shape}  (N={N}, T={T_in}, F={F})")

    # Fit on training data only
    scaler = StandardScaler()
    scaler.fit(X_train.reshape(-1, F))   # (N*40, 18)

    print("\nPer-feature statistics (train):")
    print(f"  {'feature':12s}  {'mean':>8s}  {'std':>8s}")
    for name, mean, std in zip(FEATURE_NAMES, scaler.mean_, scaler.scale_):
        print(f"  {name:12s}  {mean:+8.3f}  {std:8.3f}")

    # Transform all splits
    for split in ("train", "val", "test"):
        path = LSTM_READY / f"X_{split}.npy"
        if not path.exists():
            print(f"  SKIP (not found): X_{split}.npy")
            continue
        X = np.load(path)
        X_norm = scaler.transform(X.reshape(-1, F)).reshape(X.shape)
        np.save(path, X_norm)
        print(f"Normalized X_{split}: {X_norm.shape}")

    # Save scaler — required for eval and live inference
    with open(SCALER_PATH, "wb") as f:
        pickle.dump(scaler, f)
    print(f"\nScaler saved: {SCALER_PATH}")
    print("y_*.npy files are NOT touched — residuals stay in raw metres.")

    # Update scaler_fit_on_n_sequences in dataset_stats.json
    if STATS_PATH.exists():
        with open(STATS_PATH) as f:
            stats = json.load(f)
        stats["scaler_fit_on_n_sequences"] = N
        stats["generated"] = datetime.datetime.utcnow().isoformat(timespec="seconds") + "Z"
        with open(STATS_PATH, "w") as f:
            json.dump(stats, f, indent=2)
        print(f"Updated scaler_fit_on_n_sequences={N} in {STATS_PATH}")


if __name__ == "__main__":
    main()
