"""
trim_and_derive.py — Trim hover bookends, compute sin/cos yaw, quality-check.

Input:  data/raw/trial_NNN_TYPE_seedSEED.csv      (output of parse_log.py)
Output: data/processed/trial_NNN_TYPE_seedSEED.csv (dynamic phase only, clean)

Steps
-----
1. Load raw CSV
2. Keep only rows where phase == "dynamic"
3. Remove first 12 s and last 8 s of the dynamic section (takeoff/land transients)
4. Ensure sin_yaw / cos_yaw columns exist (computed from raw yaw if needed)
5. Quality checks:
     - Minimum duration: 30 s of dynamic data after trimming
     - No NaN gaps wider than 0.5 s (10 samples at 20 Hz)
     - Max tracking error < 3 m (position vs setpoint)
6. Write processed CSV; print PASS / FAIL with reason

Usage
-----
  python preprocess/trim_and_derive.py data/raw/trial_001_randwp_seed0.csv
  python preprocess/trim_and_derive.py data/raw/   # batch
"""

import sys
import numpy as np
import pandas as pd
from pathlib import Path

# ---------------------------------------------------------------------------
# Constants (matching Airship_SITL_train.md §6)
# ---------------------------------------------------------------------------

TRIM_START_S     = 12.0   # drop first N seconds of dynamic phase
TRIM_END_S       =  8.0   # drop last N seconds of dynamic phase
MIN_DURATION_S   = 30.0   # minimum usable dynamic duration after trimming
MAX_NAN_GAP_S    =  0.5   # max tolerated NaN gap (seconds)
MAX_TRACK_ERR_M  =  3.0   # max RMS tracking error (m) between pos and setpoint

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

# ---------------------------------------------------------------------------
# Core processing
# ---------------------------------------------------------------------------

def trim_and_check(raw_csv: Path, out_dir: Path) -> tuple[bool, str]:
    """
    Process one raw CSV.

    Returns (passed: bool, reason: str).
    Writes to out_dir if passed.
    """
    df = pd.read_csv(raw_csv)

    # ── 1. Keep dynamic phase only ────────────────────────────────────────
    dyn = df[df["phase"] == "dynamic"].copy()
    if dyn.empty:
        return False, "no dynamic phase rows"

    dyn = dyn.reset_index(drop=True)
    t = dyn["time_s"].values
    t_rel = t - t[0]   # re-zero within dynamic phase

    # ── 2. Trim bookends ──────────────────────────────────────────────────
    mask = (t_rel >= TRIM_START_S) & (t_rel <= t_rel[-1] - TRIM_END_S)
    dyn = dyn[mask].reset_index(drop=True)

    if len(dyn) == 0:
        return False, "no rows left after trimming bookends"

    duration_s = dyn["time_s"].iloc[-1] - dyn["time_s"].iloc[0]
    if duration_s < MIN_DURATION_S:
        return False, f"too short after trim: {duration_s:.1f} s < {MIN_DURATION_S} s"

    # ── 3. Ensure sin_yaw / cos_yaw ───────────────────────────────────────
    if "sin_yaw" not in dyn.columns or "cos_yaw" not in dyn.columns:
        if "yaw" not in dyn.columns:
            return False, "no yaw or sin_yaw/cos_yaw column"
        dyn["sin_yaw"] = np.sin(dyn["yaw"])
        dyn["cos_yaw"] = np.cos(dyn["yaw"])

    # ── 4. NaN gap check ─────────────────────────────────────────────────
    max_gap_samples = int(MAX_NAN_GAP_S / 0.05)   # 10 at 20 Hz
    for col in FEATURE_COLS:
        if col not in dyn.columns:
            continue
        nan_run = (dyn[col].isnull().astype(int)
                   .groupby(dyn[col].notna().cumsum()).cumsum())
        if nan_run.max() > max_gap_samples:
            return False, f"NaN gap > {MAX_NAN_GAP_S} s in column '{col}'"

    # ── 5. Tracking error check ───────────────────────────────────────────
    if all(c in dyn.columns for c in ["x", "y", "z", "x_sp", "y_sp", "z_sp"]):
        err = np.sqrt(
            (dyn["x"] - dyn["x_sp"]) ** 2 +
            (dyn["y"] - dyn["y_sp"]) ** 2 +
            (dyn["z"] - dyn["z_sp"]) ** 2
        )
        rms_err = float(np.sqrt((err ** 2).mean()))
        if rms_err > MAX_TRACK_ERR_M:
            return False, f"tracking RMS error {rms_err:.2f} m > {MAX_TRACK_ERR_M} m"
    else:
        rms_err = float("nan")

    # ── 6. Write processed CSV ────────────────────────────────────────────
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / raw_csv.name
    dyn.to_csv(out_path, index=False)

    return True, f"OK  rows={len(dyn)}  dur={duration_s:.1f}s  rms_err={rms_err:.2f}m"


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python trim_and_derive.py <file.csv | directory/>")
        sys.exit(1)

    target  = Path(sys.argv[1])
    out_dir = Path("data/processed")

    if target.is_dir():
        files = sorted(target.glob("**/*.csv"))
    else:
        files = [target]

    passed = failed = 0
    for f in files:
        ok, reason = trim_and_check(f, out_dir)
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {f.name}  {reason}")
        if ok:
            passed += 1
        else:
            failed += 1

    print(f"\nTotal: {passed} passed, {failed} failed")
