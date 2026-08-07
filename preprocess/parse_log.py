"""
parse_log.py — Convert raw .txt logger output to an aligned 20 Hz CSV.

Input:  data/raw/trial_NNN_TYPE_seedSEED.txt   (key=value lines, many topics)
Output: data/raw/trial_NNN_TYPE_seedSEED.csv   (uniform 20 Hz, all topics aligned)

Why this step is needed
-----------------------
The logger writes heterogeneous lines at each topic's native rate:
  att fires at ~200 Hz,  loc_pos at ~100 Hz,  servos at ~50 Hz
None are aligned to the same timestamp.  This script:
  1. Parses each line by topic using regex
  2. Builds one DataFrame per topic with wall-clock timestamps
  3. Interpolates all topics onto a common 20 Hz grid (0.05 s steps)
  4. Forward-fills gaps of up to 3 samples; marks larger gaps as NaN
  5. Writes the merged DataFrame as CSV

Usage
-----
  python preprocess/parse_log.py data/raw/trial_001_randwp_seed0.txt
  python preprocess/parse_log.py data/raw/  # batch: all .txt in folder
"""

import re
import sys
import os
import numpy as np
import pandas as pd
from pathlib import Path

# ---------------------------------------------------------------------------
# Regex patterns — one entry per logged topic
# Format: topic_name → (column_names_list, compiled_regex)
# Each regex captures exactly the values listed in column_names, in order.
# ---------------------------------------------------------------------------

_PATTERNS = {
    # ROS2 topics ─────────────────────────────────────────────────────────
    "loc_pos": (
        ["x", "y", "z", "vx", "vy", "vz"],
        re.compile(
            r"ros2 loc_pos ts=\S+ "
            r"x=(\S+) y=(\S+) z=(\S+) "
            r"vx=(\S+) vy=(\S+) vz=(\S+)"
        ),
    ),
    "loc_pos_sp": (
        ["x_sp", "y_sp", "z_sp"],
        re.compile(
            r"ros2 loc_pos_sp ts=\S+ "
            r"x=(\S+) y=(\S+) z=(\S+)"
        ),
    ),
    "att": (
        ["roll", "pitch", "yaw"],
        re.compile(
            r"ros2 att ts=\S+ "
            r"roll=(\S+) pitch=(\S+) yaw=(\S+)"
        ),
    ),
    "thrust_sp": (
        ["thrust_x", "thrust_y", "thrust_z"],
        re.compile(
            r"ros2 thrust_sp ts=\S+ "
            r"x=(\S+) y=(\S+) z=(\S+)"
        ),
    ),
    "torque_sp": (
        ["torque_x", "torque_y", "torque_z"],
        re.compile(
            r"ros2 torque_sp ts=\S+ "
            r"x=(\S+) y=(\S+) z=(\S+)"
        ),
    ),
    "servos": (
        ["servo_tilt"],
        re.compile(r"ros2 servos ts=\S+ s0=(\S+)"),
    ),
    "ca_status": (
        ["thr_ok"],
        re.compile(r"ros2 ca_status ts=\S+ tau_ok=\S+ thr_ok=(\S+)"),
    ),
    # Event lines — used for phase tagging only, not LSTM features
    "event": (
        ["event_name", "event_detail"],
        re.compile(r"event (\S+)(?: (.*))?$"),
    ),
}

_TIMESTAMP_RE = re.compile(r"^(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d+)")

# ---------------------------------------------------------------------------
# Parsing
# ---------------------------------------------------------------------------

def parse_txt(path: Path) -> dict[str, pd.DataFrame]:
    """
    Parse a raw .txt log into a dict of per-topic DataFrames.
    Each DataFrame has a 'time_s' column (float seconds since first timestamp).
    """
    topic_rows: dict[str, list] = {k: [] for k in _PATTERNS}
    t0 = None

    with open(path) as f:
        for line in f:
            line = line.rstrip()
            if not line or line.startswith("#"):
                continue

            m_ts = _TIMESTAMP_RE.match(line)
            if not m_ts:
                continue
            ts_str = m_ts.group(1)
            t = pd.Timestamp(ts_str).timestamp()
            if t0 is None:
                t0 = t
            t_rel = t - t0

            for topic, (cols, pat) in _PATTERNS.items():
                m = pat.search(line)
                if m:
                    row = {"time_s": t_rel}
                    for col, val in zip(cols, m.groups()):
                        if topic == "event":
                            # Keep event names/details as strings for phase tagging
                            row[col] = val if val is not None else ""
                        else:
                            try:
                                row[col] = float(val) if val is not None else float("nan")
                            except (TypeError, ValueError):
                                row[col] = float("nan")
                    topic_rows[topic].append(row)
                    break

    return {
        topic: pd.DataFrame(rows).set_index("time_s")
        for topic, rows in topic_rows.items()
        if rows
    }


def build_20hz_grid(topic_dfs: dict[str, pd.DataFrame],
                    max_gap_samples: int = 3) -> pd.DataFrame:
    """
    Resample all topics onto a uniform 20 Hz grid by linear interpolation.

    max_gap_samples: consecutive NaN samples before a column is flagged.
    After merging, any remaining NaN means a topic was silent for > 150 ms —
    those rows are dropped (caller should assert 0 NaN for a clean trial).
    """
    if not topic_dfs:
        raise ValueError("No topic data found in log file")

    # Build time grid from sensor topics only (events are phase markers, not samples)
    sensor_dfs = {k: v for k, v in topic_dfs.items() if k != "event"}
    if not sensor_dfs:
        raise ValueError("No sensor topic data found in log file")

    t_start = min(df.index.min() for df in sensor_dfs.values())
    t_end   = max(df.index.max() for df in sensor_dfs.values())
    grid    = np.arange(t_start, t_end, 0.05)   # 20 Hz

    merged = pd.DataFrame(index=grid)
    merged.index.name = "time_s"

    for topic, df in sensor_dfs.items():
        # Reindex onto grid with interpolation
        combined = df.reindex(df.index.union(grid)).sort_index()
        interpolated = combined.interpolate(method="index").reindex(grid)
        merged = merged.join(interpolated, how="left")

    # Forward-fill remaining NaN (topic arrived slightly after grid start)
    merged = merged.ffill(limit=max_gap_samples)

    return merged.reset_index()


def add_phase_column(merged: pd.DataFrame,
                     events: pd.DataFrame) -> pd.DataFrame:
    """
    Add a 'phase' column based on event markers:
      hover_up   — from start until offboard_started
      dynamic    — from offboard_started until offboard_stopped
      hover_down — from offboard_stopped until end
    """
    merged = merged.copy()
    merged["phase"] = "hover_up"

    if events.empty:
        return merged

    ev = events.reset_index()
    ev_dict = dict(zip(ev["event_name"], ev.index))   # name → time_s

    t_dyn_start = ev.loc[ev["event_name"] == "offboard_started", "time_s"]
    t_dyn_end   = ev.loc[ev["event_name"] == "offboard_stopped", "time_s"]

    if not t_dyn_start.empty:
        merged.loc[merged["time_s"] >= t_dyn_start.iloc[0], "phase"] = "dynamic"
    if not t_dyn_end.empty:
        merged.loc[merged["time_s"] >= t_dyn_end.iloc[0],   "phase"] = "hover_down"

    return merged


def process_file(txt_path: Path) -> Path:
    """Parse one .txt log → write aligned .csv in the same directory."""
    print(f"Parsing {txt_path.name} ...")
    topic_dfs = parse_txt(txt_path)

    merged = build_20hz_grid(topic_dfs)

    # Phase tags
    if "event" in topic_dfs:
        merged = add_phase_column(merged, topic_dfs["event"])
    else:
        merged["phase"] = "unknown"

    # Compute sin/cos yaw if raw yaw is present
    if "yaw" in merged.columns:
        merged["sin_yaw"] = np.sin(merged["yaw"])
        merged["cos_yaw"] = np.cos(merged["yaw"])

    out_path = txt_path.with_suffix(".csv")
    merged.to_csv(out_path, index=False)
    n_nan = merged.isnull().sum().sum()
    print(f"  → {out_path.name}  rows={len(merged)}  NaN={n_nan}")
    return out_path


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    DEBUG = False
    if not DEBUG:
        if len(sys.argv) < 2:
            print("Usage: python parse_log.py <file.txt | directory/>")
            sys.exit(1)
        target = Path(sys.argv[1]).expanduser()
    else:
        # Hard-coded path for IDE debugging (cwd may not be the repo root).
        # expanduser() required — Path("~") is literal otherwise.
        target = Path("~/airship_lstm/data/raw/trial_000_randwp_seed0.txt").expanduser()
        print(f"Target: {target}")
    if target.is_dir():
        files = sorted(target.glob("**/*.txt"))
    else:
        files = [target]

    for f in files:
        try:
            process_file(f)
        except Exception as exc:
            print(f"  ERROR processing {f.name}: {exc}")
