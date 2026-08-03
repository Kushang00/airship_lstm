# airship_lstm

LSTM trajectory prediction for the Arch 13 airship SITL.

Predicts the next **4 seconds** of airship position (Δx, Δy, Δz) from a **2-second** history window.

## Quick start

```bash
# 1. Source ROS2 + PX4 environment
source /opt/ros/humble/setup.bash
source ~/PX4-Autopilot/PX4-Autopilot-itvt/install/setup.bash

# 2. Create the logger (copy + modify)
cp ~/PX4-Autopilot/PX4-Autopilot-itvt/src/modules/control_allocator/logs/"basic_waypoints copy.py" \
   collect/airship_logger.py
# Then apply LSTM-specific modifications listed in collect/airship_logger.py

# 3. Fly a trial
python collect/airship_logger.py --trial-id 1 --mission-type randwp --n-waypoints 5

# 4. Pre-process
python preprocess/parse_log.py data/raw/trial_001_randwp_seed1000.txt
python preprocess/trim_and_derive.py data/raw/trial_001_randwp_seed1000.csv
# Register trial in metadata/trial_log.csv

# 5. Build dataset (run after every new batch of trials)
python preprocess/build_windows.py
python preprocess/normalize.py

# 6. Train
python model/train.py --epochs 150 --batch 256

# 7. Evaluate
python model/evaluate.py --split test --plot
```

## Repository structure

```
collect/
  mission_generator.py   pure-math waypoint generation (no PX4 imports)
  airship_logger.py      data collection logger (copy of basic_waypoints_copy.py)

preprocess/
  parse_log.py           .txt log → aligned 20 Hz CSV
  trim_and_derive.py     trim bookends, quality check → processed CSV
  build_windows.py       sliding windows → X/y .npy arrays
  normalize.py           StandardScaler fit on train, apply to all splits
  README.md              first-time overview of the preprocess pipeline
  Readme_files/          per-script detailed docs

model/
  dataset.py             PyTorch Dataset + DataLoader factory
  lstm_model.py          encoder-decoder LSTM architecture
  train.py               training loop with early stopping
  evaluate.py            ADE/FDE metrics + trajectory plots

data/
  raw/                   logger output (.txt) + parse_log output (.csv)
  processed/             trimmed, clean CSVs
  lstm_ready/            X_*.npy, y_*.npy, scaler.pkl

metadata/
  trial_log.csv          one row per trial: id, type, seed, split, quality
  dataset_stats.json     current dataset version summary

results/
  checkpoints/           best_model.pt
  plots/                 trajectory comparison plots
```

## Full guide

See `~/PX4-Autopilot/PX4-Autopilot-itvt/src/Airship_SITL_train.md` for complete documentation.
