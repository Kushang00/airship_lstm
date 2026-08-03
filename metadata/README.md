# metadata/

Central registry connecting raw flight trials to the LSTM dataset.

---

## Files

### `trial_log.csv` — filled in manually after each trial

One row per flight trial. `build_windows.py` reads this to decide which processed CSVs to include and which split to assign them to. **A trial not listed here is invisible to all downstream steps.**

| Column | Example | Description |
|---|---|---|
| `id` | `1` | Unique trial number — matches the `NNN` in filenames |
| `date` | `2024-08-01` | Date of the flight |
| `type` | `randwp` | Mission type: `randwp`, `line`, `circle`, `figure8`, `spiral`, `rectangle` |
| `seed` | `1000` | RNG seed used (= `trial_id × 1000`) |
| `n_waypoints` | `5` | Number of waypoints (randwp only; 0 for parametric) |
| `duration_s` | `142.3` | Usable dynamic-phase duration after trimming (from `trim_and_derive.py` output) |
| `max_track_err_m` | `1.8` | Peak tracking error in metres (from `trim_and_derive.py` output) |
| `split` | `train` | Dataset split: `train`, `val`, or `test` |
| `quality` | `pass` | `pass` if `trim_and_derive.py` passed all checks, otherwise `fail` |

**Workflow after each trial:**

```
1. python preprocess/parse_log.py data/raw/trial_NNN_TYPE_seedSEED.txt
2. python preprocess/trim_and_derive.py data/raw/trial_NNN_TYPE_seedSEED.csv
   → prints PASS/FAIL + duration_s + max_track_err_m
3. If PASS: add one row to trial_log.csv with quality=pass and chosen split
4. If FAIL: add row with quality=fail (optional, for record-keeping)
```

**Suggested split ratio:** 70% train / 15% val / 15% test, assigned across trial types and seeds — not sequentially.

---

### `dataset_stats.json` — written automatically by preprocessing scripts

A machine-maintained snapshot of the current dataset state. Updated by `build_windows.py` and `normalize.py` — do not edit by hand.

```json
{
  "version": "v0.1",
  "generated": "2024-08-01T14:22:10Z",
  "n_trials_total": 20,
  "n_trials_pass": 18,
  "n_sequences": {"train": 21840, "val": 4680, "test": 4860},
  "feature_dim": 18,
  "input_len": 40,
  "output_len": 80,
  "scaler_fit_on_n_sequences": 21840,
  "notes": ""
}
```

| Field | Set by | Description |
|---|---|---|
| `generated` | `build_windows.py` | UTC timestamp of last build |
| `n_trials_total` | `build_windows.py` | Rows in `trial_log.csv` |
| `n_trials_pass` | `build_windows.py` | Rows with `quality == pass` |
| `n_sequences` | `build_windows.py` | Sliding-window count per split |
| `scaler_fit_on_n_sequences` | `normalize.py` | Training windows the scaler was fitted on |
| `feature_dim` / `input_len` / `output_len` | `build_windows.py` | Fixed geometry constants |

---

## Where each file is used

```
trial_log.csv ──→ build_windows.py  (selects files, assigns splits)

dataset_stats.json ←── build_windows.py  (writes after windowing)
                   ←── normalize.py      (updates scaler count)
```
