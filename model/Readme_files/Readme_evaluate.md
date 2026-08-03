# evaluate.py

Loads the best saved checkpoint and runs inference on a chosen data split. Reports ADE and FDE metrics in metres and optionally saves trajectory comparison plots.

---

## Pipeline

```mermaid
flowchart TD
    A["results/checkpoints/best_model.pt"] --> B["Load checkpoint\n(epoch, model_state, val_loss)"]

    C["data/lstm_ready/\nX_{split}.npy\ny_{split}.npy"] --> D["AirshipDataset\nbatch_size=512, no shuffle"]

    B & D --> E["AirshipLSTM.eval()\ntorch.no_grad() inference\n→ y_pred_np (N, 80, 3)"]

    E --> F["compute_ade()\nADE at 1s, 2s, 3s, 4s horizons"]
    E --> G["compute_fde()\nFinal Displacement Error at 4s"]

    F & G --> H["Print metric table\n✓ / ✗ against 0.5 m target"]

    E --> I{"--plot flag?"}
    I -->|Yes| J["Sample N trajectory pairs\nX-Y ground truth vs predicted\nSave to results/plots/"]
    I -->|No| K["Done"]
```

---

## Metrics

### Average Displacement Error (ADE)

Euclidean distance between predicted and ground-truth position at a specific time horizon, averaged over all test windows:

$$\text{ADE}_{t} = \frac{1}{N} \sum_{i=1}^{N} \left\| \hat{\Delta p}_{i,t} - \Delta p_{i,t} \right\|_2$$

Evaluated at four horizons:

| Horizon | Steps | Physical meaning |
|---|---|---|
| ADE @ 1.0 s | step 20 | Near-term prediction |
| ADE @ 2.0 s | step 40 | Mid-term |
| ADE @ 3.0 s | step 60 | Far-term |
| ADE @ 4.0 s | step 80 | Full 4 s horizon — **primary metric** |

### Final Displacement Error (FDE)

Euclidean error at the very last predicted step (step 80 = 4 s):

$$\text{FDE} = \frac{1}{N} \sum_{i=1}^{N} \left\| \hat{\Delta p}_{i,80} - \Delta p_{i,80} \right\|_2$$

FDE is typically higher than ADE @ 4.0 s because it captures only endpoint accuracy, whereas ADE averages over all earlier steps.

### Target

| Metric | Target |
|---|---|
| ADE @ 4.0 s | < 0.50 m |

Given `ASP_XY_VEL_MAX = 1.0 m/s`, the airship moves at most 4 m in 4 s. An ADE of 0.50 m corresponds to 12.5% of the maximum possible displacement — a practical threshold for trajectory-aware path planning.

---

## Example output

```
Loaded checkpoint: epoch=38  val_loss=0.0387

── TEST SET METRICS ──────────────────────────
  ✓ ADE_1.0s: 0.041 m
  ✓ ADE_2.0s: 0.093 m
  ✓ ADE_3.0s: 0.148 m
  ✓ ADE_4.0s: 0.214 m
  FDE @ 4.0s: 0.287 m
  Target: ADE @ 4.0s < 0.50 m
```

`✓` = metric is below the 0.5 m target. `✗` = above target.

---

## Trajectory plots

With `--plot`, the script saves XY trajectory comparison figures to `results/plots/`:

```
results/plots/
  traj_0000.png
  traj_0001.png
  ...
```

Each plot shows:
- **Ground truth** trajectory (Δx, Δy over 4 s)
- **Predicted** trajectory from the same starting point
- A dot marking the start (last known position at t = 0)

---

## Usage

```bash
# Evaluate best checkpoint on test set (default)
python model/evaluate.py

# Evaluate on validation set
python model/evaluate.py --split val

# Evaluate and save 8 trajectory plots
python model/evaluate.py --plot --n-plots 8

# All options
python model/evaluate.py --split test --plot --n-plots 16
```

Run from the `airship_lstm/` root directory.

---

## Arguments

| Argument | Default | Description |
|---|---|---|
| `--split` | `test` | Data split to evaluate: `train`, `val`, or `test` |
| `--plot` | off | If set, save trajectory comparison figures |
| `--n-plots` | 8 | Number of random trajectories to plot |

---

## Files read / written

| Path | Read/Write | Description |
|---|---|---|
| `results/checkpoints/best_model.pt` | Read | Model weights from training |
| `data/lstm_ready/X_{split}.npy` | Read | Normalized input windows |
| `data/lstm_ready/y_{split}.npy` | Read | Ground-truth residuals |
| `results/plots/traj_NNNN.png` | Written (optional) | Trajectory comparison plots |

---

## Metric definitions at a glance

$$\text{ADE}_{t} = \mathbb{E}_i \left[ \left\| \hat{\Delta p}_{i,t} - \Delta p_{i,t} \right\|_2 \right] \quad \text{(metres)}$$

$$\text{FDE} = \mathbb{E}_i \left[ \left\| \hat{\Delta p}_{i,T} - \Delta p_{i,T} \right\|_2 \right] \quad T = 80 \text{ steps} = 4 \text{ s}$$

Both are in raw metres — no inverse transform needed because `y_*.npy` targets are never normalized.
