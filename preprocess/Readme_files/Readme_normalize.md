# normalize.py

Fits a `StandardScaler` on training data only and applies it to all splits. Overwrites the raw `X_*.npy` files in `data/lstm_ready/` with normalized versions. Saves `scaler.pkl` for use at inference.

---

## Why normalize?

The 18 input features span very different physical scales:

| Feature group | Typical range | Without normalization |
|---|---|---|
| Position x, y, z | −20 m to +20 m | Dominates gradients |
| Velocity vx, vy, vz | −1 m/s to +1 m/s | Suppressed by large position values |
| Angles roll, pitch | −0.3 to +0.3 rad | Near zero — essentially invisible |
| sin_yaw, cos_yaw | −1 to +1 | Fine |
| Setpoints x_sp, y_sp, z_sp | −20 to +20 m | Same scale problem as position |
| Thrust demands | −1 to +1 (normalized) | Fine |
| servo_tilt | −1 to +1 | Fine |
| thr_ok | 0 or 1 | Fine |

`StandardScaler` maps each feature to zero mean and unit standard deviation, computed from the training set. This ensures the LSTM sees features on a comparable scale and gradient flow is balanced.

---

## Pipeline

```mermaid
flowchart TD
    A["data/lstm_ready/X_train.npy\n(N_train, 40, 18) — raw values"] --> B

    B["Reshape: (N_train × 40, 18)\nflattens the time dimension\nso each timestep is a sample"] --> C

    C["StandardScaler.fit()\ncompute mean and std\nfor each of the 18 features\nFIT ON TRAINING DATA ONLY"] --> D

    D["Transform X_train\nreshape back to (N_train, 40, 18)\noverwrite X_train.npy"] --> E

    E["Transform X_val\nusing the SAME scaler\n(no refitting)\noverwrite X_val.npy"] --> F

    F["Transform X_test\nusing the SAME scaler\n(no refitting)\noverwrite X_test.npy"] --> G

    G["Save scaler.pkl\nrequired for inference"] --> H["Done\ny_*.npy files are NOT touched"]
```

---

## The golden rule: fit only on train

```
CORRECT                               WRONG
──────────────────────────────────    ──────────────────────────────────
scaler.fit(X_train)                   scaler.fit(X_all)
scaler.transform(X_train)             # leaks val/test statistics
scaler.transform(X_val)               # into the scaler
scaler.transform(X_test)              # → model sees future information
```

Fitting on val or test data leaks information from those splits into the scaler, which means the model effectively "sees" the test set during training. Only `X_train` is used for `.fit()`.

---

## Why y is not normalized

The targets `y_*.npy` are position residuals in raw metres (Δx, Δy, Δz). They are physically interpretable and bounded:

$$|Δx|, |Δy| \leq 1.0 \text{ m/s} \times 4 \text{ s} = 4 \text{ m}$$

The LSTM output layer is linear (no activation), so it can learn to predict in metres directly. Keeping y in metres means:
- Loss values (MSE) are interpretable — MSE = 0.25 means RMSE = 0.5 m
- No inverse transform is needed at inference
- ADE/FDE metrics are directly in metres

---

## scaler.pkl — a deployment artifact

`scaler.pkl` must be loaded at inference alongside the model weights:

```python
import pickle
import numpy as np

with open("data/lstm_ready/scaler.pkl", "rb") as f:
    scaler = pickle.load(f)

# At inference — normalize the live input window
x_raw = ...   # (1, 40, 18) or (40, 18) from the running system
x_norm = scaler.transform(x_raw.reshape(-1, 18)).reshape(x_raw.shape)

# Then feed x_norm to the LSTM
delta_xyz = model(x_norm)   # output in raw metres — no inverse transform needed
```

**Never call `.fit()` again at inference.** Only `.transform()`.

---

## Per-feature statistics printed at runtime

When run, the script prints the mean and standard deviation for every feature:

```
Per-feature statistics (train):
  feature        mean       std
  x            +2.341     8.123
  y            +0.812     7.954
  z            -8.500     1.823
  vx           +0.031     0.412
  ...
  servo_tilt   -0.871     0.183
  thr_ok       +0.974     0.158
```

Large `std` values confirm that position features need normalization most. `sin_yaw` and `cos_yaw` typically have std close to 0.7 (uniform distribution on a circle).

---

## Files written

| File | Change |
|---|---|
| `data/lstm_ready/X_train.npy` | Overwritten with normalized values |
| `data/lstm_ready/X_val.npy` | Overwritten with normalized values |
| `data/lstm_ready/X_test.npy` | Overwritten with normalized values |
| `data/lstm_ready/scaler.pkl` | Created (or overwritten) |
| `data/lstm_ready/y_*.npy` | **Not touched** — raw metres |

---

## Usage

```bash
python preprocess/normalize.py
```

Must be run after `build_windows.py` and before `model/train.py`. Run from the `airship_lstm/` root directory.

---

## Full preprocess chain

```
parse_log.py  →  trim_and_derive.py  →  build_windows.py  →  normalize.py
     ↓                  ↓                      ↓                   ↓
  .txt → .csv      .csv → processed/      X_*.npy y_*.npy     scaler.pkl
  (20 Hz grid)     (clean, dynamic)       (raw windows)       (normalized)
```
