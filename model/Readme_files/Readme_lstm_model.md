# lstm_model.py

Defines `AirshipLSTM`, an encoder-decoder LSTM that predicts the next 4 seconds of airship position from a 2-second history window. Also defines `physics_penalty`, an optional loss term that penalizes physically implausible predicted velocities.

---

## Architecture overview

```mermaid
flowchart TD
    IN["Input\n(batch, 40, 18)\n2 s × 18 features, normalized"] --> E1

    subgraph Encoder
        E1["LSTM layer 1\nhidden = 128\n→ (batch, 40, 128)"]
        E1 --> DROP["Dropout 0.2"]
        DROP --> E2["LSTM layer 2\nhidden = 128\n→ final hidden state only\n   (batch, 128)"]
    end

    E2 --> CTX["Context vector\n(batch, 128)\ncompressed 2 s summary"]
    CTX --> EXP["Expand 80×\n(batch, 80, 128)\none copy per output step"]

    subgraph Decoder
        EXP --> D1["LSTM decoder\nhidden = 64\n→ (batch, 80, 64)"]
        D1 --> HEAD["Linear(64 → 3)\nno activation\n→ (batch, 80, 3)"]
    end

    HEAD --> OUT["Output\n(batch, 80, 3)\n4 s × Δx,Δy,Δz in metres"]
```

---

## Layer-by-layer summary

| Layer | Type | Input shape | Output shape | Notes |
|---|---|---|---|---|
| `enc1` | LSTM | `(B, 40, 18)` | `(B, 40, 128)` | Returns full sequence |
| `drop` | Dropout(0.2) | `(B, 40, 128)` | `(B, 40, 128)` | Regularization |
| `enc2` | LSTM | `(B, 40, 128)` | hidden `(1, B, 128)` | Returns only final hidden state |
| expand | — | `(B, 128)` | `(B, 80, 128)` | Repeat context 80 times |
| `dec` | LSTM | `(B, 80, 128)` | `(B, 80, 64)` | Returns full sequence |
| `head` | Linear | `(B, 80, 64)` | `(B, 80, 3)` | No activation — linear output |

**Total parameters:** ~115 k (fast to train on CPU; GPU not required)

---

## Why encoder-decoder?

A plain many-to-many LSTM would feed each input step as a recurrent step and output in lock-step. The encoder-decoder design instead:

1. **Encodes** the 2 s history into a single fixed-length context vector (128-dim).
2. **Decodes** 80 output steps from that context independently.

This matches the task: the LSTM must predict **80 future steps** from a **40-step** input — lengths that differ by 2×. The context vector is the bottleneck that forces the encoder to produce a compact dynamics summary.

---

## Output: linear residuals, not absolute positions

The output head has **no activation**. It predicts:

$$y_{\text{pred}}[t] = (\Delta x, \Delta y, \Delta z) \text{ in metres}$$

relative to the last known position at the end of the input window. This is translation-invariant — the model learns airship dynamics, not where in space the flight happened.

Physical bound at `ASP_XY_VEL_MAX = 1.0 m/s`:

$$|\Delta x|, |\Delta y| \leq 1.0 \text{ m/s} \times 4 \text{ s} = 4 \text{ m}$$

---

## Physics penalty

`physics_penalty(y_pred)` adds a soft constraint that penalizes steps where the implied velocity exceeds the airship's physical speed limit:

```
implied velocity at step t = (y_pred[:, t, :] - y_pred[:, t-1, :]) / dt
```

```python
loss = mse_loss + physics_penalty(y_pred, weight=0.1)
```

| Parameter | Default | Description |
|---|---|---|
| `dt` | 0.05 s | Timestep at 20 Hz |
| `v_max` | 1.0 m/s | `ASP_XY_VEL_MAX` |
| `weight` | 0.1 | Multiplier on penalty term |

The penalty is zero when all steps are physically plausible and increases quadratically when predicted velocity exceeds `v_max`. Set `--physics-weight 0` in `train.py` to disable it entirely.

---

## Configurable hyperparameters

| Parameter | Default | Description |
|---|---|---|
| `n_features` | 18 | Input feature count (auto-detected from data) |
| `in_len` | 40 | Input sequence length |
| `out_len` | 80 | Output sequence length |
| `enc_hidden` | 128 | Encoder LSTM hidden size |
| `dec_hidden` | 64 | Decoder LSTM hidden size |
| `dropout` | 0.2 | Dropout between encoder layers |

---

## Usage

```python
from model.lstm_model import AirshipLSTM, physics_penalty

model = AirshipLSTM(n_features=18, in_len=40, out_len=80)
y_pred = model(X_batch)   # (batch, 80, 3) — Δx, Δy, Δz in metres

loss = nn.MSELoss()(y_pred, y_true)
loss += physics_penalty(y_pred, weight=0.1)
```

---

## Files

| File | Description |
|---|---|
| `results/checkpoints/best_model.pt` | Saved by `train.py` when val loss improves |

Load at inference:
```python
ckpt = torch.load("results/checkpoints/best_model.pt", map_location="cpu")
model = AirshipLSTM(n_features=18)
model.load_state_dict(ckpt["model_state"])
model.eval()
```
