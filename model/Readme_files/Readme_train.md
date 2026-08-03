# train.py

Training loop for `AirshipLSTM`. Loads normalized `.npy` arrays via `make_loaders`, trains with MSE loss (plus optional physics penalty), tracks val loss, and saves the best checkpoint.

---

## Pipeline

```mermaid
flowchart TD
    A["data/lstm_ready/\nX_train.npy  y_train.npy\nX_val.npy    y_val.npy"] --> B

    B["make_loaders()\nbatch_size=256, num_workers=4"] --> C

    C["AirshipLSTM\nn_features auto-detected from data\nAdam optimizer  lr=1e-3"] --> D

    subgraph "Each epoch"
        D["Train loop\nfor X_batch, y_batch in train_loader"] --> E
        E["Forward pass\ny_pred = model(X_batch)\n(batch, 80, 3)"] --> F
        F["Loss = MSE(y_pred, y_batch)\n+ physics_penalty (if weight > 0)"] --> G
        G["Backward + clip_grad_norm(1.0)\n+ Adam step"] --> H
        H["Validation loop\nval_loss, ADE@4s computed"] --> I
        I["ReduceLROnPlateau\npatience=5, factor=0.5"]
    end

    I --> J{"val_loss improved?"}
    J -->|Yes| K["Save best_model.pt\n(epoch, model_state, val_loss, ade_4s)"]
    J -->|No| L{"No improvement\nfor 15 epochs?"}
    L -->|Yes| M["Early stopping"]
    L -->|No| D
```

---

## Key training decisions

### Loss function

Primary loss is MSE on the full 80-step output (all three residual dimensions equally):

$$\mathcal{L} = \frac{1}{N \cdot 80 \cdot 3} \sum_{i,t,d} (\Delta\hat{p}_{i,t,d} - \Delta p_{i,t,d})^2$$

MSE in metres² is physically interpretable: RMSE of 0.25 means an average error of 0.5 m.

### Physics penalty

Optional additive term that penalizes implied predicted velocities exceeding `ASP_XY_VEL_MAX = 1.0 m/s`. Controlled by `--physics-weight` (default 0.1). Set to 0 to use pure MSE.

### Gradient clipping

`clip_grad_norm_(model.parameters(), max_norm=1.0)` is applied every step. This prevents exploding gradients which are common with LSTM training on sequences with large value ranges.

### Learning rate schedule

`ReduceLROnPlateau(patience=5, factor=0.5)` — halves the learning rate if val loss has not improved for 5 consecutive epochs. Typical progression: 1e-3 → 5e-4 → 2.5e-4.

### Early stopping

Training stops if val loss does not improve for `PATIENCE = 15` epochs. The checkpoint saved is always the best val loss seen, not the last epoch.

---

## Hyperparameters

| Argument | Default | Description |
|---|---|---|
| `--epochs` | 150 | Maximum training epochs |
| `--batch` | 256 | Batch size |
| `--lr` | 1e-3 | Initial learning rate |
| `--physics-weight` | 0.1 | Weight on physics penalty term |

---

## Per-epoch output

```
Device: cuda
Model parameters: 115,203
Epoch   1/150  train=0.8421  val=0.7832  ADE@4s=0.812m  14.3s
Epoch   2/150  train=0.5213  val=0.4901  ADE@4s=0.621m  13.9s
...
Epoch  38/150  train=0.0412  val=0.0387  ADE@4s=0.187m  13.8s
  → Checkpoint saved: results/checkpoints/best_model.pt
```

- `train` / `val`: MSE loss in m² (lower is better)
- `ADE@4s`: Average Displacement Error at 4 s horizon in metres (target: < 0.5 m)

---

## Checkpoint format

`best_model.pt` is a PyTorch state dict saved with `torch.save`:

```python
{
    "epoch":       38,
    "model_state": OrderedDict(...),   # AirshipLSTM weights
    "val_loss":    0.0387,
    "ade_4s":      0.187,
    "args":        {"epochs": 150, "batch": 256, "lr": 0.001, ...}
}
```

Load it in `evaluate.py` or for live inference:

```python
ckpt = torch.load("results/checkpoints/best_model.pt", map_location="cpu")
model = AirshipLSTM(n_features=18)
model.load_state_dict(ckpt["model_state"])
model.eval()
```

---

## Usage

```bash
# Default settings
python model/train.py

# Custom settings
python model/train.py --epochs 100 --batch 128 --lr 5e-4 --physics-weight 0.05

# Disable physics penalty
python model/train.py --physics-weight 0
```

Run from the `airship_lstm/` root directory. CUDA is used automatically if available; falls back to CPU.

---

## Files read / written

| Path | Read/Write | Description |
|---|---|---|
| `data/lstm_ready/X_train.npy` | Read | Normalized training input windows |
| `data/lstm_ready/y_train.npy` | Read | Training target residuals |
| `data/lstm_ready/X_val.npy` | Read | Validation input windows |
| `data/lstm_ready/y_val.npy` | Read | Validation target residuals |
| `results/checkpoints/best_model.pt` | Written | Best checkpoint by val loss |
