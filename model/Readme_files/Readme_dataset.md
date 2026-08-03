# dataset.py

Provides `AirshipDataset` (a PyTorch `Dataset`) and `make_loaders` (a factory that returns all three `DataLoader`s) for LSTM training and evaluation.

---

## Role in the pipeline

```mermaid
flowchart LR
    A["data/lstm_ready/\nX_train.npy  y_train.npy\nX_val.npy    y_val.npy\nX_test.npy   y_test.npy"] --> B["AirshipDataset\n(wraps .npy as PyTorch tensors)"]
    B --> C["make_loaders()\nreturns train / val / test DataLoaders"]
    C --> D["train.py\nevaluate.py"]
```

---

## AirshipDataset

Wraps a matched pair of pre-built `.npy` arrays as a standard PyTorch `Dataset`.

| Parameter | Shape | Dtype | Description |
|---|---|---|---|
| `X_path` | `(N, 40, 18)` | float32 | Normalized 2 s input windows |
| `y_path` | `(N, 80, 3)` | float32 | Δx, Δy, Δz residuals in metres |

One `__getitem__` call returns a single `(X, y)` pair:

```
X : (40, 18)  — 2 s of 18-feature normalized history
y : (80,  3)  — 4 s of future Δx, Δy, Δz in metres
```

### Optional GPU pre-loading

If `device` is passed at construction time, both tensors are moved to the GPU immediately:

```python
ds = AirshipDataset("data/lstm_ready/X_train.npy",
                    "data/lstm_ready/y_train.npy",
                    device="cuda")
```

This avoids per-batch `.to(device)` transfers and is faster when the full dataset fits in GPU RAM (~84 k windows × 40 × 18 × 4 bytes ≈ 230 MB). For larger datasets, leave `device=None` and do `.to(device)` in the training loop.

### Convenience properties

| Property | Returns |
|---|---|
| `n_features` | 18 (number of input feature columns) |
| `in_len` | 40 (input sequence length) |
| `out_len` | 80 (output sequence length) |
| `len(ds)` | N (total number of windows) |

---

## make_loaders

Factory function that builds all three `DataLoader`s in one call:

```python
train_loader, val_loader, test_loader = make_loaders(
    lstm_ready_dir="data/lstm_ready",
    batch_size=256,
    num_workers=0,   # set to 4 on multi-core machines
    device=None,
)
```

| Loader | Shuffle | Notes |
|---|---|---|
| `train_loader` | Yes | Shuffled every epoch for training |
| `val_loader` | No | Fixed order for reproducible val loss |
| `test_loader` | No | Fixed order for final metric reporting |

Missing splits (e.g. no `X_test.npy`) are silently skipped — the corresponding loader is returned as `None`.

---

## Usage example

```python
from model.dataset import AirshipDataset, make_loaders

train_loader, val_loader, test_loader = make_loaders("data/lstm_ready", batch_size=256)

for X_batch, y_batch in train_loader:
    # X_batch : (256, 40, 18) — normalized input
    # y_batch : (256, 80,  3) — target residuals in metres
    pass
```

---

## What comes next

dataset.py → **[train.py](Readme_train.md)** / **[evaluate.py](Readme_evaluate.md)**
