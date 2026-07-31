"""
dataset.py — PyTorch Dataset for airship LSTM training.

AirshipDataset wraps the .npy arrays produced by build_windows.py +
normalize.py and serves (X, y) pairs to a PyTorch DataLoader.

Shapes
------
  X : (IN_LEN,  N_FEATURES) = (40, 18)  — 2 s normalized history window
  y : (OUT_LEN, 3)           = (80,  3)  — 4 s Δx,Δy,Δz residuals in metres

Usage
-----
  from model.dataset import AirshipDataset, make_loaders

  train_loader, val_loader, test_loader = make_loaders(
      "data/lstm_ready", batch_size=256
  )

  for X_batch, y_batch in train_loader:
      # X_batch : (batch, 40, 18)  float32 on device
      # y_batch : (batch, 80,  3)  float32 on device
      ...
"""

from pathlib import Path
from typing import Optional

import numpy as np
import torch
from torch.utils.data import Dataset, DataLoader


class AirshipDataset(Dataset):
    """
    PyTorch Dataset backed by pre-built .npy sliding-window arrays.

    Parameters
    ----------
    X_path : path to X_*.npy  (N, IN_LEN, N_FEATURES)  — normalized
    y_path : path to y_*.npy  (N, OUT_LEN, 3)           — raw metre residuals
    device : optional torch device string; if given, tensors are moved there
             at construction time (fits entirely in GPU RAM for ~84k windows).
             Leave None to move per-batch in the training loop instead.
    """

    def __init__(
        self,
        X_path: str | Path,
        y_path: str | Path,
        device: Optional[str] = None,
    ) -> None:
        X_np = np.load(X_path).astype(np.float32)   # (N, 40, 18)
        y_np = np.load(y_path).astype(np.float32)   # (N, 80,  3)

        assert X_np.ndim == 3, f"Expected X shape (N, T, F), got {X_np.shape}"
        assert y_np.ndim == 3, f"Expected y shape (N, T, 3), got {y_np.shape}"
        assert len(X_np) == len(y_np), \
            f"X and y length mismatch: {len(X_np)} vs {len(y_np)}"

        self.X = torch.from_numpy(X_np)
        self.y = torch.from_numpy(y_np)

        if device is not None:
            self.X = self.X.to(device)
            self.y = self.y.to(device)

        self._n_features = X_np.shape[2]
        self._in_len     = X_np.shape[1]
        self._out_len    = y_np.shape[1]

    # ------------------------------------------------------------------
    # Required PyTorch Dataset interface
    # ------------------------------------------------------------------

    def __len__(self) -> int:
        """Total number of sliding-window samples."""
        return len(self.X)

    def __getitem__(self, idx: int) -> tuple[torch.Tensor, torch.Tensor]:
        """
        Return one (X, y) pair.

        X : (IN_LEN,  N_FEATURES)  float32 — normalized input history
        y : (OUT_LEN, 3)           float32 — Δx,Δy,Δz future residuals (metres)
        """
        return self.X[idx], self.y[idx]

    # ------------------------------------------------------------------
    # Convenience properties
    # ------------------------------------------------------------------

    @property
    def n_features(self) -> int:
        return self._n_features

    @property
    def in_len(self) -> int:
        return self._in_len

    @property
    def out_len(self) -> int:
        return self._out_len

    def __repr__(self) -> str:
        return (f"AirshipDataset(n={len(self)}, "
                f"X=({self._in_len},{self._n_features}), "
                f"y=({self._out_len},3))")


# ---------------------------------------------------------------------------
# Factory — build all three DataLoaders in one call
# ---------------------------------------------------------------------------

def make_loaders(
    lstm_ready_dir: str | Path = "data/lstm_ready",
    batch_size: int = 256,
    num_workers: int = 0,
    device: Optional[str] = None,
) -> tuple[DataLoader, DataLoader, DataLoader]:
    """
    Build train / val / test DataLoaders from pre-built .npy arrays.

    Parameters
    ----------
    lstm_ready_dir : folder containing X_train.npy, y_train.npy, etc.
    batch_size     : samples per batch
    num_workers    : DataLoader worker processes (0 = main process)
    device         : if given, entire dataset is pinned to this device;
                     set to None and use pin_memory=True for large datasets

    Returns
    -------
    (train_loader, val_loader, test_loader)
    """
    d = Path(lstm_ready_dir)

    def _loader(split: str, shuffle: bool) -> DataLoader:
        ds = AirshipDataset(d / f"X_{split}.npy", d / f"y_{split}.npy", device)
        return DataLoader(
            ds,
            batch_size=batch_size,
            shuffle=shuffle,
            num_workers=num_workers,
            pin_memory=(device is None),   # pin only when not already on GPU
        )

    train_loader = _loader("train", shuffle=True)
    val_loader   = _loader("val",   shuffle=False)
    test_loader  = _loader("test",  shuffle=False)

    print(f"train: {len(train_loader.dataset):>7,} windows  "
          f"val: {len(val_loader.dataset):>6,}  "
          f"test: {len(test_loader.dataset):>6,}")

    return train_loader, val_loader, test_loader
