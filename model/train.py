"""
train.py — Training loop for AirshipLSTM.

Reads normalized .npy arrays via AirshipDataset / make_loaders.
Trains with MSE loss + optional physics penalty.
Saves best checkpoint by val loss.

Usage
-----
  python model/train.py
  python model/train.py --epochs 100 --batch 256 --lr 1e-3 --physics-weight 0.1
"""

import argparse
import pickle
import time
from pathlib import Path

import torch
import torch.nn as nn
from torch.optim import Adam
from torch.optim.lr_scheduler import ReduceLROnPlateau

from model.dataset import make_loaders
from model.lstm_model import AirshipLSTM, physics_penalty
from model.evaluate import compute_ade

# ---------------------------------------------------------------------------
# Defaults
# ---------------------------------------------------------------------------

LSTM_READY     = Path("data/lstm_ready")
CHECKPOINT_DIR = Path("results/checkpoints")
DEFAULT_EPOCHS = 150
DEFAULT_BATCH  = 256
DEFAULT_LR     = 1e-3
PATIENCE       = 15   # early stopping patience


def train(args: argparse.Namespace) -> None:
    device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"Device: {device}")

    # ── Data ──────────────────────────────────────────────────────────────
    train_loader, val_loader, _ = make_loaders(
        LSTM_READY, batch_size=args.batch, num_workers=4
    )

    # Infer feature count from data
    X_sample, _ = next(iter(train_loader))
    n_features = X_sample.shape[2]
    in_len     = X_sample.shape[1]

    # ── Model ─────────────────────────────────────────────────────────────
    model = AirshipLSTM(n_features=n_features, in_len=in_len).to(device)
    print(f"Model parameters: {sum(p.numel() for p in model.parameters()):,}")

    optimiser = Adam(model.parameters(), lr=args.lr)
    scheduler = ReduceLROnPlateau(optimiser, patience=5, factor=0.5, verbose=True)
    criterion = nn.MSELoss()

    CHECKPOINT_DIR.mkdir(parents=True, exist_ok=True)
    best_val_loss = float("inf")
    no_improve    = 0

    # ── Training loop ─────────────────────────────────────────────────────
    for epoch in range(1, args.epochs + 1):
        model.train()
        t0 = time.time()
        train_loss = 0.0
        for X_batch, y_batch in train_loader:
            X_batch = X_batch.to(device)
            y_batch = y_batch.to(device)
            optimiser.zero_grad()
            y_pred = model(X_batch)
            loss   = criterion(y_pred, y_batch)
            if args.physics_weight > 0:
                loss = loss + physics_penalty(y_pred, weight=args.physics_weight)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), max_norm=1.0)
            optimiser.step()
            train_loss += loss.item() * len(X_batch)
        train_loss /= len(train_loader.dataset)

        # ── Validation ────────────────────────────────────────────────────
        model.eval()
        val_loss = 0.0
        all_pred, all_true = [], []
        with torch.no_grad():
            for X_batch, y_batch in val_loader:
                X_batch = X_batch.to(device)
                y_batch = y_batch.to(device)
                y_pred  = model(X_batch)
                val_loss += criterion(y_pred, y_batch).item() * len(X_batch)
                all_pred.append(y_pred.cpu())
                all_true.append(y_batch.cpu())
        val_loss /= len(val_loader.dataset)
        scheduler.step(val_loss)

        y_pred_all = torch.cat(all_pred).numpy()
        y_true_all = torch.cat(all_true).numpy()
        ade = compute_ade(y_pred_all, y_true_all)
        ade_4s = ade.get("ADE_4.0s", float("nan"))

        elapsed = time.time() - t0
        print(f"Epoch {epoch:3d}/{args.epochs}  "
              f"train={train_loss:.4f}  val={val_loss:.4f}  "
              f"ADE@4s={ade_4s:.3f}m  {elapsed:.1f}s")

        # ── Checkpoint ────────────────────────────────────────────────────
        if val_loss < best_val_loss:
            best_val_loss = val_loss
            no_improve    = 0
            ckpt_path = CHECKPOINT_DIR / "best_model.pt"
            torch.save({
                "epoch":      epoch,
                "model_state": model.state_dict(),
                "val_loss":   val_loss,
                "ade_4s":     ade_4s,
                "args":       vars(args),
            }, ckpt_path)
            print(f"  ✓ saved best checkpoint (val={val_loss:.4f})")
        else:
            no_improve += 1
            if no_improve >= PATIENCE:
                print(f"Early stopping after {epoch} epochs (no improvement for {PATIENCE}).")
                break

    print(f"\nBest val loss: {best_val_loss:.4f}")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Train AirshipLSTM")
    parser.add_argument("--epochs",          type=int,   default=DEFAULT_EPOCHS)
    parser.add_argument("--batch",           type=int,   default=DEFAULT_BATCH)
    parser.add_argument("--lr",              type=float, default=DEFAULT_LR)
    parser.add_argument("--physics-weight",  type=float, default=0.0,
                        help="Weight for physics penalty term (0 = disabled)")
    train(parser.parse_args())
