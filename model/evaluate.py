"""
evaluate.py — ADE/FDE metrics and trajectory plots for AirshipLSTM.

Usage
-----
  python model/evaluate.py                        # evaluate best checkpoint on test set
  python model/evaluate.py --split val            # run on val set
  python model/evaluate.py --plot --n-plots 8     # also save trajectory plots
"""

import argparse
import datetime
import json
import pickle
from pathlib import Path

import numpy as np
import torch

from model.dataset import AirshipDataset
from model.lstm_model import AirshipLSTM

LSTM_READY     = Path("data/lstm_ready")
CHECKPOINT_DIR = Path("results/checkpoints")
PLOTS_DIR      = Path("results/plots")


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------

def compute_ade(
    y_pred: np.ndarray,
    y_true: np.ndarray,
    horizon_steps: list[int] = (20, 40, 60, 80),
) -> dict[str, float]:
    """
    Average Displacement Error at requested horizons.

    Parameters
    ----------
    y_pred, y_true : (N, OUT_LEN, 3) — Δx,Δy,Δz residuals in metres
    horizon_steps  : output timestep indices to evaluate (1-based)

    Returns
    -------
    dict mapping 'ADE_Xs' → float metres
    """
    results = {}
    dt = 0.05   # s per step
    for h in horizon_steps:
        diff  = y_pred[:, h - 1, :] - y_true[:, h - 1, :]  # (N, 3)
        dist  = np.linalg.norm(diff, axis=-1)                # (N,)
        results[f"ADE_{h * dt:.1f}s"] = float(dist.mean())
    return results


def compute_fde(y_pred: np.ndarray, y_true: np.ndarray) -> float:
    """Final Displacement Error: Euclidean error at the last predicted step."""
    diff = y_pred[:, -1, :] - y_true[:, -1, :]
    return float(np.linalg.norm(diff, axis=-1).mean())


# ---------------------------------------------------------------------------
# Evaluation loop
# ---------------------------------------------------------------------------

def evaluate(args: argparse.Namespace) -> None:
    device = "cuda" if torch.cuda.is_available() else "cpu"

    # ── Load checkpoint ───────────────────────────────────────────────────
    ckpt_path = CHECKPOINT_DIR / "best_model.pt"
    if not ckpt_path.exists():
        raise FileNotFoundError(f"No checkpoint at {ckpt_path}.  Run train.py first.")
    ckpt = torch.load(ckpt_path, map_location=device)
    print(f"Loaded checkpoint: epoch={ckpt['epoch']}  val_loss={ckpt['val_loss']:.4f}")

    # ── Dataset ───────────────────────────────────────────────────────────
    ds = AirshipDataset(
        LSTM_READY / f"X_{args.split}.npy",
        LSTM_READY / f"y_{args.split}.npy",
    )
    loader = torch.utils.data.DataLoader(ds, batch_size=512, shuffle=False)
    n_feat = ds.n_features
    in_len = ds.in_len

    # ── Model ─────────────────────────────────────────────────────────────
    model = AirshipLSTM(n_features=n_feat, in_len=in_len).to(device)
    model.load_state_dict(ckpt["model_state"])
    model.eval()

    # ── Inference ─────────────────────────────────────────────────────────
    all_pred, all_true = [], []
    with torch.no_grad():
        for X_batch, y_batch in loader:
            y_pred = model(X_batch.to(device)).cpu()
            all_pred.append(y_pred)
            all_true.append(y_batch)

    y_pred_np = torch.cat(all_pred).numpy()
    y_true_np = torch.cat(all_true).numpy()

    # ── Metrics ───────────────────────────────────────────────────────────
    ade = compute_ade(y_pred_np, y_true_np)
    fde = compute_fde(y_pred_np, y_true_np)

    print(f"\n── {args.split.upper()} SET METRICS ──────────────────────────")
    for key, val in ade.items():
        status = "✓" if val < 0.5 else "✗"
        print(f"  {status} {key}: {val:.3f} m")
    print(f"  FDE @ 4.0s: {fde:.3f} m")
    print(f"  Target: ADE @ 4.0s < 0.50 m")

    # Persist metrics so results survive after the terminal closes
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    metrics_path = PLOTS_DIR / f"metrics_{args.split}.json"
    metrics_record = {
        "split":      args.split,
        "evaluated":  datetime.datetime.utcnow().isoformat(timespec="seconds") + "Z",
        "checkpoint": {"epoch": ckpt["epoch"], "val_loss": ckpt["val_loss"]},
        **ade,
        "FDE_4.0s":   fde,
    }
    with open(metrics_path, "w") as f:
        json.dump(metrics_record, f, indent=2)
    print(f"  Metrics saved: {metrics_path}")

    # ── Optional trajectory plots ─────────────────────────────────────────
    if args.plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("matplotlib not installed — skipping plots")
            return

        PLOTS_DIR.mkdir(parents=True, exist_ok=True)
        n = min(args.n_plots, len(y_pred_np))
        indices = np.random.choice(len(y_pred_np), n, replace=False)

        for k, idx in enumerate(indices):
            pred = y_pred_np[idx]   # (80, 3)
            true = y_true_np[idx]   # (80, 3)
            t    = np.arange(80) * 0.05

            fig, axes = plt.subplots(1, 3, figsize=(12, 3))
            for i, (ax, label) in enumerate(zip(axes, ["Δx (N)", "Δy (E)", "Δz (D)"])):
                ax.plot(t, true[:, i], "k-",  label="true", linewidth=1.5)
                ax.plot(t, pred[:, i], "r--", label="pred", linewidth=1.5)
                ax.set_xlabel("Future time (s)")
                ax.set_ylabel(label + " (m)")
                ax.legend(fontsize=8)
            fig.suptitle(f"Sample {idx} — ADE@4s = "
                         f"{np.linalg.norm(pred[-1]-true[-1]):.2f} m")
            fig.tight_layout()
            fig.savefig(PLOTS_DIR / f"traj_{args.split}_{k:03d}.png", dpi=120)
            plt.close(fig)

        print(f"Saved {n} trajectory plots to {PLOTS_DIR}/")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Evaluate AirshipLSTM")
    parser.add_argument("--split",    default="test", choices=["train", "val", "test"])
    parser.add_argument("--plot",     action="store_true")
    parser.add_argument("--n-plots",  type=int, default=8)
    evaluate(parser.parse_args())
