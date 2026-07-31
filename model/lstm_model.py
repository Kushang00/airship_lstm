"""
lstm_model.py — Encoder-decoder LSTM for 4 s airship trajectory prediction.

Architecture
------------
  Input:  (batch, 40, 18)   — 2 s of 18-feature normalized history
  Output: (batch, 80,  3)   — 4 s of Δx,Δy,Δz residuals in metres

  LSTM(128)                  encoder layer 1
  Dropout(0.2)
  LSTM(128, return_seq=False) encoder layer 2 → context vector (batch, 128)
  repeat context 80×
  LSTM(64, return_seq=True)  decoder
  Linear(3)                  output head — NO activation (linear residuals)

Loss
----
  Primary: MSE on Δx,Δy,Δz residuals
  Optional physics penalty: penalize predicted velocity > ASP_XY_VEL_MAX = 1.0 m/s

Usage
-----
  from model.lstm_model import AirshipLSTM, physics_penalty

  model = AirshipLSTM(n_features=18, in_len=40, out_len=80)
  y_pred = model(X_batch)    # (batch, 80, 3)
"""

import torch
import torch.nn as nn


class AirshipLSTM(nn.Module):
    """
    Encoder-decoder LSTM for airship trajectory prediction.

    Parameters
    ----------
    n_features   : number of input features (18 for Design A, 15 for Design B)
    in_len       : input sequence length (40 = 2 s at 20 Hz)
    out_len      : output sequence length (80 = 4 s at 20 Hz)
    enc_hidden   : encoder LSTM hidden size
    dec_hidden   : decoder LSTM hidden size
    dropout      : dropout probability between encoder layers
    """

    def __init__(
        self,
        n_features: int = 18,
        in_len: int = 40,
        out_len: int = 80,
        enc_hidden: int = 128,
        dec_hidden: int = 64,
        dropout: float = 0.2,
    ) -> None:
        super().__init__()
        self.out_len = out_len

        # Encoder
        self.enc1 = nn.LSTM(n_features, enc_hidden,
                            batch_first=True, dropout=0.0)
        self.drop = nn.Dropout(dropout)
        self.enc2 = nn.LSTM(enc_hidden, enc_hidden,
                            batch_first=True, dropout=0.0)

        # Decoder
        self.dec  = nn.LSTM(enc_hidden, dec_hidden,
                            batch_first=True, dropout=0.0)

        # Output head — linear, no activation
        self.head = nn.Linear(dec_hidden, 3)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        """
        Parameters
        ----------
        x : (batch, in_len, n_features)

        Returns
        -------
        y_pred : (batch, out_len, 3)   — Δx,Δy,Δz residuals in metres
        """
        # Encode
        out1, _     = self.enc1(x)                        # (B, T, enc_hidden)
        out1        = self.drop(out1)
        _, (h_n, _) = self.enc2(out1)                     # h_n: (1, B, enc_hidden)
        context     = h_n.squeeze(0)                      # (B, enc_hidden)

        # Expand context to decoder input sequence
        dec_in = context.unsqueeze(1).expand(-1, self.out_len, -1)  # (B, 80, enc_hidden)

        # Decode
        dec_out, _ = self.dec(dec_in)                     # (B, 80, dec_hidden)
        y_pred     = self.head(dec_out)                   # (B, 80, 3)
        return y_pred


# ---------------------------------------------------------------------------
# Physics-informed penalty
# ---------------------------------------------------------------------------

def physics_penalty(
    y_pred: torch.Tensor,
    dt: float = 0.05,
    v_max: float = 1.0,
    weight: float = 0.1,
) -> torch.Tensor:
    """
    Penalize predicted velocity exceeding airship physical limit.

    Instantaneous velocity at step t = (y_pred[:,t,:] - y_pred[:,t-1,:]) / dt

    Parameters
    ----------
    y_pred  : (batch, out_len, 3) — Δx,Δy,Δz residuals
    dt      : timestep in seconds (0.05 s at 20 Hz)
    v_max   : max plausible speed in m/s (ASP_XY_VEL_MAX = 1.0)
    weight  : loss weight for this penalty term

    Returns
    -------
    scalar penalty tensor
    """
    # Finite difference velocity from residuals
    vel = (y_pred[:, 1:, :] - y_pred[:, :-1, :]) / dt   # (B, out_len-1, 3)
    speed = vel.norm(dim=-1)                              # (B, out_len-1)
    excess = torch.clamp(speed - v_max, min=0.0)
    return weight * excess.mean()
