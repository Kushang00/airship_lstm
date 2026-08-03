# `serial_link.py` — Serial ↔ UDP Fan-Out

Sole opener of a USB / WSL PTY serial device so MAVSDK and pymavlink can both
talk to PX4 without double-opening the port.

Started only when `airship_logger` is given `--serial`.  SITL UDP defaults are
unchanged when the flag is omitted.

See also: [`WSL_bridge.md`](../../WSL_bridge.md) (Windows COM → WSL `~/ttyUSB0`).

---

## Why this file exists

MAVSDK (`udpin://0.0.0.0:14540`) and pymavlink (`udpin:0.0.0.0:14550`) each need
their own MAVLink endpoint.  A serial/PTY path (`~/ttyUSB0`, `/dev/ttyUSB0`, …)
allows **only one** opener.  Opening it twice fails with:

```
SerialException: device reports readiness to read but returned no data
(device disconnected or multiple access on port?)
```

`SerialUdpLink` owns the serial device once, then fans MAVLink bytes out to the
same local UDP ports the collector already uses for SITL.

---

## Data flow

```
PX4 USB (Windows COM4)
        │
        ▼
Windows serial_bridge.py  ──TCP:7000──►  WSL socat ──►  ~/ttyUSB0  (PTY)
                                                           │
                                                           ▼
                                              collect.serial_link.SerialUdpLink
                                              (sole opener of the PTY)
                                                           │
                          ┌────────────────────────────────┼────────────────┐
                          ▼                                ▼                │
                 udpout → 127.0.0.1:14540          udpout → 127.0.0.1:14550 │
                          │                                │                │
                          ▼                                ▼                │
              MAVSDK System (udpin)              pymavlink (udpin)          │
                          │                                │                │
                          └──────── UDP replies ───────────┴────────────────┘
                                    (written back to serial)
```

---

## Code structure

```
serial_link.py
│
├── DEFAULT_UDP_TARGETS
│     ("127.0.0.1", 14540)   # MAVSDK listen port
│     ("127.0.0.1", 14550)   # pymavlink listen port
│
└── SerialUdpLink
      ├── __init__(serial_path, baud=115200, udp_targets=..., heartbeat_timeout_s=10)
      ├── start()   open serial once, wait heartbeat, spawn fan-out threads
      ├── stop()    stop threads, close UDP + serial
      ├── __enter__ / __exit__   context-manager wrappers
      │
      └── workers (daemon threads)
            ├── _serial_to_udp()   vehicle → both UDP targets
            ├── _udp_to_serial()   GCS replies → vehicle
            └── _stats_loop()      print rates every 5 s
```

---

## API

| Method / attr | Meaning |
|---------------|---------|
| `SerialUdpLink(path, baud=115200)` | Build link; does not open yet |
| `.start()` | Open PTY, wait for PX4 heartbeat, start threads; returns `self` |
| `.stop()` | Join threads, close sockets/serial |
| `DEFAULT_UDP_TARGETS` | `(("127.0.0.1", 14540), ("127.0.0.1", 14550))` |

Heartbeat probe uses pymavlink once, then reuses the same `.port` for raw I/O
so the device is never opened twice.

---

## How `airship_logger` uses it

```python
# Only when --serial is passed:
serial_link = SerialUdpLink(serial_dev, baud=args.baud)
serial_link.start()
try:
    asyncio.run(fx.run(
        ...,
        mavsdk_conn=fx.MAVSDK_CONNECTION,          # still udpin://0.0.0.0:14540
        mavlink_conns=(fx.MAVLINK_CONNECTION_FALLBACK,),  # udpin:0.0.0.0:14550
    ))
finally:
    serial_link.stop()
```

pymavlink is pointed at **14550 only** in serial mode so it does not waste 5 s
trying the primary `udp:127.0.0.1:14540` string (that address is MAVSDK’s bind).

---

## Usage

Prerequisites (see `WSL_bridge.md`):

1. WSL: `socat … PTY,link=$HOME/ttyUSB0 … TCP-LISTEN:7000`
2. Windows: `python serial_bridge.py` connected to that WSL IP
3. Confirm: `ls -l ~/ttyUSB0`

Log-only test (do not arm):

```bash
cd ~/airship_lstm
python3 -m collect.airship_logger \
  --trial-id 1 \
  --serial ~/ttyUSB0 \
  --baud 115200 \
  --no-fly \
  --no-ros2
```

| Flag | Role |
|------|------|
| `--serial PATH` | Enable fan-out; path may use `~` |
| `--baud N` | Baud rate (default **115200**) |
| `--no-ros2` | Required for USB — no uXRCE-DDS on this link |
| `--no-fly` | Connect + log only; never arm |

Without `--serial`, behaviour is identical to the original SITL UDP path.

---

## Log header

When `--serial` is set, the raw `.txt` header gains one extra line:

```
# serial=/home/ac02/ttyUSB0 baud=115200
```

---

## Troubleshooting

| Symptom | Likely cause |
|---------|--------------|
| `No MAVLink heartbeat on …` | socat / Windows bridge down, wrong baud, FC unpowered |
| `multiple access on port` | Another process (miniterm, old bridge) still holds `~/ttyUSB0` |
| MAVSDK never connects | Fan-out not running, or port 14540 already bound |
| `User callback queue slow` | High serial rate; noisy but usually non-fatal |
| No ROS2 lines in log | Expected on USB — pass `--no-ros2` |

---

## Dependencies

- `pyserial`
- `pymavlink`

No ROS2 dependency.

---

## cursor_changes

This module and README were **added** in the Cursor session (2026-08-03) that
wired USB/WSL serial collection into `airship_logger`:

- New file: `collect/serial_link.py` (`SerialUdpLink`)
- Wired from `airship_logger` via `--serial` / `--baud`
- Companion bridge docs: repo-root `WSL_bridge.md`
- Related code overrides: `flight_executor.MAVSDK_CONNECTION`,
  `connect_mavlink(conn_strs=…)`, `run(mavsdk_conn=…, mavlink_conns=…)`

No further edits beyond the initial implementation in that session.

