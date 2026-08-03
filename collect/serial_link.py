"""
serial_link.py — Exclusive serial↔UDP fan-out for USB / WSL PTY links.

Problem
-------
MAVSDK and pymavlink both need a MAVLink endpoint.  A serial/PTY device
(`/dev/ttyUSB0`, `~/ttyUSB0`, …) can have only one opener.  Opening it twice
causes "device disconnected or multiple access on port".

Solution
--------
This module is the sole opener of the serial device.  It:
  1. Reads MAVLink bytes from the serial port
  2. Forwards them to local UDP ports where MAVSDK (14540) and pymavlink
     (14550) listen — matching the existing SITL defaults
  3. Forwards GCS→vehicle UDP replies back onto the serial port

Used only when airship_logger is started with --serial.  SITL UDP defaults
are unchanged when --serial is omitted.

Usage (via airship_logger)
--------------------------
  python -m collect.airship_logger --trial-id 1 --serial ~/ttyUSB0 --no-fly --no-ros2
"""

from __future__ import annotations

import socket
import threading
import time
from typing import Optional, Sequence, Tuple

import serial
from pymavlink import mavutil

# Destinations match flight_executor SITL defaults:
#   MAVSDK listens:         udpin://0.0.0.0:14540
#   pymavlink fallback:     udpin:0.0.0.0:14550
DEFAULT_UDP_TARGETS: Tuple[Tuple[str, int], ...] = (
    ("127.0.0.1", 14540),
    ("127.0.0.1", 14550),
)


class SerialUdpLink:
    """
    Own the serial port; fan vehicle traffic out to local UDP listeners and
    write UDP replies back to the vehicle.
    """

    def __init__(
            self,
            serial_path: str,
            baud: int = 115200,
            udp_targets: Sequence[Tuple[str, int]] = DEFAULT_UDP_TARGETS,
            heartbeat_timeout_s: float = 10.0,
    ) -> None:
        self.serial_path = serial_path
        self.baud = baud
        self.udp_targets = tuple(udp_targets)
        self.heartbeat_timeout_s = heartbeat_timeout_s

        self._mav = None                 # keeps pymavlink handle alive (owns port)
        self._ser: Optional[serial.Serial] = None
        self._udp: Optional[socket.socket] = None
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._tx_count = 0               # vehicle → UDP packets
        self._rx_count = 0               # UDP → vehicle packets
        self._lock = threading.Lock()

    # ── lifecycle ─────────────────────────────────────────────────────────

    def start(self) -> "SerialUdpLink":
        """Open serial (once), wait for a PX4 heartbeat, then start fan-out."""
        print(f"SerialUdpLink: opening {self.serial_path} @ {self.baud}")

        # Single opener — pymavlink wraps pyserial; we reuse .port for raw I/O
        self._mav = mavutil.mavlink_connection(
            f"{self.serial_path},{self.baud}",
            autoreconnect=False,
        )
        hb = self._mav.wait_heartbeat(timeout=self.heartbeat_timeout_s)
        if hb is None:
            try:
                self._mav.close()
            except Exception:
                pass
            self._mav = None
            raise TimeoutError(
                f"No MAVLink heartbeat on {self.serial_path} "
                f"within {self.heartbeat_timeout_s:.0f}s")

        self._ser = self._mav.port
        if self._ser is None:
            raise RuntimeError("pymavlink opened connection but .port is None")

        # Non-blocking-ish reads for the fan-out loop
        try:
            self._ser.timeout = 0.05
        except Exception:
            pass

        print(f"SerialUdpLink: heartbeat sys={self._mav.target_system} "
              f"comp={self._mav.target_component}")

        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._udp.bind(("0.0.0.0", 0))    # ephemeral; GCS replies come here
        self._udp.settimeout(0.2)
        local = self._udp.getsockname()
        print(f"SerialUdpLink: UDP fan-out from {local} → {self.udp_targets}")

        self._stop.clear()
        for target, name in (
                (self._serial_to_udp, "serial→udp"),
                (self._udp_to_serial, "udp→serial"),
                (self._stats_loop, "serial-link-stats"),
        ):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)

        # Brief settle so mavsdk_server / pymavlink can bind before we spam
        time.sleep(0.3)
        print("SerialUdpLink: running")
        return self

    def stop(self) -> None:
        """Stop threads and close sockets/serial."""
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2.0)
        self._threads.clear()

        if self._udp is not None:
            try:
                self._udp.close()
            except OSError:
                pass
            self._udp = None

        # Closing the mavutil handle closes the underlying serial port
        if self._mav is not None:
            try:
                self._mav.close()
            except Exception:
                pass
            self._mav = None
            self._ser = None
        elif self._ser is not None:
            try:
                self._ser.close()
            except OSError:
                pass
            self._ser = None

        print(f"SerialUdpLink: stopped  "
              f"(last window vehicle→udp={self._tx_count}  "
              f"udp→vehicle={self._rx_count})")

    def __enter__(self) -> "SerialUdpLink":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ── workers ───────────────────────────────────────────────────────────

    def _serial_to_udp(self) -> None:
        assert self._ser is not None and self._udp is not None
        while not self._stop.is_set():
            try:
                data = self._ser.read(1024)
            except serial.SerialException as exc:
                print(f"SerialUdpLink serial→udp error: {exc}")
                self._stop.set()
                break
            if not data:
                continue
            for host, port in self.udp_targets:
                try:
                    self._udp.sendto(data, (host, port))
                except OSError:
                    pass
            with self._lock:
                self._tx_count += 1

    def _udp_to_serial(self) -> None:
        assert self._ser is not None and self._udp is not None
        while not self._stop.is_set():
            try:
                data, _addr = self._udp.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                if not self._stop.is_set():
                    print("SerialUdpLink udp→serial socket closed")
                break
            if not data:
                continue
            try:
                self._ser.write(data)
            except serial.SerialException as exc:
                print(f"SerialUdpLink udp→serial write error: {exc}")
                self._stop.set()
                break
            with self._lock:
                self._rx_count += 1

    def _stats_loop(self) -> None:
        while not self._stop.wait(5.0):
            with self._lock:
                tx, rx = self._tx_count, self._rx_count
                self._tx_count = 0
                self._rx_count = 0
            print(f"  serial_link stats: vehicle→udp={tx}  udp→vehicle={rx}")
