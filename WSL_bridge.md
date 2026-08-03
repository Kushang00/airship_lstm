# WSL USB Serial Bridge for PX4 (Windows COM Port → WSL `/dev/ttyUSB0`)

## Overview

This project exposes a Windows USB serial device (for example PX4 flight controller on `COM4`) inside WSL as a Linux serial device.

The solution does **not** use USB passthrough or `usbipd`. Instead, it creates a TCP serial bridge:

* Windows handles the real USB COM port.
* Python reads/writes the Windows COM port.
* TCP transports the serial data.
* `socat` creates a virtual Linux serial device inside WSL.

---

# Architecture

```
                  USB
                   |
                   |
              +----------+
              |   PX4    |
              +----------+
                   |
                   |
              Windows COM4
                   |
                   |
        +---------------------+
        | Python Serial Bridge |
        |  pyserial + socket   |
        +---------------------+
                   |
                   |
              TCP Port 7000
                   |
                   |
        +---------------------+
        |        WSL          |
        |                     |
        | socat TCP Listener  |
        +---------------------+
                   |
                   |
              /dev/pts/X
                   |
                   |
            ~/ttyUSB0
                   |
                   |
       Linux tools / MAVSDK /
       pymavlink / ROS / etc.
```

---

# Why this approach was needed

## Problem

Windows detected the PX4 device:

```
COM4
115200 baud
```

but WSL did not expose the USB serial device.

Inside WSL:

```bash
ls /dev/tty*
```

showed:

```
/dev/ttyS0
/dev/ttyS1
...
/dev/ttyS7
```

These are virtual UART devices, not the USB PX4 device.

---

# Why not USB passthrough?

The normal WSL USB solution is `usbipd`.

However:

* It requires Windows installation.
* It usually requires administrator access.
* Kernel tools must match the WSL kernel.

Example issue:

```
usbipd not found for kernel 6.6.87.2-microsoft
```

Therefore a TCP serial bridge was used.

---

# Final Data Flow

```
          PX4 USB
             |
             |
        Windows COM4
             |
             |
    Python serial_bridge.py
             |
             |
       TCP connection
             |
             |
    WSL socat TCP listener
             |
             |
       Virtual PTY
             |
             |
       ~/ttyUSB0
```

---

# Requirements

## Windows

Python 3

Install:

```powershell
pip install pyserial
```

---

## WSL

Install socat:

```bash
sudo apt update
sudo apt install socat
```

---

# Step 1 - Find Windows COM Port

Open CMD:

```cmd
mode
```

Example:

```
Status for device COM4:

Baud: 115200
Parity: None
Data Bits: 8
Stop Bits: 1
```

This confirms the PX4 serial port.

---

# Step 2 - WSL IP Address

Inside WSL:

```bash
hostname -I
```

Example:

```
172.25.31.142
```

This address is used by Windows to connect.

---

# Step 3 - Start WSL TCP Serial Device

In WSL:

```bash
socat -d -d PTY,link=$HOME/ttyUSB0,raw TCP-LISTEN:7000,reuseaddr
```

Expected:

```
PTY is /dev/pts/2
listening on AF=2 0.0.0.0:7000
```

Leave this terminal running.

---

# Step 4 - Start Windows Python Bridge

Create:

```
serial_bridge.py
```

Code:

```python
import serial
import socket
import threading
import time


COM_PORT = "COM4"
BAUD = 115200
TCP_PORT = 7000


def serial_to_tcp(ser, conn):
    while True:
        try:
            data = ser.read(1024)
            if data:
                conn.sendall(data)
        except Exception as e:
            print("Serial->TCP error:", e)
            break


def tcp_to_serial(ser, conn):
    while True:
        try:
            data = conn.recv(1024)

            if not data:
                break

            ser.write(data)

        except Exception as e:
            print("TCP->Serial error:", e)
            break



# Open Windows COM port

ser = serial.Serial(
    port=COM_PORT,
    baudrate=BAUD,
    timeout=0.1
)

print(
    f"Opened {COM_PORT} at {BAUD}"
)



# Connect to WSL

WSL_IP = "172.25.31.142"

sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_STREAM
)

print("Connecting to WSL...")

sock.connect(
    (WSL_IP, TCP_PORT)
)


conn = sock

print("Connected to WSL")



threading.Thread(
    target=serial_to_tcp,
    args=(ser, conn),
    daemon=True
).start()


threading.Thread(
    target=tcp_to_serial,
    args=(ser, conn),
    daemon=True
).start()



while True:
    time.sleep(1)
```

Run:

```powershell
python serial_bridge.py
```

Expected:

```
Opened COM4 at 115200
Connecting to WSL...
Connected to WSL
```

---

# Step 5 - Verify Linux Serial Device

Inside WSL:

```bash
ls -l ~/ttyUSB0
```

Example:

```
/home/ac02/ttyUSB0 -> /dev/pts/2
```

The virtual serial device is now available.

---

# Testing Serial Communication

## Using miniterm

```bash
python3 -m serial.tools.miniterm ~/ttyUSB0 115200
```

Exit:

```
Ctrl + ]
```

then:

```
q
```

---

## Using picocom

Install:

```bash
sudo apt install picocom
```

Run:

```bash
picocom -b 115200 ~/ttyUSB0
```

Exit:

```
Ctrl+A
Ctrl+X
```

---

# Troubleshooting

## Problem: socat waits forever

Example:

```
opening connection to AF=2 172.25.x.x:7000
```

Cause:

Windows was trying to listen and WSL was trying to connect.

Solution:

Use the reverse connection:

```
Windows Python ---> WSL socat listener
```

---

## Problem: ping Windows from WSL fails

Example:

```bash
ping 172.25.16.1
```

No response.

This is not always a problem.

Windows Hyper-V firewall can block ICMP.

The real test is:

```bash
nc -vz <Windows_IP> 7000
```

---

## Problem: `/dev/ttyS0` works but PX4 is not visible

Example:

```bash
python3 -m serial.tools.miniterm /dev/ttyS0 115200
```

This is not PX4.

WSL `/dev/ttyS*` devices are virtual UARTs.

Use:

```bash
~/ttyUSB0
```

---

# Current Working Configuration

| Component           | Value             |
| ------------------- | ----------------- |
| PX4 Windows port    | COM4              |
| Baud rate           | 115200            |
| TCP port            | 7000              |
| WSL IP              | 172.25.31.142     |
| Linux serial device | ~/ttyUSB0         |
| Transport           | TCP serial bridge |

---

# Next Steps

After the serial bridge works, the next layer can be added:

```
~/ttyUSB0
     |
     |
MAVLink Router
     |
     |
MAVSDK / pymavlink / ROS2 / QGroundControl
```

This provides PX4 access from Linux tools running inside WSL while the USB device remains attached to Windows.

```
```
