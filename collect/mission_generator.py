"""
mission_generator.py — Pure-math waypoint and trajectory generation.

NO MAVSDK / ROS2 / MAVLink imports.  This file can be imported and unit-tested
on any machine, even one without PX4 installed.

Contents
--------
CONSTRAINTS          : safety bounds derived from airship physical limits
safe_random_waypoints: Option B — seeded random waypoints (polar RNG)
sp_line              : Option A — linear parametric setpoint
sp_circle            : Option A — circular parametric setpoint
sp_figure8           : Option A — Lissajous figure-8 setpoint
sp_spiral            : Option A — helical climb setpoint
sp_rectangle         : Option A — rectangular lap setpoint

Seeding convention
------------------
  seed = trial_id * 1000
  trial 0  → seed 0,  trial 1 → seed 1000,  trial 47 → seed 47000
  Same trial_id always reproduces the exact same waypoint list.
"""

import math
import numpy as np
from typing import List, Tuple

# ---------------------------------------------------------------------------
# Safety constraints — derived from logged firmware parameters
# ---------------------------------------------------------------------------

CONSTRAINTS = {
    # Minimum leg length: at 0.5 m/s this takes ~20 s, covering the full
    # acceleration → cruise → deceleration sequence needed for LSTM training.
    "min_leg_xy_m":          10.0,

    # Maximum leg length: prevents drifting outside Gazebo world boundaries.
    "max_leg_xy_m":          20.0,

    # Altitude change capped per leg so the vertical axis never saturates
    # for the entire leg (ASP_Z_VEL_MAX_DN = 0.5 m/s → 3 m in ~6 s is fine).
    "max_dz_per_leg":         3.0,

    # Direction diversity — minimum turn between consecutive legs.
    # Prevents two successive legs from being near-parallel (which looks like
    # one long straight line to the LSTM and wastes a waypoint slot).
    "min_heading_change_deg": 45.0,

    # Maximum heading change — prevents near-U-turns. The airship must
    # near-stop and reverse, creating very slow data. Still valid but rare.
    "max_heading_change_deg": 130.0,

    # Horizontal speed range matching ASP_XY_VEL_MAX = 1.0 m/s.
    "speed_range":       (0.3, 1.0),

    # Operating altitude band: 5–12 m AGL in NED (negative = above ground).
    "altitude_ned":    (-5.0, -12.0),
}


# ---------------------------------------------------------------------------
# Option B — Random waypoints
# ---------------------------------------------------------------------------

def safe_random_waypoints(
    n: int = 5,
    trial_id: int = 0,
) -> List[Tuple[float, float, float, float]]:
    """
    Generate n safe random waypoints for one training trial.

    Uses polar sampling (bearing + distance from previous waypoint) so the
    minimum-distance constraint is a trivial scalar check rather than a
    post-draw Euclidean test.

    Parameters
    ----------
    n        : number of waypoints to generate (excluding start)
    trial_id : integer trial index; seed = trial_id * 1000

    Returns
    -------
    List of (x, y, z, speed) tuples in NED metres.
    The first element is always the start at (0, 0, -8, 0.5).

    Rejection sampling: up to 500 attempts per waypoint.  If all attempts
    fail (extremely unlikely with typical constraints), the previous waypoint
    is repeated and a warning is printed.
    """
    rng = np.random.default_rng(trial_id * 1000)
    waypoints: List[Tuple[float, float, float, float]] = [(0.0, 0.0, -8.0, 0.5)]

    for _ in range(n):
        accepted = False
        for _ in range(500):
            prev_x, prev_y, prev_z, _ = waypoints[-1]

            # Sample in polar coordinates from the previous waypoint.
            bearing = rng.uniform(0.0, 2.0 * math.pi)
            dist    = rng.uniform(CONSTRAINTS["min_leg_xy_m"],
                                  CONSTRAINTS["max_leg_xy_m"])
            dz      = rng.uniform(-CONSTRAINTS["max_dz_per_leg"],
                                   CONSTRAINTS["max_dz_per_leg"])

            nx  = prev_x + dist * math.cos(bearing)
            ny  = prev_y + dist * math.sin(bearing)
            nz  = float(np.clip(prev_z + dz,
                                CONSTRAINTS["altitude_ned"][0],
                                CONSTRAINTS["altitude_ned"][1]))
            spd = float(rng.uniform(*CONSTRAINTS["speed_range"]))

            # Direction diversity check (requires ≥2 previous waypoints).
            if len(waypoints) >= 2:
                px, py   = waypoints[-2][0], waypoints[-2][1]
                hdg_prev = math.atan2(prev_y - py, prev_x - px)
                hdg_new  = math.atan2(ny - prev_y, nx - prev_x)
                delta_deg = abs(math.degrees(
                    math.atan2(math.sin(hdg_new - hdg_prev),
                               math.cos(hdg_new - hdg_prev))))
                if delta_deg < CONSTRAINTS["min_heading_change_deg"]:
                    continue   # too similar to previous heading — resample
                if delta_deg > CONSTRAINTS["max_heading_change_deg"]:
                    continue   # near-U-turn — resample

            waypoints.append((nx, ny, nz, spd))
            accepted = True
            break

        if not accepted:
            print(f"[mission_generator] WARNING: could not place waypoint "
                  f"{len(waypoints)} after 500 attempts; repeating previous.")
            waypoints.append(waypoints[-1])

    return waypoints


def waypoint_leg_info(waypoints: List[Tuple[float, float, float, float]]) -> None:
    """Print a human-readable summary of legs for debugging."""
    for i in range(1, len(waypoints)):
        x0, y0, z0, _ = waypoints[i - 1]
        x1, y1, z1, spd = waypoints[i]
        dxy = math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2)
        hdg = math.degrees(math.atan2(y1 - y0, x1 - x0))
        est_s = dxy / spd
        print(f"  Leg {i}: ({x0:.1f},{y0:.1f},{z0:.1f}) → "
              f"({x1:.1f},{y1:.1f},{z1:.1f})  "
              f"dxy={dxy:.1f}m  hdg={hdg:.0f}°  spd={spd:.2f}m/s  "
              f"~{est_s:.0f}s")


# ---------------------------------------------------------------------------
# Option A — Parametric trajectory equations
# All functions return (x_sp, y_sp, z_sp) at time t.
# Advance t by 0.05 s (20 Hz) each step — do NOT use goal-radius check.
# ---------------------------------------------------------------------------

def sp_line(
    t: float,
    x0: float, y0: float, z0: float,
    heading_deg: float,
    speed: float,
    length: float,
) -> Tuple[float, float, float]:
    """Straight line from (x0,y0,z0) at given heading, speed, length."""
    d    = math.radians(heading_deg)
    dist = min(speed * t, length)
    return x0 + dist * math.cos(d), y0 + dist * math.sin(d), z0


def sp_circle(
    t: float,
    cx: float, cy: float, z: float,
    radius: float,
    omega: float,
    clockwise: bool = True,
) -> Tuple[float, float, float]:
    """
    Horizontal circle centred at (cx, cy, z).

    omega : angular velocity in rad/s
            to keep tangential speed v: omega = v / radius
            e.g. v=0.6 m/s, r=5 m → omega = 0.12 rad/s
    """
    sign = -1.0 if clockwise else 1.0
    return (cx + radius * math.cos(sign * omega * t),
            cy + radius * math.sin(sign * omega * t),
            z)


def sp_figure8(
    t: float,
    cx: float, cy: float, z: float,
    A: float, B: float,
    omega: float,
) -> Tuple[float, float, float]:
    """Lissajous figure-8 (x:y frequency 1:2)."""
    return (cx + A * math.sin(omega * t),
            cy + B * math.sin(2.0 * omega * t),
            z)


def sp_spiral(
    t: float,
    cx: float, cy: float, z0: float,
    radius: float,
    omega: float,
    vz_climb: float,
    clockwise: bool = True,
) -> Tuple[float, float, float]:
    """
    Horizontal circle with simultaneous vertical climb.

    vz_climb : upward speed in m/s (positive = ascending in NED = decreasing z)
    """
    x, y, _ = sp_circle(t, cx, cy, z0, radius, omega, clockwise)
    z = z0 - vz_climb * t   # NED: subtract to climb
    z = float(np.clip(z, CONSTRAINTS["altitude_ned"][0],
                      CONSTRAINTS["altitude_ned"][1]))
    return x, y, z


def sp_rectangle(
    t: float,
    corners: List[Tuple[float, float, float]],
    speed: float,
) -> Tuple[float, float, float]:
    """
    Linear interpolation along a rectangular (or arbitrary polygon) path.

    corners : list of (x, y, z) vertex positions
    speed   : constant speed along each edge in m/s
    """
    legs = [
        np.linalg.norm(np.array(corners[i + 1]) - np.array(corners[i])) / speed
        for i in range(len(corners) - 1)
    ]
    cumulative = np.cumsum([0.0] + legs)
    idx = int(np.searchsorted(cumulative, t, side="right")) - 1
    idx = int(np.clip(idx, 0, len(legs) - 1))
    frac = (t - cumulative[idx]) / legs[idx]
    p0 = np.array(corners[idx])
    p1 = np.array(corners[idx + 1])
    pos = p0 + frac * (p1 - p0)
    return float(pos[0]), float(pos[1]), float(pos[2])


# ---------------------------------------------------------------------------
# Parameter randomisation helpers
# ---------------------------------------------------------------------------

def random_circle_params(trial_id: int) -> dict:
    """
    Sample a random circle configuration consistent with ASP_XY_VEL_MAX = 1.0.

    Keeps tangential speed v = omega * radius within (0.3, 1.0) m/s.
    """
    rng = np.random.default_rng(trial_id * 1000 + 1)
    radius    = float(rng.uniform(3.0, 12.0))
    v_tang    = float(rng.uniform(0.3, min(1.0, 1.0)))
    omega     = v_tang / radius
    clockwise = bool(rng.integers(0, 2))
    altitude  = float(rng.uniform(CONSTRAINTS["altitude_ned"][1],
                                  CONSTRAINTS["altitude_ned"][0]))
    return dict(radius=radius, omega=omega, clockwise=clockwise, altitude=altitude)


def random_line_params(trial_id: int) -> dict:
    """Sample a random straight-line configuration."""
    rng = np.random.default_rng(trial_id * 1000 + 2)
    return dict(
        heading_deg = float(rng.uniform(0.0, 360.0)),
        speed       = float(rng.uniform(0.3, 1.0)),
        length      = float(rng.uniform(8.0, 25.0)),
    )
