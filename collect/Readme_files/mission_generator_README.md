# `mission_generator.py` — Waypoint & Trajectory Generation

**Pure math only. No MAVSDK / ROS2 / pymavlink imports.**  
Can be imported and run on any machine, even without PX4 or Gazebo installed.

---

## Role in the pipeline

```
airship_logger.py
       │
       ├── calls mission_generator.safe_random_waypoints()
       │           or random_circle_params() / random_line_params()
       │
       └── returns a list of (x, y, z, speed) NED offsets
                    ↓
           airship_logger._build_waypoints()
                    converts to PositionNedYaw list
                    ↓
           flight_executor.run(waypoints)
                    executes in SITL
```

`mission_generator` never knows about the drone.  It only produces numbers.

---

## Two design philosophies inside the file

| | Option B — Random waypoints | Option A — Parametric streaming |
|---|---|---|
| **Functions** | `safe_random_waypoints()` | `sp_line()`, `sp_circle()`, `sp_figure8()`, `sp_spiral()`, `sp_rectangle()` |
| **Parameter helpers** | *(none — shape is fully random)* | `random_circle_params()`, `random_line_params()` |
| **How `airship_logger` uses it** | `--mission-type randwp`: calls `safe_random_waypoints(n, trial_id)`, gets N goal positions, flies to each with `wait_for_waypoint_reached()` | `--mission-type circle/line/spiral`: calls `random_circle_params()` or `random_line_params()` to get shape parameters, then **computes 4–5 sparse cardinal points** from those parameters and flies to them as goal positions — the `sp_*` streaming functions themselves are **not called** |
| **What `sp_*` are for** | — | Future continuous-setpoint mode: `flight_executor` would call `sp_circle(t, ...)` at every 20 Hz tick and stream the result as a moving setpoint, instead of snapping to fixed goal positions |
| **Why Option B is better for LSTM** | Every trial has a unique random layout → diverse dynamics | Sparse cardinal points approximate a circle shape but the airship takes straight-line paths between them, not a true arc — the parametric streaming mode would produce proper curved dynamics |

---

## Safety constraints (`CONSTRAINTS` dict)

Every constraint is derived from a logged PX4 firmware parameter.

```
CONSTRAINTS = {
    "min_leg_xy_m"          :  10.0 m
    "max_leg_xy_m"          :  20.0 m
    "max_dz_per_leg"        :   3.0 m
    "min_heading_change_deg":  45.0°
    "max_heading_change_deg": 130.0°
    "speed_range"           : (0.3, 1.0) m/s
    "altitude_ned"          : (-5.0, -12.0) m   [NED: negative = above ground]
}
```

### Why each bound exists

```
min_leg_xy_m = 10 m
    At minimum speed 0.3 m/s → leg takes at least 33 s.
    Full acc → cruise → decel sequence fits within the leg.
    LSTM needs this transient — a 2 m leg is just noise.

max_leg_xy_m = 20 m
    Gazebo default world is 40×40 m.
    After 5 legs of 20 m the airship can reach ±50 m from origin.
    Cap at 20 m keeps the flight inside the world boundary.

max_dz_per_leg = 3 m
    ASP_Z_VEL_MAX_DN = 0.5 m/s (descend), ASP_Z_VEL_MAX_UP = 1.0 m/s.
    3 m descent at 0.5 m/s = 6 s — controllable within a 33+ s leg.
    Larger dz means the vertical axis is saturated for most of the leg.

min_heading_change_deg = 45°
    Prevents two consecutive legs that are nearly parallel.
    A near-parallel pair looks like one long straight line to the LSTM.
    The constraint forces the model to see genuine turns.

max_heading_change_deg = 130°
    Prevents near-U-turns (>130°).
    A U-turn forces the airship to near-stop and reverse.
    Valid data but slow and rare — too many U-turns biases the dataset
    toward low-speed reversal dynamics.

speed_range = (0.3, 1.0) m/s
    Matches ASP_XY_VEL_MAX = 1.0 m/s.
    0.3 m/s lower bound: below this, position control oscillations
    dominate over meaningful forward dynamics.

altitude_ned = (-5, -12) m
    5 m AGL minimum: rotor ground effect and sensor noise below 5 m.
    12 m AGL maximum: Gazebo world height and visual tracking range.
```

---

## `safe_random_waypoints()` — how one trial is built

### Big picture

```mermaid
flowchart TD
    A["seed = trial_id × 1000\nrng = numpy.default_rng(seed)"]
    A --> B["Start list:\n[(0.0, 0.0, −8.0, 0.5)]\n(hover origin, arm position)"]
    B --> C{Need more WPs?\ni < n}
    C -- yes --> D["Sample candidate\nbearing ~ U(0, 2π)\ndist   ~ U(10, 20) m\ndz     ~ U(−3, +3) m\nspeed  ~ U(0.3, 1.0)"]
    D --> E["Compute candidate position\nnx = prev_x + dist·cos(bearing)\nny = prev_y + dist·sin(bearing)\nnz = clip(prev_z + dz, −12, −5)"]
    E --> F{First leg?\n(list length < 2)}
    F -- yes --> G[Accept immediately\nno direction check needed]
    F -- no --> H["Compute heading change\nδ = |new_heading − prev_heading|"]
    H --> I{45° ≤ δ ≤ 130°?}
    I -- no --> J["Reject\nattempt < 500?"]
    J -- yes --> D
    J -- no --> K["WARNING: repeat\nprevious WP"]
    I -- yes --> G
    G --> L[Append to list]
    L --> C
    C -- no --> M["Return list of\nn+1 tuples"]
```

### Step by step with actual numbers (trial_id=1, n=3)

```
seed = 1000
rng  = numpy.random.default_rng(1000)

raw[0] = (0.0, 0.0, −8.0, 0.5)   ← fixed start (arm position reference)

── Attempt WP 1 ──────────────────────────────────────────────────────
bearing = rng.uniform(0, 2π)  → say 0.84 rad  (48°, NE direction)
dist    = rng.uniform(10, 20) → say 15.3 m
dz      = rng.uniform(−3, 3)  → say −1.8 m

nx = 0 + 15.3 · cos(0.84) = 10.2 m   (North)
ny = 0 + 15.3 · sin(0.84) = 11.4 m   (East)
nz = clip(−8 + (−1.8), −12, −5) = −9.8 m   (9.8 m AGL)
spd = rng.uniform(0.3, 1.0) → 0.67 m/s

First leg → no direction check.  ACCEPT.
raw[1] = (10.2, 11.4, −9.8, 0.67)

── Attempt WP 2 ──────────────────────────────────────────────────────
bearing = rng.uniform(0, 2π)  → say 2.51 rad  (144°, SE direction)
dist    = rng.uniform(10, 20) → say 12.7 m

nx = 10.2 + 12.7 · cos(2.51) = 0.4 m
ny = 11.4 + 12.7 · sin(2.51) = 20.0 m

Previous heading = atan2(11.4−0, 10.2−0) = 48°
New heading      = atan2(20.0−11.4, 0.4−10.2) = 138°
Δ = |138 − 48| = 90°   →   45° ≤ 90° ≤ 130°  ✓  ACCEPT.

raw[2] = (0.4, 20.0, −8.5, 0.44)

── Attempt WP 3 ──────────────────────────────────────────────────────
bearing → say 3.80 rad  (218°, SW)
...
Previous heading = 138°, New heading = 218°
Δ = |218 − 138| = 80°   ✓  ACCEPT.
```

### What "direction diversity check" actually checks

```
                WP[i-2]
                  │
                  │  prev_heading = atan2(WP[i-1].y − WP[i-2].y,
                  │                       WP[i-1].x − WP[i-2].x)
                  ↓
                WP[i-1]
                  │ ↖ new_heading (candidate)
                  │   ↖
                  │     ↖ candidate WP[i]

δ = |new_heading − prev_heading|   (computed with atan2 to handle wrap)

REJECT if δ < 45°  (too similar — near-parallel legs)
REJECT if δ > 130° (near-U-turn — airship must stop and reverse)
ACCEPT if 45° ≤ δ ≤ 130°
```

The check only activates from WP2 onward (need at least two previous points to define the previous heading).

---

## Seeding and reproducibility

```
trial_id  │  seed   │  always produces
──────────┼─────────┼──────────────────────────────────────────
    0     │       0 │  same 5 WPs forever
    1     │    1000 │  same 5 WPs forever
   47     │   47000 │  same 5 WPs forever
```

**Why multiply by 1000?**  
Leaves gaps in the seed space. Sub-variants of trial 1 can use seeds 1001–1999 without colliding with any default trial seed.

```python
# Same waypoints every time:
safe_random_waypoints(n=5, trial_id=1)

# Different layout, same trial slot (debug use only):
rng = np.random.default_rng(1001)
```

**`random_circle_params` and `random_line_params` use offset seeds:**

```python
random_circle_params(trial_id)  →  seed = trial_id * 1000 + 1
random_line_params(trial_id)    →  seed = trial_id * 1000 + 2
```

The +1 and +2 offsets ensure the shape-parameter RNG and the waypoint RNG draw from completely different streams even for the same trial_id.

---

## Parametric trajectory functions (Option A)

These are **not yet wired into `airship_logger`**. They are designed for a future continuous-setpoint mode where `flight_executor` would stream `sp_*(t)` at 20 Hz instead of using `wait_for_waypoint_reached()`.

### `sp_line(t, x0, y0, z0, heading_deg, speed, length)`

```
Setpoint at time t:

  d    = heading_deg converted to radians
  dist = min(speed · t, length)     ← clamps at end of line

  x_sp = x0 + dist · cos(d)
  y_sp = y0 + dist · sin(d)
  z_sp = z0                          ← constant altitude

NED convention: x=North, y=East, heading 0°=North, 90°=East.

Example: heading=45°, speed=0.8 m/s, length=15 m, x0=y0=0, z0=−8
  t=5  → dist=4.0 m  → (2.83, 2.83, −8)   [NE, 2.83 m each axis]
  t=15 → dist=12.0 m → (8.49, 8.49, −8)
  t=20 → dist=15.0 m → (10.6, 10.6, −8)   [clamped at length]
  t=25 → dist=15.0 m → (10.6, 10.6, −8)   [stays at end]
```

### `sp_circle(t, cx, cy, z, radius, omega, clockwise)`

```
Horizontal circle centred at (cx, cy, z):

  sign = −1 if clockwise, +1 if counter-clockwise
  x_sp = cx + radius · cos(sign · omega · t)
  y_sp = cy + radius · sin(sign · omega · t)
  z_sp = z

  Tangential speed = omega · radius
  To fly at v=0.6 m/s with r=5 m: omega = 0.6/5 = 0.12 rad/s
  One full circle takes 2π/omega = 52.4 s

Example: clockwise, r=8 m, omega=0.1 rad/s, centre=(0,0), z=−9
  t=0   → (8.0,  0.0, −9)   [starts at East point]
  t=16  → (0.0, −8.0, −9)   [quarter circle → South]
  t=31  → (−8.0, 0.0, −9)   [half circle → West]
  t=63  → (8.0,  0.0, −9)   [full circle, back to start]
```

### `sp_figure8(t, cx, cy, z, A, B, omega)`

```
Lissajous curve with x:y frequency ratio 1:2:

  x_sp = cx + A · sin(omega · t)
  y_sp = cy + B · sin(2 · omega · t)
  z_sp = z

  At t=0: starts at (cx, cy) moving in +x direction.
  The path crosses the centre twice per cycle.
  One full figure-8 takes T = 2π/omega seconds.

  A = amplitude in x (North) direction
  B = amplitude in y (East) direction

Example: A=8, B=6, omega=0.1, centre=(0,0), z=−8
  The figure-8 spans ±8 m North and ±6 m East.
  Full period = 62.8 s.
```

### `sp_spiral(t, cx, cy, z0, radius, omega, vz_climb, clockwise)`

```
Circle + simultaneous altitude change:

  (x_sp, y_sp) from sp_circle(t, ...)
  z_sp = z0 − vz_climb · t           ← NED: subtract = climb
         clipped to altitude_ned band

  vz_climb > 0 → ascending spiral (z decreases in NED)
  vz_climb < 0 → descending spiral (z increases in NED)

Example: r=5 m, omega=0.1, vz_climb=0.1 m/s, z0=−5
  At t=0:  z=−5 m (5 m AGL) — lowest point
  At t=70: z=−12 m (12 m AGL) — ceiling reached, clamped
```

### `sp_rectangle(t, corners, speed)`

```
Piecewise-linear path along polygon vertices:

  corners = [(x0,y0,z0), (x1,y1,z1), ..., (xN,yN,zN)]
  speed   = constant m/s along each edge

  Computes time budget per edge = edge_length / speed.
  Interpolates linearly within the current edge.
  After the last corner, stays at the final position.

Example: square 20 m × 20 m, speed=0.6 m/s, at z=−9:
  corners = [(0,0,−9), (20,0,−9), (20,20,−9), (0,20,−9), (0,0,−9)]
  Each edge = 20 m / 0.6 m/s = 33.3 s
  Full lap = 133.3 s
```

---

## `waypoint_leg_info()` — debug printer

```python
from collect.mission_generator import safe_random_waypoints, waypoint_leg_info

wps = safe_random_waypoints(n=5, trial_id=1)
waypoint_leg_info(wps)
```

Output:
```
  Leg 1: (0.0,0.0,−8.0) → (10.2,11.4,−9.8)  dxy=15.3m  hdg=48°  spd=0.67  ~23s
  Leg 2: (10.2,11.4,−9.8) → (0.4,20.0,−8.5)  dxy=12.7m  hdg=138°  spd=0.44  ~29s
  Leg 3: ...
```

Use this to preview a trial's layout before flying it:
```bash
python3 -c "
from collect.mission_generator import safe_random_waypoints, waypoint_leg_info
wps = safe_random_waypoints(n=5, trial_id=1)
waypoint_leg_info(wps)
"
```

---

## Why `altitude_ned` values are negative

NED = North-East-Down. The **Down** axis points into the earth, so altitude above ground is expressed as a **negative** z value:

```
z = 0      → ground level
z = −5     → 5 m above ground   (= 5 m AGL)
z = −12    → 12 m above ground  (= 12 m AGL)

CONSTRAINTS["altitude_ned"] = (−5.0, −12.0)
                                  ↑       ↑
                               ceiling   floor
                               (least    (most
                                height)   height)
```

`numpy.clip(z, −12, −5)` keeps z in the allowed band.  
Note: numpy clips to `[low, high]` → here `[−12, −5]`. Values more negative than −12 (too high) are clipped to −12; values less negative than −5 (too low) are clipped to −5.

---

## Complete data-flow from `trial_id` to waypoints in memory

```mermaid
flowchart LR
    A["--trial-id 5\n--n-waypoints 4\n--mission-type randwp"] --> B

    B["airship_logger.main()\nseed = 5 × 1000 = 5000"] --> C

    C["safe_random_waypoints\n(n=4, trial_id=5)"] --> D

    D["raw = [\n  (0.0, 0.0, −8.0, 0.5),\n  (x1, y1, z1, spd1),\n  (x2, y2, z2, spd2),\n  (x3, y3, z3, spd3),\n  (x4, y4, z4, spd4)\n]"]

    D --> E["_build_waypoints()\nraw[0] → hover WP (0,0,hover_alt)\nraw[1..4] → leg WPs with bearing"]

    E --> F["waypoints = [\n  PositionNedYaw(0,0,−8, 0°),      hover-up\n  PositionNedYaw(x1,y1,z1, β1),    leg 1\n  PositionNedYaw(x2,y2,z2, β2),    leg 2\n  PositionNedYaw(x3,y3,z3, β3),    leg 3\n  PositionNedYaw(x4,y4,z4, β4),    leg 4\n]"]

    F --> G["flight_executor.run(waypoints)\nadds arm_n, arm_e, arm_d to each\nreplaces hover yaw with arm_yaw"]
```

`β1..β4` are the leg bearings computed by `_ned_bearing()` in `airship_logger._build_waypoints()` — not stored in `mission_generator` output, computed when converting to `PositionNedYaw`.
