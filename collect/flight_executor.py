"""
flight_executor.py — Async flight state machine for LSTM data collection.

Imports logger_streams for all logging. No waypoint generation logic here.
Imported by airship_logger.py; receives the waypoint list from mission_generator.

Provides
--------
  OFFBOARD_RATE_HZ          : setpoint stream rate (20 Hz)
  WAYPOINT_CONV_RADIUS_M    : training goal radius (3 m — looser than 2 m test)
  WAYPOINT_CONV_ALT_M       : altitude tolerance (1.5 m)
  WAYPOINT_HOLD_S           : dwell inside goal before advancing (3 s training)
  WAYPOINT_CONV_TIMEOUT_S   : per-waypoint timeout before forced advance (50 s)
  WAYPOINT_SPEED_THRESH_MPS : speed gate — must be decelerating to advance (0.25 m/s)
  get_px4_param_int()       : read integer PX4 param via MAVSDK
  stream_position_setpoint(): OFFBOARD heartbeat at OFFBOARD_RATE_HZ
  wait_for_position()       : blocks until EKF position is valid
  wait_until_armed()        : blocks until armed or timeout
  get_current_ned()         : single NED position read
  get_current_attitude_deg(): single attitude read
  wait_for_stable_attitude(): pre-arm gate (roll/pitch/xy-speed)
  wait_for_ekf_stable()     : wait for N consecutive seconds of valid EKF
  wait_for_waypoint_reached(): training goal-radius convergence check
  connect_mavlink()         : connect pymavlink to PX4 onboard port
  run()                     : main async coroutine — arm→climb→waypoints→land
"""

import asyncio
import datetime
import math
import threading
import time
from typing import List, Optional, Tuple

from mavsdk import System
from mavsdk.offboard import PositionNedYaw
from pymavlink import mavutil

import collect.logger_streams as ls

# ---------------------------------------------------------------------------
# MAVLink / MAVSDK connection (SITL defaults — override via airship_logger CLI)
# ---------------------------------------------------------------------------
MAVLINK_CONNECTION          = "udp:127.0.0.1:14540"
MAVLINK_CONNECTION_FALLBACK = "udpin:0.0.0.0:14550"
MAVSDK_CONNECTION           = "udpin://0.0.0.0:14540"

# ---------------------------------------------------------------------------
# Flight timing
# ---------------------------------------------------------------------------
OFFBOARD_RATE_HZ    = 20
ARM_SETTLE_S        = 5.0
SETPOINT_WARMUP_S   = 1.0
FINAL_OBSERVATION_S = 5.0
POST_DISARM_LOG_S   = 60.0
EKF_STABLE_S        = 5.0

# ---------------------------------------------------------------------------
# Training waypoint convergence (different from test criteria)
#
#   Training:   3 m radius + speed < 0.25 m/s + 3 s dwell + 50 s fallback
#   Test:       2 m radius,             no speed gate, 5 s dwell, 120 s timeout
#
# The speed gate prevents advancing during a fast overshoot pass-through.
# The fallback prevents a stuck mission if the airship oscillates just outside.
# ---------------------------------------------------------------------------
WAYPOINT_CONV_RADIUS_M    = 3.0
WAYPOINT_CONV_ALT_M       = 1.5
WAYPOINT_HOLD_S           = 3.0
WAYPOINT_CONV_TIMEOUT_S   = 50.0
WAYPOINT_SPEED_THRESH_MPS = 0.25


# ══════════════════════════════════════════════════════════════════════════
# MAVSDK parameter helper
# ══════════════════════════════════════════════════════════════════════════

async def get_px4_param_int(drone: System, name: str,
                             timeout_s: float = 5.0) -> Optional[int]:
    async def _direct() -> Optional[int]:
        try:
            return int(await drone.param.get_param_int(name))
        except AttributeError:
            return None

    async def _scan_all() -> Optional[int]:
        async for param in drone.param.get_all():
            if param.name == name:
                return int(float(param.value))
        return None

    for reader in (_direct, _scan_all):
        try:
            value = await asyncio.wait_for(reader(), timeout=timeout_s)
            if value is not None:
                return value
        except asyncio.TimeoutError:
            break
        except Exception:
            continue
    return None


# ══════════════════════════════════════════════════════════════════════════
# OFFBOARD setpoint streamer
# ══════════════════════════════════════════════════════════════════════════

async def stream_position_setpoint(drone: System, setpoint: PositionNedYaw,
                                    duration_s: float) -> None:
    """Send the same setpoint repeatedly at OFFBOARD_RATE_HZ for duration_s."""
    period_s = 1.0 / OFFBOARD_RATE_HZ
    for _ in range(max(1, int(duration_s * OFFBOARD_RATE_HZ))):
        await drone.offboard.set_position_ned(setpoint)
        await asyncio.sleep(period_s)


# ══════════════════════════════════════════════════════════════════════════
# Utility waiters
# ══════════════════════════════════════════════════════════════════════════

async def wait_for_position(drone: System) -> None:
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_local_position_ok:
            return


async def wait_until_armed(drone: System, timeout_s: float = 10.0) -> None:
    deadline = asyncio.get_event_loop().time() + timeout_s
    async for armed in drone.telemetry.armed():
        if armed:
            return
        if asyncio.get_event_loop().time() > deadline:
            raise RuntimeError("Arm timeout")
        await asyncio.sleep(0.1)


async def get_current_ned(drone: System) -> Tuple[float, float, float]:
    async for pv in drone.telemetry.position_velocity_ned():
        return pv.position.north_m, pv.position.east_m, pv.position.down_m


async def get_current_attitude_deg(drone: System) -> Tuple[float, float, float]:
    async for att in drone.telemetry.attitude_euler():
        return att.roll_deg, att.pitch_deg, att.yaw_deg


async def wait_for_stable_attitude(
        drone: System,
        lock: threading.Lock,
        roll_limit: float = 5.0,
        pitch_limit: float = 5.0,
        vel_limit_mps: float = 0.25,
        timeout_s: float = 90.0,
        check_interval_s: float = 0.5) -> None:
    """
    Pre-arm gate. Blocks until |roll| < limit AND |pitch| < limit AND
    horizontal speed < vel_limit_mps.

    The XY velocity gate is critical: an airship at neutral buoyancy drifts
    freely when not armed.  Arming into drift means the arm position is a
    moving target and relative waypoints will be wrong.
    """
    deadline = asyncio.get_event_loop().time() + timeout_s
    while True:
        roll, pitch, _ = await get_current_attitude_deg(drone)
        spd_xy = 999.0
        async for pv in drone.telemetry.position_velocity_ned():
            spd_xy = math.sqrt(pv.velocity.north_m_s ** 2 +
                               pv.velocity.east_m_s ** 2)
            break
        att_ok = abs(roll) < roll_limit and abs(pitch) < pitch_limit
        vel_ok = spd_xy < vel_limit_mps
        if att_ok and vel_ok:
            await ls.log_line(lock,
                f"{ls._ts()} event pre_arm_stable "
                f"roll={roll:.2f} pitch={pitch:.2f} spd_xy={spd_xy:.3f}")
            return
        await ls.log_line(lock,
            f"{ls._ts()} event pre_arm_waiting "
            f"roll={roll:.2f} pitch={pitch:.2f} spd_xy={spd_xy:.3f} "
            f"limits=±{roll_limit:.0f}°/±{pitch_limit:.0f}°/{vel_limit_mps:.2f}m/s")
        if asyncio.get_event_loop().time() > deadline:
            raise RuntimeError(
                f"Pre-arm stability gate timed out: "
                f"roll={roll:.1f}° pitch={pitch:.1f}° spd_xy={spd_xy:.3f} m/s")
        await asyncio.sleep(check_interval_s)


async def wait_for_ekf_stable(
        drone: System,
        lock: threading.Lock,
        stable_s: float = EKF_STABLE_S,
        timeout_s: float = 60.0) -> bool:
    """
    Wait until local_position_ok has been True for stable_s consecutive seconds.
    Prevents capturing a home position that is still jumping after Gazebo spawn.
    """
    deadline = asyncio.get_event_loop().time() + timeout_s
    ok_since: Optional[float] = None
    async for h in drone.telemetry.health():
        now = asyncio.get_event_loop().time()
        if h.is_local_position_ok:
            if ok_since is None:
                ok_since = now
                await ls.log_event(lock, "ekf_ok_start")
            if now - ok_since >= stable_s:
                await ls.log_event(lock, "ekf_stable",
                                   f"held_s={now - ok_since:.1f}")
                return True
        else:
            if ok_since is not None:
                await ls.log_event(lock, "ekf_reset",
                                   f"held_s={now - ok_since:.1f} — EKF lost, resetting")
            ok_since = None
        if now > deadline:
            await ls.log_event(lock, "ekf_stable_timeout",
                               f"timeout_s={timeout_s:.0f}")
            return False
    return False


async def wait_for_waypoint_reached(
        drone: System,
        lock: threading.Lock,
        wp: PositionNedYaw,
        min_dwell_s: float = WAYPOINT_HOLD_S,
        conv_radius_m: float = WAYPOINT_CONV_RADIUS_M,
        conv_alt_m: float = WAYPOINT_CONV_ALT_M,
        timeout_s: float = WAYPOINT_CONV_TIMEOUT_S,
        speed_thresh_mps: float = WAYPOINT_SPEED_THRESH_MPS,
) -> bool:
    """
    Stream setpoints to wp until the training arrival criterion is met, then return.

    Training criterion (all must hold for min_dwell_s):
      dist_xy < conv_radius_m   (3 m default — tolerates underactuation)
      |dz|    < conv_alt_m      (1.5 m)
      speed   < speed_thresh_mps (0.25 m/s — prevents mid-overshoot advance)

    Timeout fallback:
      If timeout_s elapses AND dist < 5 m, advance anyway (log timeout).
      If dist >= 5 m at timeout, the leg is considered failed.

    Returns True if criterion met normally, False if timed out.
    """
    loop        = asyncio.get_event_loop()
    period_s    = 1.0 / OFFBOARD_RATE_HZ
    deadline    = loop.time() + timeout_s
    dwell_start: Optional[float] = None

    while True:
        await drone.offboard.set_position_ned(wp)

        n, e, d = await get_current_ned(drone)
        dn  = n - wp.north_m
        de  = e - wp.east_m
        dz  = d - wp.down_m
        dxy = math.sqrt(dn * dn + de * de)

        # Read speed from next position_velocity_ned sample
        spd = 999.0
        async for pv in drone.telemetry.position_velocity_ned():
            v = pv.velocity
            spd = math.sqrt(v.north_m_s ** 2 + v.east_m_s ** 2 + v.down_m_s ** 2)
            break

        close_and_slow = (dxy < conv_radius_m
                          and abs(dz) < conv_alt_m
                          and spd < speed_thresh_mps)

        if close_and_slow:
            if dwell_start is None:
                dwell_start = loop.time()
            elif loop.time() - dwell_start >= min_dwell_s:
                await ls.log_line(lock,
                    f"{ls._ts()} event waypoint_converged "
                    f"dxy={dxy:.2f} dz={dz:.2f} spd={spd:.3f} "
                    f"limits_xy={conv_radius_m:.1f} limits_z={conv_alt_m:.1f}")
                return True
        else:
            dwell_start = None   # reset on excursion

        if loop.time() > deadline:
            if dxy < 5.0:
                await ls.log_line(lock,
                    f"{ls._ts()} event waypoint_timeout_advance "
                    f"dxy={dxy:.2f} dz={dz:.2f} spd={spd:.3f} "
                    f"(within 5 m — advancing)")
                return False
            else:
                await ls.log_line(lock,
                    f"{ls._ts()} event waypoint_timeout_fail "
                    f"dxy={dxy:.2f} dz={dz:.2f} spd={spd:.3f} "
                    f"(> 5 m — leg failed)")
                return False

        await asyncio.sleep(period_s)


# ══════════════════════════════════════════════════════════════════════════
# MAVLink connection
# ══════════════════════════════════════════════════════════════════════════

def connect_mavlink(conn_strs: Optional[Tuple[str, ...]] = None):
    """Connect pymavlink to PX4 onboard port; fall back to GCS port.

    conn_strs : optional override list (used by --serial fan-out).
                Default tries MAVLINK_CONNECTION then MAVLINK_CONNECTION_FALLBACK.
    """
    if conn_strs is None:
        conn_strs = (MAVLINK_CONNECTION, MAVLINK_CONNECTION_FALLBACK)
    for conn_str in conn_strs:
        try:
            conn = mavutil.mavlink_connection(conn_str)
            conn.wait_heartbeat(timeout=5)
            print(f"MAVLink connected via {conn_str} "
                  f"(sys={conn.target_system} comp={conn.target_component})")
            return conn, conn_str
        except Exception as exc:
            print(f"MAVLink connect failed for {conn_str}: {exc}")
    raise RuntimeError(f"Could not connect pymavlink via {list(conn_strs)}")


# ══════════════════════════════════════════════════════════════════════════
# Main run coroutine
# ══════════════════════════════════════════════════════════════════════════

async def run(
        waypoints: List[PositionNedYaw],
        fly: bool = True,
        use_ros2: bool = True,
        trial_metadata: str = "",
        mavsdk_conn: str = MAVSDK_CONNECTION,
        mavlink_conns: Optional[Tuple[str, ...]] = None,
) -> None:
    """
    Main async entry point called by airship_logger.main().

    Parameters
    ----------
    waypoints      : list of PositionNedYaw goals relative to arm position
                     (built by airship_logger from mission_generator output)
    fly            : if False, log only (--no-fly mode)
    use_ros2       : if False, skip Px4Ros2Logger (--no-ros2 mode)
    trial_metadata : string logged at start (trial_id, mission_type, seed)
    mavsdk_conn    : MAVSDK system_address (default: SITL UDP listen 14540)
    mavlink_conns  : pymavlink connection strings to try (default: SITL pair)
    """
    drone = System()
    print(f"Connecting MAVSDK via {mavsdk_conn}…")
    await drone.connect(system_address=mavsdk_conn)
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    lock     = threading.Lock()
    mav_lock = threading.Lock()
    await ls.log_event(lock, "connected")
    if trial_metadata:
        await ls.log_line(lock, f"{ls._ts()} # {trial_metadata}")

    # ── ROS2 logger ───────────────────────────────────────────────────────
    ros2: Optional[ls.Px4Ros2Logger] = None
    if use_ros2:
        ros2 = ls.Px4Ros2Logger(lock)
        if not ros2.start():
            ros2 = None
            await ls.log_event(lock, "ros2_unavailable",
                               "start Micro-XRCE agent + PX4 DDS")
    else:
        await ls.log_event(lock, "ros2_disabled")

    # ── MAVLink connection ────────────────────────────────────────────────
    targets = mavlink_conns if mavlink_conns is not None else (
        MAVLINK_CONNECTION, MAVLINK_CONNECTION_FALLBACK)
    print(f"Connecting pymavlink via {list(targets)}…")
    loop = asyncio.get_event_loop()
    mav_conn, mav_conn_str = await loop.run_in_executor(
        None, lambda: connect_mavlink(mavlink_conns))
    await ls.log_event(lock, "mavlink_connected",
                       f"conn={mav_conn_str} sys={mav_conn.target_system}")

    ls.request_mavlink_streams(mav_conn)
    await asyncio.sleep(0.5)

    print("Syncing PX4 parameter cache…")
    param_count = await ls.wait_for_mavlink_param_cache(mav_conn, mav_lock)
    await ls.log_event(lock, "param_cache_ready", f"count={param_count}")
    print(f"  {param_count} parameters cached")

    # ── Start telemetry tasks ─────────────────────────────────────────────
    mavlink_rx_counts: dict = {}
    log_tasks = [
        asyncio.create_task(ls.log_position_velocity(drone, lock)),
        asyncio.create_task(ls.log_attitude(drone, lock)),
        asyncio.create_task(ls.log_angular_velocity(drone, lock)),
        asyncio.create_task(ls.log_flight_mode(drone, lock)),
        asyncio.create_task(ls.log_armed(drone, lock)),
        asyncio.create_task(ls.log_in_air(drone, lock)),
        asyncio.create_task(ls.log_landed_state(drone, lock)),
        asyncio.create_task(ls.log_health(drone, lock)),
        asyncio.create_task(ls.log_mavlink_messages(
            mav_conn, lock, mavlink_rx_counts, mav_lock)),
        asyncio.create_task(ls.log_mavlink_rx_summary(lock, mavlink_rx_counts)),
        asyncio.create_task(ls.log_ros2_rx_summary(ros2, lock)),
        asyncio.create_task(ls.fetch_and_log_parameters(mav_conn, lock, mav_lock)),
    ]

    print("Waiting for position estimate…")
    await wait_for_position(drone)
    await ls.log_event(lock, "position_ready")

    print(f"Waiting {EKF_STABLE_S:.0f} s of stable EKF…")
    await wait_for_ekf_stable(drone, lock)

    if not fly:
        print("--no-fly: logging only. Ctrl-C to stop.")
        try:
            await asyncio.sleep(3600)
        finally:
            for t in log_tasks:
                t.cancel()
            await asyncio.gather(*log_tasks, return_exceptions=True)
            if ros2:
                ros2.log_summary()
                ros2.stop()
        return

    try:
        # Safety: verify CA_R_REV=4 (M2 must reverse for yaw authority)
        ca_r_rev = await get_px4_param_int(drone, "CA_R_REV")
        if ca_r_rev is None:
            cached = ls.get_cached_mavlink_param(mav_conn, "CA_R_REV")
            ca_r_rev = int(cached) if cached is not None else None
        await ls.log_event(lock, "param_verify", f"CA_R_REV={ca_r_rev}")
        if ca_r_rev != 4:
            # Warn but continue — motor config may differ on non-cloudship frames.
            # Set CA_R_REV=4 if M2 must reverse for yaw (cloudship/cloudship_tilt).
            await ls.log_event(lock, "param_warn",
                f"CA_R_REV={ca_r_rev} expected 4 — yaw authority may be absent. "
                "Continuing anyway. Run: param set CA_R_REV 4 && param save")

        await wait_for_stable_attitude(drone, lock)

        print("Arming…")
        await drone.action.arm()
        await wait_until_armed(drone)
        await ls.log_event(lock, "armed")

        await asyncio.sleep(ARM_SETTLE_S)

        # Capture arm position and heading — all waypoints are relative to these
        arm_n, arm_e, arm_d = await get_current_ned(drone)
        _, _, arm_yaw_deg   = await get_current_attitude_deg(drone)
        await ls.log_event(lock, "arm_position",
                           f"n={arm_n:.3f} e={arm_e:.3f} d={arm_d:.3f} "
                           f"yaw={arm_yaw_deg:.1f}")

        # Offset all waypoints from arm position.
        # waypoints[0] is the hover-up (north=0, east=0); keep arm heading so
        # the airship does not spin to face North during the climb.
        absolute_wps = [
            PositionNedYaw(
                arm_n + wp.north_m,
                arm_e + wp.east_m,
                arm_d + wp.down_m,
                arm_yaw_deg if i == 0 else wp.yaw_deg,
            )
            for i, wp in enumerate(waypoints)
        ]

        await ls.log_event(lock, "waypoint_mission",
                           f"count={len(absolute_wps)} "
                           f"goal_radius={WAYPOINT_CONV_RADIUS_M:.1f} "
                           f"goal_alt={WAYPOINT_CONV_ALT_M:.1f} "
                           f"dwell_s={WAYPOINT_HOLD_S:.1f}")

        # Warmup: send first setpoint before starting OFFBOARD
        await stream_position_setpoint(drone, absolute_wps[0], SETPOINT_WARMUP_S)
        await drone.offboard.start()
        await ls.log_event(lock, "offboard_started", "phase=dynamic")

        period_s = 1.0 / OFFBOARD_RATE_HZ

        for idx, wp in enumerate(absolute_wps):
            cur_n, cur_e, _ = await get_current_ned(drone)
            d_to_wp = math.sqrt((wp.north_m - cur_n) ** 2 +
                                (wp.east_m - cur_e) ** 2)
            await ls.log_event(lock, "waypoint_start",
                               f"index={idx} n={wp.north_m:.2f} "
                               f"e={wp.east_m:.2f} d={wp.down_m:.2f} "
                               f"d_to_wp_xy={d_to_wp:.1f}")

            reached = await wait_for_waypoint_reached(drone, lock, wp)

            cur_n, cur_e, cur_d = await get_current_ned(drone)
            _, _, cur_yaw = await get_current_attitude_deg(drone)
            await ls.log_event(lock, "waypoint_end",
                               f"index={idx} reached={int(reached)} "
                               f"pos_n={cur_n:.2f} pos_e={cur_e:.2f} "
                               f"pos_d={cur_d:.2f} yaw={cur_yaw:.1f}deg")

        # Final observation hold at last waypoint
        final_wp   = absolute_wps[-1]
        obs_iters  = int(FINAL_OBSERVATION_S * OFFBOARD_RATE_HZ)
        await ls.log_event(lock, "phase_obs_start")
        for _ in range(obs_iters):
            await drone.offboard.set_position_ned(final_wp)
            await asyncio.sleep(period_s)

        await drone.offboard.stop()
        await ls.log_event(lock, "offboard_stopped", "phase=hover_down")

        # Wait for ground contact — airship landing_mode handles descent
        print("Waiting for ground contact…")
        from mavsdk.telemetry import LandedState
        async for state in drone.telemetry.landed_state():
            await ls.log_line(lock, f"{ls._ts()} landed_state {state}")
            if state == LandedState.ON_GROUND:
                break

        await ls.log_event(lock, "ground_contact_detected")
        await drone.action.disarm()
        await ls.log_event(lock, "disarmed")

        await ls.log_event(lock, "post_disarm_log_start")
        await asyncio.sleep(POST_DISARM_LOG_S)
        await ls.log_event(lock, "post_disarm_log_end")

    finally:
        for t in log_tasks:
            t.cancel()
        await asyncio.gather(*log_tasks, return_exceptions=True)
        if ros2:
            ros2.log_summary()
            ros2.stop()
