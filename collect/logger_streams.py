"""
logger_streams.py — All logging infrastructure for airship SITL data collection.

Contains everything that writes to the log file.  No mission logic here.
Imported by flight_executor.py; never imports from mission_generator or flight_executor.

Provides
--------
  LOG_FILE          : module-level path — set by airship_logger.main() before use
  log_line_sync()   : thread-safe synchronous write
  log_line()        : async wrapper
  log_event()       : flight-phase marker
  Px4Ros2Logger     : subscribes to all PX4 uXRCE-DDS topics, decimates at 50 Hz
  log_mavlink_messages() : monitors all MAVLink message types from PX4
  request_mavlink_streams() : sets stream intervals via MAV_CMD_SET_MESSAGE_INTERVAL
  fetch_and_log_parameters() : dumps PX4 parameter snapshot to log at startup
  log_position_velocity()   : MAVSDK NED position + velocity
  log_attitude()            : MAVSDK Euler attitude
  log_angular_velocity()    : MAVSDK yaw-rate only (spin detection)
  log_flight_mode()         : MAVSDK flight mode changes
  log_armed()               : MAVSDK arm state changes
  log_in_air()              : MAVSDK in-air flag
  log_landed_state()        : MAVSDK landed state
  log_health()              : MAVSDK EKF health flags
  log_mavlink_rx_summary()  : one-shot summary of received MAVLink message types
  log_ros2_rx_summary()     : one-shot summary of received ROS2 topic counts
"""

import asyncio
import datetime
import math
import threading
import time
from typing import Dict, Optional, Tuple

# ---------------------------------------------------------------------------
# LOG_FILE — set from airship_logger.main() before any logging begins
# ---------------------------------------------------------------------------
LOG_FILE: str = "airship_logger_default.txt"

# ---------------------------------------------------------------------------
# Rate caps: seconds between successive logged copies of high-rate messages
# ---------------------------------------------------------------------------
RATE_SERVO_RAW_S     = 0.02   # 50 Hz raw (post-processing resamples to 20 Hz)
RATE_ATT_QUAT_S      = 0.02
RATE_HIGHRES_IMU_S   = 0.02
RATE_ACTUATOR_CTRL_S = 0.02
RATE_SYS_STATUS_S    = 5.0    # 0.2 Hz — battery / CPU, slow is fine

# ROS2 topic decimation — 50 Hz raw per topic (20_000 µs)
ROS2_DECIMATE_US = 20_000

# MAVSDK telemetry decimation
MAVSDK_POS_DECIMATE_S  = 0.02   # 50 Hz
MAVSDK_ATT_DECIMATE_S  = 0.02
MAVSDK_RATE_DECIMATE_S = 0.1    # 10 Hz yaw-rate only

# ---------------------------------------------------------------------------
# PX4 parameters to snapshot at startup
# ---------------------------------------------------------------------------
PARAMS_TO_FETCH = [
    # Position control
    "ASP_BUOY_RATIO", "ASP_THR_MIN", "ASP_THR_MAX",
    "ASP_Z_P", "ASP_Z_VEL_P", "ASP_Z_VEL_I", "ASP_Z_VEL_D",
    "ASP_XY_P", "ASP_XY_VEL_P", "ASP_XY_VEL_I", "ASP_XY_VEL_D",
    "ASP_Z_FORCE_UP", "ASP_Z_FORCE_DN", "ASP_XY_FORCE_MAX", "ASP_TILT_MAX",
    "ASP_Z_VEL_MAX_UP", "ASP_Z_VEL_MAX_DN", "ASP_XY_VEL_MAX",
    "ASP_Z_DEAD_BAND", "ASP_KZ_DECEL", "ASP_MIN_HOVER_M",
    "ASP_PHI_NEUTRAL", "ASP_K_SERVO", "ASP_K_CROSSFEED",
    "ASP_T_NEUTRAL", "ASP_T_MIN", "ASP_T_MAX",
    "ASP_AS_VEL_P", "ASP_AS_VEL_I", "ASP_AS_VEL_D",
    "ASP_ENDING_VEL", "ASP_ARR_FP_EN", "ASP_ARR_ZONE_FP",
    # Attitude / rate
    "AS_ATT_ROLL_P", "AS_ATT_PITCH_P", "AS_ATT_YAW_P", "AS_ATT_YAW_W",
    "AS_ATT_RRATE_LIM", "AS_ATT_PRATE_LIM", "AS_ATT_YRATE_LIM",
    "AS_ROLLRATE_P", "AS_PITCHRATE_P", "AS_PITCHRATE_D",
    "AS_YAWRATE_P", "AS_YAWRATE_I", "AS_YAWRATE_D", "AS_YR_INT_LIM",
    # Servo
    "ASVO_TILT_HOV", "ASVO_TILT_MIN", "ASVO_TILT_MAX", "ASVO_TILT_RATE",
    "ASVO_RC_CHANNEL", "ASVO_RC_SCALE",
    # Prearm / CA
    "COM_PREARM_MODE", "CA_R_REV",
]


# ══════════════════════════════════════════════════════════════════════════
# Core logging helpers
# ══════════════════════════════════════════════════════════════════════════

def _ts() -> str:
    return datetime.datetime.now().isoformat()


def log_line_sync(lock: threading.Lock, line: str) -> None:
    """Thread-safe synchronous append to LOG_FILE."""
    with lock:
        with open(LOG_FILE, "a") as f:
            f.write(line if line.endswith("\n") else line + "\n")


async def log_line(lock: threading.Lock, line: str) -> None:
    log_line_sync(lock, line)


async def log_event(lock: threading.Lock, name: str, detail: str = "") -> None:
    extra = f" {detail}" if detail else ""
    await log_line(lock, f"{_ts()} event {name}{extra}")


def _quat_euler_deg(q) -> Tuple[float, float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr, cosr))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.degrees(math.asin(sinp))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.degrees(math.atan2(siny, cosy))
    return roll, pitch, yaw


def _fmt_ros2_line(tag: str, **fields) -> str:
    parts = " ".join(f"{k}={v}" for k, v in fields.items())
    return f"{_ts()} ros2 {tag} {parts}"


# ══════════════════════════════════════════════════════════════════════════
# MAVLink parameter helpers
# ══════════════════════════════════════════════════════════════════════════

def _param_name_from_id(param_id) -> str:
    if isinstance(param_id, (bytes, bytearray)):
        return param_id.decode("utf-8", errors="replace").rstrip("\x00")
    return str(param_id).rstrip("\x00")


def fetch_mavlink_param_sync(
        mav_conn,
        name: str,
        timeout_s: float = 10.0,
        mav_lock: Optional[threading.Lock] = None) -> Optional[float]:
    """Read one PX4 parameter over MAVLink (blocking)."""
    name_b = name.encode("utf-8")
    lock = mav_lock or threading.Lock()
    deadline = time.monotonic() + timeout_s
    last_value: Optional[float] = None

    with lock:
        for _ in range(2):
            mav_conn.mav.param_request_read_send(
                mav_conn.target_system,
                mav_conn.target_component,
                name_b, -1,
            )
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            msg = mav_conn.recv_match(type="PARAM_VALUE", blocking=True,
                                      timeout=min(1.0, remaining))
            if msg is None:
                continue
            if _param_name_from_id(msg.param_id) == name:
                last_value = float(msg.param_value)

        cached = getattr(mav_conn, "params", {}).get(name)
        if cached is not None and last_value is None:
            last_value = float(getattr(cached, "param_value", cached))

    return last_value


def get_cached_mavlink_param(mav_conn, name: str) -> Optional[float]:
    raw = getattr(mav_conn, "params", {}).get(name)
    if raw is None:
        return None
    return float(getattr(raw, "param_value", raw))


def wait_for_mavlink_param_cache_sync(
        mav_conn,
        mav_lock: Optional[threading.Lock] = None,
        timeout_s: float = 20.0) -> int:
    """Download the full PX4 param list in one bulk request."""
    lock = mav_lock or threading.Lock()
    expected: Optional[int] = None
    deadline = time.monotonic() + timeout_s

    with lock:
        mav_conn.mav.param_request_list_send(
            mav_conn.target_system, mav_conn.target_component)
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            msg = mav_conn.recv_match(type="PARAM_VALUE", blocking=True,
                                      timeout=min(1.0, remaining))
            if msg is None:
                if expected and len(mav_conn.params) >= expected:
                    break
                continue
            if msg.param_count > 0:
                expected = int(msg.param_count)
                if msg.param_index >= msg.param_count - 1:
                    break

    return len(getattr(mav_conn, "params", {}))


async def wait_for_mavlink_param_cache(
        mav_conn,
        mav_lock: Optional[threading.Lock] = None,
        timeout_s: float = 20.0) -> int:
    loop = asyncio.get_event_loop()
    return await loop.run_in_executor(
        None, lambda: wait_for_mavlink_param_cache_sync(mav_conn, mav_lock, timeout_s))


async def fetch_mavlink_param(
        mav_conn,
        name: str,
        timeout_s: float = 10.0,
        mav_lock: Optional[threading.Lock] = None) -> Optional[float]:
    loop = asyncio.get_event_loop()
    return await loop.run_in_executor(
        None, lambda: fetch_mavlink_param_sync(mav_conn, name, timeout_s, mav_lock))


# ══════════════════════════════════════════════════════════════════════════
# ROS2 logger
# ══════════════════════════════════════════════════════════════════════════

class Px4Ros2Logger:
    """
    Subscribe to PX4 uORB topics via uXRCE-DDS and append to LOG_FILE.

    Topics subscribed (all at QoS BEST_EFFORT / VOLATILE):
      /fmu/out/vehicle_attitude
      /fmu/out/vehicle_attitude_setpoint
      /fmu/out/vehicle_rates_setpoint
      /fmu/out/vehicle_torque_setpoint
      /fmu/out/vehicle_thrust_setpoint
      /fmu/out/vehicle_local_position
      /fmu/out/vehicle_local_position_setpoint
      /fmu/out/manual_control_setpoint
      /fmu/out/vehicle_control_mode
      /fmu/out/vehicle_status
      /fmu/out/actuator_armed
      /fmu/out/actuator_motors
      /fmu/out/actuator_servos
      /fmu/out/control_allocator_status
      /fmu/out/rate_ctrl_status
      /fmu/out/actuator_outputs          (if available)
      /fmu/out/actuator_outputs_sim      (if available)
      /fmu/out/airship_servo_control_status  (if available)
      /fmu/out/airship_geometry_intent       (if available)
      /fmu/out/airship_tilt_setpoint         (if available)
    """

    def __init__(self, lock: threading.Lock, decimate_us: int = ROS2_DECIMATE_US):
        self._lock = lock
        self._decimate_us = decimate_us
        self._last_us: Dict[str, int] = {}
        self._rx_counts: Dict[str, int] = {}
        self._node = None
        self._executor = None
        self._thread = None
        self._ok = False

    @property
    def rx_counts(self) -> Dict[str, int]:
        return dict(self._rx_counts)

    def start(self) -> bool:
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.executors import MultiThreadedExecutor
            from rclpy.qos import (DurabilityPolicy, HistoryPolicy,
                                   QoSProfile, ReliabilityPolicy)
            import px4_msgs.msg as pm
        except ImportError as exc:
            print(f"ROS2/px4_msgs unavailable ({exc}); use --no-ros2 or source dev_ws")
            return False

        if not rclpy.ok():
            rclpy.init()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        lock       = self._lock
        dec_us     = self._decimate_us
        last_us    = self._last_us
        rx_counts  = self._rx_counts
        fmt        = _fmt_ros2_line
        quat_euler = _quat_euler_deg

        class _Node(rclpy.node.Node):
            pass

        node = _Node("airship_lstm_logger")

        def should_emit(tag: str, t_us: int) -> bool:
            if dec_us <= 0:
                return True
            prev = last_us.get(tag, -(10 ** 18))
            if t_us - prev < dec_us:
                return False
            last_us[tag] = t_us
            return True

        def emit(tag: str, t_us: int, line: str) -> None:
            if not should_emit(tag, t_us):
                return
            rx_counts[tag] = rx_counts.get(tag, 0) + 1
            log_line_sync(lock, line)

        # ── Callbacks ────────────────────────────────────────────────────

        def cb_att(msg):
            r, p, y = quat_euler(msg.q)
            emit("att", msg.timestamp,
                 fmt("att", ts=msg.timestamp, roll=f"{r:.3f}",
                     pitch=f"{p:.3f}", yaw=f"{y:.3f}"))

        def cb_att_sp(msg):
            r, p, y = quat_euler(msg.q_d)
            tb = msg.thrust_body
            emit("att_sp", msg.timestamp,
                 fmt("att_sp", ts=msg.timestamp, roll=f"{r:.3f}",
                     pitch=f"{p:.3f}", yaw=f"{y:.3f}",
                     tb0=f"{float(tb[0]):.5f}", tb1=f"{float(tb[1]):.5f}",
                     tb2=f"{float(tb[2]):.5f}"))

        def cb_rates_sp(msg):
            tb = msg.thrust_body
            emit("rates_sp", msg.timestamp,
                 fmt("rates_sp", ts=msg.timestamp,
                     roll=f"{float(msg.roll):.5f}",
                     pitch=f"{float(msg.pitch):.5f}",
                     yaw=f"{float(msg.yaw):.5f}",
                     tb0=f"{float(tb[0]):.5f}", tb1=f"{float(tb[1]):.5f}",
                     tb2=f"{float(tb[2]):.5f}"))

        def cb_torque_sp(msg):
            xyz = msg.xyz
            emit("torque_sp", msg.timestamp,
                 fmt("torque_sp", ts=msg.timestamp,
                     x=f"{float(xyz[0]):.6f}", y=f"{float(xyz[1]):.6f}",
                     z=f"{float(xyz[2]):.6f}"))

        def cb_thrust_sp(msg):
            xyz = msg.xyz
            mag = math.sqrt(sum(float(v) ** 2 for v in xyz))
            emit("thrust_sp", msg.timestamp,
                 fmt("thrust_sp", ts=msg.timestamp,
                     x=f"{float(xyz[0]):.6f}", y=f"{float(xyz[1]):.6f}",
                     z=f"{float(xyz[2]):.6f}", mag=f"{mag:.6f}"))

        def cb_loc_pos(msg):
            emit("loc_pos", msg.timestamp,
                 fmt("loc_pos", ts=msg.timestamp,
                     x=f"{float(msg.x):.3f}", y=f"{float(msg.y):.3f}",
                     z=f"{float(msg.z):.3f}",
                     vx=f"{float(msg.vx):.3f}", vy=f"{float(msg.vy):.3f}",
                     vz=f"{float(msg.vz):.3f}"))

        def cb_loc_pos_sp(msg):
            emit("loc_pos_sp", msg.timestamp,
                 fmt("loc_pos_sp", ts=msg.timestamp,
                     x=f"{float(msg.x):.3f}", y=f"{float(msg.y):.3f}",
                     z=f"{float(msg.z):.3f}",
                     vx=f"{float(msg.vx):.3f}", vy=f"{float(msg.vy):.3f}",
                     vz=f"{float(msg.vz):.3f}",
                     yaw=f"{float(msg.yaw):.3f}"))

        def cb_manual(msg):
            emit("manual", msg.timestamp,
                 fmt("manual", ts=msg.timestamp, valid=int(msg.valid),
                     roll=f"{float(msg.roll):.4f}",
                     pitch=f"{float(msg.pitch):.4f}",
                     yaw=f"{float(msg.yaw):.4f}",
                     throttle=f"{float(msg.throttle):.4f}"))

        def cb_ctrl_mode(msg):
            emit("ctrl_mode", msg.timestamp,
                 fmt("ctrl_mode", ts=msg.timestamp,
                     armed=int(msg.flag_armed),
                     att=int(msg.flag_control_attitude_enabled),
                     rates=int(msg.flag_control_rates_enabled),
                     pos=int(msg.flag_control_position_enabled),
                     vel=int(msg.flag_control_velocity_enabled),
                     offboard=int(msg.flag_control_offboard_enabled),
                     alloc=int(msg.flag_control_allocation_enabled)))

        def cb_status(msg):
            emit("status", msg.timestamp,
                 fmt("status", ts=msg.timestamp,
                     arming_state=int(msg.arming_state),
                     nav_state=int(msg.nav_state)))

        def cb_act_armed(msg):
            emit("act_armed", msg.timestamp,
                 fmt("act_armed", ts=msg.timestamp,
                     armed=int(msg.armed), prearmed=int(msg.prearmed),
                     lockdown=int(msg.lockdown)))

        def cb_motors(msg):
            c = [float(x) for x in msg.control[:8]]
            emit("motors", msg.timestamp,
                 fmt("motors", ts=msg.timestamp,
                     m0=f"{c[0]:.4f}", m1=f"{c[1]:.4f}", m2=f"{c[2]:.4f}",
                     m3=f"{c[3]:.4f}", m4=f"{c[4]:.4f}", m5=f"{c[5]:.4f}",
                     m6=f"{c[6]:.4f}", m7=f"{c[7]:.4f}"))

        def cb_servos(msg):
            c = [float(x) for x in msg.control[:8]]
            emit("servos", msg.timestamp,
                 fmt("servos", ts=msg.timestamp,
                     s0=f"{c[0]:.4f}", s1=f"{c[1]:.4f}",
                     s2=f"{c[2]:.4f}", s3=f"{c[3]:.4f}"))

        def cb_ca(msg):
            ut = msg.unallocated_torque
            uf = msg.unallocated_thrust
            emit("ca_status", msg.timestamp,
                 fmt("ca_status", ts=msg.timestamp,
                     tau_ok=int(msg.torque_setpoint_achieved),
                     thr_ok=int(msg.thrust_setpoint_achieved),
                     utx=f"{float(ut[0]):.4f}", uty=f"{float(ut[1]):.4f}",
                     utz=f"{float(ut[2]):.4f}",
                     ufx=f"{float(uf[0]):.4f}", ufy=f"{float(uf[1]):.4f}",
                     ufz=f"{float(uf[2]):.4f}"))

        def cb_rate_int(msg):
            emit("rate_int", msg.timestamp,
                 fmt("rate_int", ts=msg.timestamp,
                     roll=f"{float(msg.rollspeed_integ):.6f}",
                     pitch=f"{float(msg.pitchspeed_integ):.6f}",
                     yaw=f"{float(msg.yawspeed_integ):.6f}"))

        subs = [
            (pm.VehicleAttitude,             "/fmu/out/vehicle_attitude",             cb_att),
            (pm.VehicleAttitudeSetpoint,     "/fmu/out/vehicle_attitude_setpoint",    cb_att_sp),
            (pm.VehicleRatesSetpoint,        "/fmu/out/vehicle_rates_setpoint",       cb_rates_sp),
            (pm.VehicleTorqueSetpoint,       "/fmu/out/vehicle_torque_setpoint",      cb_torque_sp),
            (pm.VehicleThrustSetpoint,       "/fmu/out/vehicle_thrust_setpoint",      cb_thrust_sp),
            (pm.VehicleLocalPosition,        "/fmu/out/vehicle_local_position",       cb_loc_pos),
            (pm.VehicleLocalPositionSetpoint,"/fmu/out/vehicle_local_position_setpoint", cb_loc_pos_sp),
            (pm.ManualControlSetpoint,       "/fmu/out/manual_control_setpoint",      cb_manual),
            (pm.VehicleControlMode,          "/fmu/out/vehicle_control_mode",         cb_ctrl_mode),
            (pm.VehicleStatus,               "/fmu/out/vehicle_status",               cb_status),
            (pm.ActuatorArmed,               "/fmu/out/actuator_armed",               cb_act_armed),
            (pm.ActuatorMotors,              "/fmu/out/actuator_motors",              cb_motors),
            (pm.ActuatorServos,              "/fmu/out/actuator_servos",              cb_servos),
            (pm.ControlAllocatorStatus,      "/fmu/out/control_allocator_status",     cb_ca),
            (pm.RateCtrlStatus,              "/fmu/out/rate_ctrl_status",             cb_rate_int),
        ]

        # Optional topics — present only in Arch 13 px4_msgs build
        if hasattr(pm, "ActuatorOutputs"):
            def _fmt_act_out(tag, msg):
                vals = " ".join(f"o{i}={float(msg.output[i]):.4f}" for i in range(16))
                return f"{_ts()} ros2 {tag} ts={msg.timestamp} n={msg.noutputs} {vals}"
            subs.append((pm.ActuatorOutputs, "/fmu/out/actuator_outputs",
                         lambda msg: emit("act_out", msg.timestamp, _fmt_act_out("act_out", msg))))
            subs.append((pm.ActuatorOutputs, "/fmu/out/actuator_outputs_sim",
                         lambda msg: emit("act_out_sim", msg.timestamp, _fmt_act_out("act_out_sim", msg))))

        if hasattr(pm, "AirshipServoControlStatus"):
            def cb_asvo(msg):
                emit("asvo", msg.timestamp,
                     fmt("asvo", ts=msg.timestamp,
                         tilt_deg=f"{float(msg.tilt_angle_deg):.2f}",
                         target_deg=f"{math.degrees(float(msg.target_angle_rad)):.2f}",
                         settled=int(msg.is_settled),
                         settled_pos=int(msg.settled_named_pos),
                         tilting=int(msg.is_tilting),
                         manual=int(msg.manual_override),
                         armed=int(msg.armed)))
            subs.append((pm.AirshipServoControlStatus,
                         "/fmu/out/airship_servo_control_status", cb_asvo))

        if hasattr(pm, "AirshipGeometryIntent"):
            _NAMED_POS = {0: "HOVER_UP", 1: "CRUISE_FWD",
                          2: "CRUISE_BACK", 3: "HOVER_DOWN"}
            def cb_intent(msg):
                emit("intent", msg.timestamp,
                     fmt("intent", ts=msg.timestamp,
                         mode=int(msg.mode),
                         mode_name=_NAMED_POS.get(int(msg.mode), "UNKNOWN"),
                         authority=f"{float(msg.authority):.2f}"))
            subs.append((pm.AirshipGeometryIntent,
                         "/fmu/out/airship_geometry_intent", cb_intent))

        if hasattr(pm, "AirshipTiltSetpoint"):
            _VTOL_NAMES = {0:"HOVER",1:"TRANS_CRUISE",2:"CRUISE",3:"TRANS_HOVER",
                           6:"HOVER_DOWN",7:"BRAKE_HOVER",11:"SOFT_DECEL",
                           13:"HARD_BRAKE"}
            def cb_tilt_sp(msg):
                tilt = float(msg.tilt_normalized)
                phi_deg = tilt * 90.0 - 90.0
                fields = dict(ts=msg.timestamp, tilt=f"{tilt:.4f}",
                              phi_deg=f"{phi_deg:.1f}")
                vtol = getattr(msg, "vtol_state", None)
                if vtol is not None:
                    fields["vtol"] = int(vtol)
                    fields["name"] = _VTOL_NAMES.get(int(vtol), "?")
                mcw = getattr(msg, "mc_weight", None)
                if mcw is not None:
                    fields["mcw"] = f"{float(mcw):.3f}"
                emit("tilt_sp", msg.timestamp, fmt("tilt_sp", **fields))
            subs.append((pm.AirshipTiltSetpoint,
                         "/fmu/out/airship_tilt_setpoint", cb_tilt_sp))

        for cls, topic, cb in subs:
            node.create_subscription(cls, topic, cb, qos)

        from rclpy.executors import MultiThreadedExecutor
        execu = MultiThreadedExecutor(num_threads=2)
        execu.add_node(node)

        def spin():
            try:
                execu.spin()
            except Exception as exc:
                log_line_sync(lock, f"{_ts()} ros2 error spin={exc}")

        self._node     = node
        self._executor = execu
        self._thread   = threading.Thread(target=spin, daemon=True,
                                          name="airship_ros2_logger")
        self._thread.start()
        self._ok = True
        log_line_sync(lock, f"{_ts()} event ros2_started topics={len(subs)}")
        print(f"ROS2 logger started ({len(subs)} topics → {LOG_FILE})")
        return True

    def stop(self) -> None:
        if not self._ok:
            return
        try:
            import rclpy
            if self._executor and self._node:
                self._executor.remove_node(self._node)
                self._node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        self._ok = False

    def log_summary(self) -> None:
        if not self._rx_counts:
            log_line_sync(self._lock,
                          f"{_ts()} ros2_rx_summary NO_MESSAGES — "
                          f"is Micro-XRCE agent running? PX4 uxrce_dds_client started?")
            return
        parts = " ".join(f"{k}={v}" for k, v in sorted(self._rx_counts.items()))
        log_line_sync(self._lock, f"{_ts()} ros2_rx_summary {parts}")


# ══════════════════════════════════════════════════════════════════════════
# MAVSDK telemetry coroutines
# ══════════════════════════════════════════════════════════════════════════

async def log_position_velocity(drone, lock: threading.Lock) -> None:
    last_t = 0.0
    async for msg in drone.telemetry.position_velocity_ned():
        now = datetime.datetime.now().timestamp()
        if now - last_t < MAVSDK_POS_DECIMATE_S:
            continue
        last_t = now
        p, v = msg.position, msg.velocity
        await log_line(lock,
            f"{_ts()} mavsdk_pos_vel "
            f"n={p.north_m:.3f} e={p.east_m:.3f} d={p.down_m:.3f} "
            f"vn={v.north_m_s:.3f} ve={v.east_m_s:.3f} vd={v.down_m_s:.3f}")


async def log_attitude(drone, lock: threading.Lock) -> None:
    last_t = 0.0
    async for msg in drone.telemetry.attitude_euler():
        now = datetime.datetime.now().timestamp()
        if now - last_t < MAVSDK_ATT_DECIMATE_S:
            continue
        last_t = now
        await log_line(lock,
            f"{_ts()} mavsdk_att "
            f"roll={msg.roll_deg:.3f} pitch={msg.pitch_deg:.3f} yaw={msg.yaw_deg:.3f}")


async def log_angular_velocity(drone, lock: threading.Lock) -> None:
    """Log yaw rate only (spin detection)."""
    last_t = 0.0
    async for msg in drone.telemetry.attitude_angular_velocity_body():
        now = datetime.datetime.now().timestamp()
        if now - last_t < MAVSDK_RATE_DECIMATE_S:
            continue
        last_t = now
        yaw_deg_s = abs(math.degrees(msg.yaw_rad_s))
        await log_line(lock, f"{_ts()} mavsdk_yaw_rate r_dps={yaw_deg_s:.2f}")


async def log_flight_mode(drone, lock: threading.Lock) -> None:
    async for mode in drone.telemetry.flight_mode():
        await log_line(lock, f"{_ts()} flight_mode {mode}")


async def log_armed(drone, lock: threading.Lock) -> None:
    async for armed in drone.telemetry.armed():
        await log_line(lock, f"{_ts()} armed {int(armed)}")


async def log_in_air(drone, lock: threading.Lock) -> None:
    async for in_air in drone.telemetry.in_air():
        await log_line(lock, f"{_ts()} in_air {int(in_air)}")


async def log_landed_state(drone, lock: threading.Lock) -> None:
    async for state in drone.telemetry.landed_state():
        await log_line(lock, f"{_ts()} landed_state {state}")


async def log_health(drone, lock: threading.Lock) -> None:
    async for h in drone.telemetry.health():
        await log_line(lock,
            f"{_ts()} health "
            f"local_pos={int(h.is_local_position_ok)} "
            f"global_pos={int(h.is_global_position_ok)} "
            f"gyro={int(h.is_gyrometer_calibration_ok)} "
            f"accel={int(h.is_accelerometer_calibration_ok)}")


# ══════════════════════════════════════════════════════════════════════════
# MAVLink stream requests
# ══════════════════════════════════════════════════════════════════════════

def request_mavlink_streams(mav_conn) -> None:
    """Set message intervals via MAV_CMD_SET_MESSAGE_INTERVAL (511)."""
    streams = [
        (30,   20000),   # ATTITUDE              50 Hz
        (31,   20000),   # ATTITUDE_QUATERNION   50 Hz
        (83,   20000),   # ATTITUDE_TARGET       50 Hz
        (140,  20000),   # ACTUATOR_CONTROL_TARGET 50 Hz
        (32,   20000),   # LOCAL_POSITION_NED    50 Hz
        (85,   50000),   # POSITION_TARGET_LOCAL_NED 20 Hz
        (36,   20000),   # SERVO_OUTPUT_RAW      50 Hz
        (375,  20000),   # ACTUATOR_OUTPUT_STATUS 50 Hz
        (105,  20000),   # HIGHRES_IMU           50 Hz
        (193, 1000000),  # EKF_STATUS_REPORT     1 Hz
        (253,       0),  # STATUSTEXT            always
        (251,       0),  # NAMED_VALUE_FLOAT     always
        (130, 5000000),  # SYS_STATUS            0.2 Hz
    ]
    for msg_id, interval_us in streams:
        mav_conn.mav.command_long_send(
            mav_conn.target_system,
            mav_conn.target_component,
            511, 0,
            float(msg_id), float(interval_us),
            0, 0, 0, 0, 0)


# ══════════════════════════════════════════════════════════════════════════
# MAVLink message monitor
# ══════════════════════════════════════════════════════════════════════════

async def log_mavlink_messages(
        mav_conn,
        lock: threading.Lock,
        rx_counts: Optional[Dict] = None,
        mav_lock: Optional[threading.Lock] = None) -> None:
    """
    Poll all incoming MAVLink messages and log relevant ones with rate limiting.

    Logged types: ATTITUDE, ATTITUDE_QUATERNION, ATTITUDE_TARGET,
    ACTUATOR_CONTROL_TARGET, LOCAL_POSITION_NED, POSITION_TARGET_LOCAL_NED,
    SERVO_OUTPUT_RAW, ACTUATOR_OUTPUT_STATUS, HIGHRES_IMU, EKF_STATUS_REPORT,
    STATUSTEXT, NAMED_VALUE_FLOAT, DEBUG, DEBUG_VECT, SYS_STATUS,
    COMMAND_LONG, COMMAND_ACK.
    """
    loop = asyncio.get_event_loop()
    _last: dict = {k: 0.0 for k in
                   ("servo_raw", "att_quat", "highres_imu", "act_ctrl", "sys_status")}
    _rx_counts = rx_counts if rx_counts is not None else {}
    rx_lock = mav_lock or threading.Lock()

    def _now() -> float:
        return datetime.datetime.now().timestamp()

    def _process() -> None:
        with rx_lock:
            msg = mav_conn.recv_match(blocking=False)
        if not msg:
            return
        ts = _ts()
        t  = msg.get_type()
        ct = _now()
        _rx_counts[t] = _rx_counts.get(t, 0) + 1

        if t == "ATTITUDE":
            asyncio.create_task(log_line(lock,
                f"{ts} att "
                f"roll={math.degrees(msg.roll):.3f} "
                f"pitch={math.degrees(msg.pitch):.3f} "
                f"yaw={math.degrees(msg.yaw):.3f} "
                f"rollspeed={msg.rollspeed:.4f} "
                f"pitchspeed={msg.pitchspeed:.4f} "
                f"yawspeed={msg.yawspeed:.4f}"))

        elif t == "ATTITUDE_QUATERNION":
            if ct - _last["att_quat"] >= RATE_ATT_QUAT_S:
                asyncio.create_task(log_line(lock,
                    f"{ts} att_quat "
                    f"q=[{msg.q1:.4f},{msg.q2:.4f},{msg.q3:.4f},{msg.q4:.4f}] "
                    f"rs={msg.rollspeed:.4f} ps={msg.pitchspeed:.4f} "
                    f"ys={msg.yawspeed:.4f}"))
                _last["att_quat"] = ct

        elif t == "ATTITUDE_TARGET":
            asyncio.create_task(log_line(lock,
                f"{ts} att_target "
                f"q=[{msg.q[0]:.4f},{msg.q[1]:.4f},{msg.q[2]:.4f},{msg.q[3]:.4f}] "
                f"thrust={msg.thrust:.4f} "
                f"roll_rate={msg.body_roll_rate:.4f} "
                f"pitch_rate={msg.body_pitch_rate:.4f} "
                f"yaw_rate={msg.body_yaw_rate:.4f} "
                f"type_mask={msg.type_mask:#04x}"))

        elif t == "ACTUATOR_CONTROL_TARGET":
            if ct - _last["act_ctrl"] >= RATE_ACTUATOR_CTRL_S:
                c = msg.controls
                asyncio.create_task(log_line(lock,
                    f"{ts} act_ctrl_target group={msg.group_mlx} "
                    f"roll_torque={c[0]:.4f} pitch_torque={c[1]:.4f} "
                    f"yaw_torque={c[2]:.4f} thrust_z={c[3]:.4f} "
                    f"c4={c[4]:.4f} c5={c[5]:.4f} c6={c[6]:.4f} c7={c[7]:.4f}"))
                _last["act_ctrl"] = ct

        elif t == "LOCAL_POSITION_NED":
            asyncio.create_task(log_line(lock,
                f"{ts} local_pos "
                f"x={msg.x:.3f} y={msg.y:.3f} z={msg.z:.3f} "
                f"vx={msg.vx:.3f} vy={msg.vy:.3f} vz={msg.vz:.3f}"))

        elif t == "POSITION_TARGET_LOCAL_NED":
            asyncio.create_task(log_line(lock,
                f"{ts} pos_target "
                f"x={msg.x:.3f} y={msg.y:.3f} z={msg.z:.3f} "
                f"vx={msg.vx:.3f} vy={msg.vy:.3f} vz={msg.vz:.3f} "
                f"yaw={msg.yaw:.3f} yaw_rate={msg.yaw_rate:.3f}"))

        elif t == "SERVO_OUTPUT_RAW":
            if ct - _last["servo_raw"] >= RATE_SERVO_RAW_S:
                asyncio.create_task(log_line(lock,
                    f"{ts} servo_raw "
                    f"ch1={msg.servo1_raw} ch2={msg.servo2_raw} "
                    f"ch3={msg.servo3_raw} ch4={msg.servo4_raw} "
                    f"ch5={msg.servo5_raw} ch6={msg.servo6_raw} "
                    f"ch7={msg.servo7_raw} ch8={msg.servo8_raw}"))
                _last["servo_raw"] = ct

        elif t == "ACTUATOR_OUTPUT_STATUS":
            a = msg.actuator
            n = min(len(a), 16)
            vals = " ".join(f"a{i}={a[i]:.4f}" for i in range(n))
            asyncio.create_task(log_line(lock,
                f"{ts} actuator_out active={msg.active} {vals}"))

        elif t == "HIGHRES_IMU":
            if ct - _last["highres_imu"] >= RATE_HIGHRES_IMU_S:
                asyncio.create_task(log_line(lock,
                    f"{ts} highres_imu "
                    f"ax={msg.xacc:.4f} ay={msg.yacc:.4f} az={msg.zacc:.4f} "
                    f"gx={msg.xgyro:.4f} gy={msg.ygyro:.4f} gz={msg.zgyro:.4f} "
                    f"abs_pressure={msg.abs_pressure:.2f}"))
                _last["highres_imu"] = ct

        elif t == "EKF_STATUS_REPORT":
            asyncio.create_task(log_line(lock,
                f"{ts} ekf flags={msg.flags:#06x} "
                f"vel_var={msg.velocity_variance:.4f} "
                f"pos_var={msg.pos_variance:.4f} "
                f"hgt_var={msg.height_variance:.4f}"))

        elif t == "STATUSTEXT":
            text = msg.text.strip("\x00")
            asyncio.create_task(log_line(lock,
                f"{ts} statustext sev={msg.severity} msg={text}"))

        elif t == "NAMED_VALUE_FLOAT":
            name = msg.name.strip("\x00")
            keywords = ("servo", "tilt", "theta", "err", "int", "sp",
                        "pos", "vel", "thr", "buoy", "torq", "force")
            if any(kw in name.lower() for kw in keywords):
                asyncio.create_task(log_line(lock,
                    f"{ts} px4_debug {name}={msg.value:.6f}"))

        elif t == "DEBUG":
            asyncio.create_task(log_line(lock,
                f"{ts} debug ind={msg.ind} val={msg.value:.6f}"))

        elif t == "DEBUG_VECT":
            name = msg.name.strip("\x00")
            asyncio.create_task(log_line(lock,
                f"{ts} debug_vect {name} "
                f"x={msg.x:.6f} y={msg.y:.6f} z={msg.z:.6f}"))

        elif t == "SYS_STATUS":
            if ct - _last["sys_status"] >= RATE_SYS_STATUS_S:
                asyncio.create_task(log_line(lock,
                    f"{ts} sys_status "
                    f"voltage_mV={msg.voltage_battery} "
                    f"current_cA={msg.current_battery} "
                    f"cpu_load={msg.load}"))
                _last["sys_status"] = ct

        elif t == "COMMAND_LONG":
            asyncio.create_task(log_line(lock,
                f"{ts} cmd_long cmd={msg.command} "
                f"p1={msg.param1:.2f} p2={msg.param2:.2f} p3={msg.param3:.2f}"))

        elif t == "COMMAND_ACK":
            asyncio.create_task(log_line(lock,
                f"{ts} cmd_ack cmd={msg.command} result={msg.result}"))

    while True:
        await loop.run_in_executor(None, _process)
        await asyncio.sleep(0.005)   # ~200 Hz poll, keeps up with 50 Hz streams


async def log_mavlink_rx_summary(lock: threading.Lock, rx_counts: dict) -> None:
    await asyncio.sleep(3.0)
    if not rx_counts:
        await log_line(lock,
            f"{_ts()} mavlink_rx_summary NO_MESSAGES — check MAVLink port "
            f"(use onboard udp:127.0.0.1:14540)")
        return
    parts = " ".join(f"{k}={v}" for k, v in sorted(rx_counts.items()))
    await log_line(lock, f"{_ts()} mavlink_rx_summary {parts}")
    critical = ("ACTUATOR_CONTROL_TARGET", "ATTITUDE_TARGET",
                "SERVO_OUTPUT_RAW", "POSITION_TARGET_LOCAL_NED")
    missing = [c for c in critical if rx_counts.get(c, 0) == 0]
    if missing:
        await log_line(lock,
            f"{_ts()} mavlink_rx_warn missing_critical={','.join(missing)}")


async def log_ros2_rx_summary(ros2: Optional["Px4Ros2Logger"],
                               lock: threading.Lock) -> None:
    await asyncio.sleep(4.0)
    if ros2 is None:
        return
    ros2.log_summary()


# ══════════════════════════════════════════════════════════════════════════
# Parameter snapshot
# ══════════════════════════════════════════════════════════════════════════

async def fetch_and_log_parameters(
        mav_conn,
        lock: threading.Lock,
        mav_lock: Optional[threading.Lock] = None) -> None:
    await log_line(lock, f"{_ts()} === PARAMETER SNAPSHOT ===")
    print("Logging startup parameters from cache…")
    for name in PARAMS_TO_FETCH:
        try:
            value = get_cached_mavlink_param(mav_conn, name)
            if value is None:
                value = await fetch_mavlink_param(
                    mav_conn, name, timeout_s=1.5, mav_lock=mav_lock)
            if value is not None:
                await log_line(lock, f"{_ts()} param {name} = {value:.6f}")
                print(f"  {name} = {value:.6f}")
            else:
                await log_line(lock, f"{_ts()} param {name} = TIMEOUT")
        except Exception as exc:
            await log_line(lock, f"{_ts()} param {name} = ERROR: {exc}")
    await log_line(lock, f"{_ts()} === END PARAMETERS ===")
