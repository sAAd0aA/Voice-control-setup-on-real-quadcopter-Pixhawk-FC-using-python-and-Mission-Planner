"""
MAVLink bridge for a REAL Pixhawk running ArduCopter.
Same interface as mavlink_bridge.py, with extra safety layers:
  - DRY_RUN: prints what it WOULD send, sends nothing (start here)
  - its own hard limits, independent of the simulator's validator
  - refuses to run on PX4 (commands are ArduPilot-specific)
  - refuses to move the drone unless it is in GUIDED mode, so if the pilot
    switches to Loiter/Stabilize, the script cannot take control back
  - pre-flight check (GPS, satellites, battery) and verified arming
  - link watchdog: no command is sent if the drone's heartbeat is missing

Switch to it by changing ONE line in drone_voice_sim.py:
    from mavlink_bridge_real import Vehicle
"""
import time
from pymavlink import mavutil

# ---------------- SETTINGS ----------------
DRY_RUN = True          # True = send nothing. Set False only for the real test.
HARD_MAX_ALT = 8        # metres, second line of defence
HARD_MAX_STEP = 4       # metres per command
MIN_SATS = 8
MIN_BATTERY = 40        # percent
HEARTBEAT_TIMEOUT = 5   # seconds
# ------------------------------------------

POSITION_ONLY = 3576    # type_mask: use x,y,z only
GCS = mavutil.mavlink.MAV_TYPE_GCS


class Vehicle:
    def __init__(self, conn="tcp:127.0.0.1:14550", baud=115200):
        self.m = mavutil.mavlink_connection(conn, baud=baud)
        print("Waiting for the vehicle's heartbeat...")
        hb = self._wait_vehicle_heartbeat(10)
        if hb is None:
            raise RuntimeError("no heartbeat: is Mission Planner forwarding on this port?")
        if hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            raise RuntimeError("this bridge supports ArduPilot only (PX4 or other detected)")
        self.m.target_system = hb.get_srcSystem()
        self.m.target_component = hb.get_srcComponent()
        print(f"Connected to ArduPilot vehicle (system {self.m.target_system})"
              f"{'  [DRY RUN: nothing will be sent]' if DRY_RUN else ''}")
        if not DRY_RUN:
            self.m.mav.request_data_stream_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    # ---------- helpers ----------
    def _wait_vehicle_heartbeat(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if hb is not None and hb.type != GCS:
                return hb
        return None

    def _do(self, text, action):
        if DRY_RUN:
            print(f"[DRY RUN] would: {text}")
        else:
            action()

    def _mode(self):
        return self.m.flightmode

    def set_mode(self, mode):
        self.m.set_mode(self.m.mode_mapping()[mode])
        end = time.time() + 4
        while time.time() < end:
            self._wait_vehicle_heartbeat(1)
            if self._mode() == mode:
                return
        raise RuntimeError(f"could not enter {mode} mode")

    def preflight_ok(self):
        gps = self.m.recv_match(type="GPS_RAW_INT", blocking=True, timeout=5)
        if gps is None:
            return False, "no GPS data received (telemetry stream off?)"
        if gps.fix_type < 3:
            return False, "no 3D GPS fix yet"
        if gps.satellites_visible < MIN_SATS:
            return False, f"only {gps.satellites_visible} satellites (need {MIN_SATS})"
        st = self.m.recv_match(type="SYS_STATUS", blocking=True, timeout=5)
        if st is not None and 0 <= st.battery_remaining < MIN_BATTERY:
            return False, f"battery at {st.battery_remaining}% (need {MIN_BATTERY}%)"
        return True, "ok"

    def arm(self, timeout=6):
        self.m.arducopter_arm()
        end = time.time() + timeout
        while time.time() < end:
            self._wait_vehicle_heartbeat(1)
            if self.m.motors_armed():
                return
        raise RuntimeError("arming refused: read the PreArm message in Mission Planner")

    def _check_limits(self, a, v):
        if a == "takeoff" and v > HARD_MAX_ALT:
            raise RuntimeError(f"hard limit: takeoff above {HARD_MAX_ALT} m")
        if a in ("up", "down", "forward", "backward", "left", "right") and v > HARD_MAX_STEP:
            raise RuntimeError(f"hard limit: step above {HARD_MAX_STEP} m")

    # ---------- main entry ----------
    def execute(self, cmd):
        a, v = cmd["action"], cmd.get("value", 0)

        if a == "emergency":                 # never blocked by checks
            self._do("LAND (emergency)", lambda: self.set_mode("LAND"))
            return
        if self._wait_vehicle_heartbeat(HEARTBEAT_TIMEOUT) is None:
            raise RuntimeError("lost link to the vehicle: command NOT sent")
        self._check_limits(a, v)

        if a == "takeoff":
            ok, why = self.preflight_ok()
            if not ok:
                raise RuntimeError(f"pre-flight check failed: {why}")
            self._do(f"GUIDED, arm, take off to {v} m", lambda: self._takeoff(v))
        elif a == "land":
            self._do("LAND", lambda: self.set_mode("LAND"))
        elif a == "home":
            self._do("RTL (return to launch)", lambda: self.set_mode("RTL"))
        else:
            # moves need GUIDED: if the pilot took over, we do not fight them
            if self._mode() != "GUIDED":
                raise RuntimeError(f"drone is in {self._mode()}, not GUIDED: not sending")
            if a == "hover":
                self._do("hold position", lambda: self._move(0, 0, 0))
            elif a == "rotate":
                self._do(f"rotate {v} degrees", lambda: self._rotate(v))
            else:
                fwd = {"forward": v, "backward": -v}.get(a, 0)
                right = {"right": v, "left": -v}.get(a, 0)
                up = {"up": v, "down": -v}.get(a, 0)
                self._do(f"move forward {fwd} right {right} up {up} m",
                         lambda: self._move(fwd, right, up))

    # ---------- raw actions ----------
    def _takeoff(self, alt):
        self.set_mode("GUIDED")
        self.arm()
        # must start within ~15 s of arming or the motors disarm
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)

    def _move(self, forward, right, up):
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, POSITION_ONLY,
            forward, right, -up, 0, 0, 0, 0, 0, 0, 0, 0)

    def _rotate(self, degrees):
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
            abs(degrees), 20, 1 if degrees > 0 else -1, 1, 0, 0, 0)