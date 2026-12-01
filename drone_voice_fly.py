"""
VOICE -> STRICT COMMAND -> SAFETY VALIDATOR -> ARDUPILOT (real flight version)

Run:  python drone_voice_flight.py
Needs in the same folder: drone_voice_sim.py, mavlink_bridge_flight.py

REAL_FLIGHT = False : dry run. Everything is parsed and validated, nothing is sent.
REAL_FLIGHT = True  : commands are really sent. For SITL first, then the real drone.
                      PROPS ON, open area, someone holding the RC transmitter.

Only these exact phrases work (numbers optional, default 2):
  take off [N]      -> asks for confirmation, then say "confirm" within 8 s
  confirm / cancel
  land              (always works)
  emergency / abort (always works, switches to LAND; the real kill is the RC switch)
  stop / hover / hold
  forward|back|left|right|up|down [N]     (also: ahead, backward, climb, descend)
  turn left|right [degrees]
  return home / home
"""
import queue
import re
import threading
import time

import mavlink_bridge_flight as br
import drone_voice_sim as sim

REAL_FLIGHT = False
PORT = 14560            # must match Mission Planner (Ctrl+F, Mavlink, TCP, Listen)
SHOW_WINDOW = False     # False = no simulator window, everything in the command prompt

# ---- conservative limits for the first flights ----
sim.MAX_ALT = 8         # metres
sim.MIN_ALT = 1
sim.MAX_STEP = 3        # metres per command
sim.GEOFENCE = 15       # metres from the takeoff point
br.MAX_TAKEOFF = sim.MAX_ALT
br.DRY_RUN = not REAL_FLIGHT
sim.VEHICLE_ADDRESS = f"tcp:127.0.0.1:{PORT}"
sim.Vehicle = br.Vehicle
sim.USE_VOICE = True

CONFIRM_WINDOW = 8      # seconds to say "confirm" after "take off"
DEFAULT_STEP = 2

NUM = "|".join([r"\d+"] + list(sim.WORD_NUMS))


def to_int(s, default):
    if s is None:
        return default
    return int(s) if s.isdigit() else sim.WORD_NUMS[s]


def strict_parse(text):
    """Exact phrases only. Anything else returns None and is ignored."""
    t = re.sub(r"[^a-z0-9 ]", " ", text.lower())
    t = re.sub(r"\b(please|go|fly|move|meters?|metres?|m|degrees?|by|to)\b", " ", t)
    t = " ".join(t.split())

    simple = {"confirm": "confirm", "cancel": "cancel", "land": "land",
              "emergency": "emergency", "abort": "emergency",
              "stop": "hover", "hover": "hover", "hold": "hover",
              "home": "home", "return home": "home"}
    if t in simple:
        return {"action": simple[t]}

    m = re.fullmatch(rf"(?:take off|takeoff)(?: ({NUM}))?", t)
    if m:
        return {"action": "takeoff", "value": to_int(m.group(1), DEFAULT_STEP)}

    m = re.fullmatch(rf"turn (left|right)(?: ({NUM}))?", t)
    if m:
        deg = to_int(m.group(2), 90)
        if deg > 180:
            return None
        return {"action": "rotate", "value": -deg if m.group(1) == "left" else deg}

    names = {"forward": "forward", "ahead": "forward", "back": "backward",
             "backward": "backward", "left": "left", "right": "right",
             "up": "up", "climb": "up", "down": "down", "descend": "down"}
    m = re.fullmatch(rf"({'|'.join(names)})(?: ({NUM}))?", t)
    if m:
        return {"action": names[m.group(1)],
                "value": to_int(m.group(2), DEFAULT_STEP)}
    return None


class FlightSim(sim.DroneSim):
    pending = None          # (takeoff cmd, expiry time)
    origin = (0.0, 0.0)     # takeoff point in the vehicle's local frame

    # ---- command pipeline ----
    def handle_text(self, text):
        self.say(f"You: {text}")
        cmd = strict_parse(text)
        if cmd is None:
            self.say("   -> not an exact command, ignored")
            return
        a = cmd["action"]
        if a == "cancel":
            self.pending = None
            self.say("   cancelled")
            return
        if a == "confirm":
            self.do_confirm()
            return
        self.pending = None             # any other command drops a pending takeoff
        self.say(f"   command: {cmd}")

        if not self.vehicle:
            self.say("   no vehicle connection: command ignored")
            return
        if a not in ("land", "emergency"):
            if not self.vehicle.link_ok():
                self.say("   REJECTED: no recent heartbeat from the vehicle")
                return
            ok, why = sim.validate(cmd, self.target)
            if not ok:
                self.say(f"   REJECTED by safety validator: {why}")
                return
        if a == "takeoff":
            ok, why = self.vehicle.preflight()
            if not ok:
                self.say(f"   REJECTED preflight: {why}")
                return
            self.pending = (cmd, time.time() + CONFIRM_WINDOW)
            self.say(f"   say 'confirm' within {CONFIRM_WINDOW} s to take off to "
                     f"{cmd['value']} m, or 'cancel'")
            return
        self.send(cmd)

    def do_confirm(self):
        if not self.pending or time.time() > self.pending[1]:
            self.pending = None
            self.say("   nothing to confirm (none pending, or it expired)")
            return
        cmd = self.pending[0]
        self.pending = None
        ok, why = sim.validate(cmd, self.target)     # state may have changed
        if not ok:
            self.say(f"   REJECTED by safety validator: {why}")
            return
        self.send(cmd)

    def send(self, cmd):
        """Send to the vehicle; update the target ONLY if the vehicle accepted."""
        try:
            ok, msg = self.vehicle.execute(cmd)
        except Exception as e:
            ok, msg = False, str(e)
        if ok:
            sim.apply(cmd, self.target)
            self.say(f"   accepted by vehicle: {msg}")
        else:
            self.say(f"   REFUSED by vehicle: {msg}")

    # ---- telemetry decides the flying state, not the script ----
    def sync_state(self, v):
        t = self.target
        t.flying = v.armed and v.alt > 0.5
        if t.flying:
            t.z = v.alt
            t.heading = v.heading
            if v.have_local:
                t.x, t.y = v.east - self.origin[0], v.north - self.origin[1]
        else:
            t.z = 0.0
            t.x = t.y = 0.0
            self.origin = (v.east, v.north)

    def tick(self):
        v = self.vehicle
        if v:
            try:
                v.poll()
                for txt in v.pop_texts():
                    self.say(f"   [vehicle] {txt}")
                self.sync_state(v)
            except Exception as e:
                print("telemetry error:", e)
        if self.pending and time.time() > self.pending[1]:
            self.pending = None
            self.say("   takeoff request expired")
        super().tick()


class ConsoleSim:
    """Same logic as FlightSim, but no window: everything runs in the command prompt."""
    pending = None
    origin = (0.0, 0.0)
    handle_text = FlightSim.handle_text
    do_confirm = FlightSim.do_confirm
    send = FlightSim.send
    sync_state = FlightSim.sync_state
    listen_loop = sim.DroneSim.listen_loop      # microphone thread

    def __init__(self):
        self.inbox = queue.Queue()
        self.target = sim.State()
        self.vehicle = None
        try:
            self.vehicle = br.Vehicle(sim.VEHICLE_ADDRESS)
        except Exception as e:
            print(f"No vehicle connection ({e}). Commands will be ignored.")

    def say(self, msg):
        print(msg)

    def type_loop(self):
        while True:
            try:
                self.inbox.put(input())
            except EOFError:
                return

    def run(self):
        if sim.USE_VOICE:
            try:
                import speech_recognition  # noqa: F401
                threading.Thread(target=self.listen_loop, daemon=True).start()
            except ImportError:
                print("SpeechRecognition not installed: typed commands only.")
        threading.Thread(target=self.type_loop, daemon=True).start()
        self.say("Ready. Say or type: take off 2   (Ctrl+C quits, it does NOT land the drone)")
        try:
            while True:
                v = self.vehicle
                if v:
                    v.poll()
                    for txt in v.pop_texts():
                        self.say(f"   [vehicle] {txt}")
                    self.sync_state(v)
                if self.pending and time.time() > self.pending[1]:
                    self.pending = None
                    self.say("   takeoff request expired")
                while not self.inbox.empty():
                    self.handle_text(self.inbox.get())
                time.sleep(0.03)
        except KeyboardInterrupt:
            print("\nStopped. The drone keeps its current mode: land it with the RC if airborne.")


if __name__ == "__main__":
    if REAL_FLIGHT:
        ans = input("REAL FLIGHT. Props on, area clear, RC transmitter in hand? "
                    "Type FLY to continue: ")
        if ans.strip() != "FLY":
            raise SystemExit("cancelled")
    (FlightSim if SHOW_WINDOW else ConsoleSim)().run()