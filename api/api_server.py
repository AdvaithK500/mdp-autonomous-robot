"""
api_server.py — REST API for the NTU MDP autonomous robot.

Wraps the STM32 UART protocol in HTTP endpoints so the robot
can be controlled from any client over WiFi (Raspberry Pi ↔ router).

Endpoints:
  POST /move          { "direction": "fwd|bwd|left|right|halt", "arg": 0-999 }
  GET  /sensors       Returns latest yaw + ultrasonic distance
  GET  /status        Returns busy flag (0 or 1)
  POST /calibrate     Trigger gyro recalibration
  POST /halt          Emergency stop

Usage:
  pip install flask pyserial
  python api_server.py --port COM5
  python api_server.py --port /dev/ttyUSB0 --host 0.0.0.0
"""

import time
import argparse
import threading
from typing import Optional

try:
    import serial
except ImportError:
    raise ImportError("pip install pyserial")

from flask import Flask, jsonify, request

# ── UART Protocol (mirrors app_parser.c / app_parser.h) ──────────────────────
START_CHAR  = ord('S')
END_CHAR    = ord('E')
CMD_CHAR    = ord('C')
REQ_CHAR    = ord('R')
MOTOR_CHAR  = ord('M')
SENSOR_CHAR = ord('s')
FWD_CHAR    = ord('F')
BWD_CHAR    = ord('B')
LEFT_CHAR   = ord('L')
RIGHT_CHAR  = ord('R')
HALT_CHAR   = ord('H')
LINEAR_CHAR = ord('V')
NULL_CHAR   = ord('X')

GY_Z_CHAR   = ord('z')
ULTRA_CHAR  = ord('u')
BUSY_CHAR   = ord('?')

DIRECTION_MAP = {
    "fwd":   FWD_CHAR,
    "bwd":   BWD_CHAR,
    "left":  LEFT_CHAR,
    "right": RIGHT_CHAR,
    "halt":  HALT_CHAR,
}


def build_cmd_frame(direction: int, arg: int = 0,
                    mod1: int = NULL_CHAR, mod2: int = NULL_CHAR) -> bytes:
    arg_b = f"{arg:03d}".encode("ascii")
    return bytes([START_CHAR, CMD_CHAR, MOTOR_CHAR, direction,
                  arg_b[0], arg_b[1], arg_b[2], mod1, mod2, END_CHAR])


def build_req_frame(sensor_id: int) -> bytes:
    pad = NULL_CHAR
    return bytes([START_CHAR, REQ_CHAR, SENSOR_CHAR, sensor_id,
                  pad, pad, pad, pad, pad, END_CHAR])


HALT_FRAME = build_cmd_frame(HALT_CHAR)
CALIB_FRAME = bytes([START_CHAR, CMD_CHAR, MOTOR_CHAR, ord('c'),
                     ord('0'), ord('0'), ord('0'),
                     NULL_CHAR, NULL_CHAR, END_CHAR])


# ── Serial manager ────────────────────────────────────────────────────────────

class RobotSerial:
    def __init__(self, port: str, baud: int = 115200):
        self.ser  = serial.Serial(port, baud, timeout=0.2)
        self.lock = threading.Lock()
        print(f"Connected to STM32 on {port} @ {baud}")

    def send(self, frame: bytes) -> bool:
        with self.lock:
            try:
                self.ser.write(frame)
                return True
            except serial.SerialException:
                return False

    def query(self, frame: bytes) -> Optional[str]:
        """Send a sensor request frame and read the response line."""
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write(frame)
                resp = self.ser.readline().decode("ascii", errors="ignore").strip()
                return resp if resp else None
            except serial.SerialException:
                return None

    def close(self):
        self.send(HALT_FRAME)
        self.ser.close()


# ── Flask app ─────────────────────────────────────────────────────────────────

app  = Flask(__name__)
robot: Optional[RobotSerial] = None


@app.route("/move", methods=["POST"])
def move():
    """
    POST /move
    Body: { "direction": "fwd|bwd|left|right|halt", "arg": 90, "linear": false }
    """
    data = request.get_json(silent=True) or {}
    direction_str = str(data.get("direction", "halt")).lower()
    arg = int(data.get("arg", 90))
    linear = bool(data.get("linear", False))

    if direction_str not in DIRECTION_MAP:
        return jsonify({"error": f"Unknown direction: {direction_str}"}), 400

    d_char = DIRECTION_MAP[direction_str]
    mod1   = LINEAR_CHAR if linear else NULL_CHAR
    frame  = build_cmd_frame(d_char, arg=arg, mod1=mod1)

    ok = robot.send(frame) if robot else False
    return jsonify({
        "direction": direction_str,
        "arg": arg,
        "frame_hex": frame.hex(),
        "sent": ok,
    })


@app.route("/halt", methods=["POST"])
def halt():
    ok = robot.send(HALT_FRAME) if robot else False
    return jsonify({"halted": ok})


@app.route("/sensors", methods=["GET"])
def sensors():
    yaw_raw  = robot.query(build_req_frame(GY_Z_CHAR))   if robot else None
    dist_raw = robot.query(build_req_frame(ULTRA_CHAR))  if robot else None

    def safe_float(s):
        try:
            return float(s)
        except (TypeError, ValueError):
            return None

    return jsonify({
        "yaw_deg":      safe_float(yaw_raw),
        "distance_cm":  safe_float(dist_raw),
        "timestamp":    time.time(),
    })


@app.route("/status", methods=["GET"])
def status():
    busy_raw = robot.query(build_req_frame(BUSY_CHAR)) if robot else None
    busy = None
    if busy_raw in ("0", "1"):
        busy = int(busy_raw)
    return jsonify({
        "busy": busy,
        "connected": robot is not None,
    })


@app.route("/calibrate", methods=["POST"])
def calibrate():
    ok = robot.send(CALIB_FRAME) if robot else False
    return jsonify({"calibrating": ok})


@app.route("/", methods=["GET"])
def index():
    return jsonify({
        "service": "MDP Robot REST API",
        "endpoints": ["/move", "/halt", "/sensors", "/status", "/calibrate"],
        "protocol": "STM32 UART 10-byte frame @ 115200 baud",
    })


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    global robot
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True,
                        help="Serial port (COM5 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--api-port", type=int, default=5000)
    args = parser.parse_args()

    robot = RobotSerial(args.port, args.baud)
    try:
        app.run(host=args.host, port=args.api_port, debug=False)
    finally:
        robot.close()


if __name__ == "__main__":
    main()
