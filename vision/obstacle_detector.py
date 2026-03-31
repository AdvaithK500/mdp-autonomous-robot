"""
obstacle_detector.py
Real-time obstacle detection and avoidance for the NTU MDP autonomous robot.

Processes camera frames to detect obstacles and generate motion commands
matching the STM32 10-byte UART protocol (see docs/uart_protocol.md).

Hardware context:
  - STM32F4 receives commands via UART3 (DMA-buffered)
  - Robot also has HC-SR04 ultrasonic (front) + Sharp IR (sides)
  - This vision layer adds a second independent obstacle detection channel

Usage:
  python obstacle_detector.py                     # webcam, no serial
  python obstacle_detector.py --port COM5         # webcam + STM32 on COM5
  python obstacle_detector.py --port /dev/ttyUSB0 --source video.mp4
"""

import cv2
import numpy as np
import argparse
import time
from dataclasses import dataclass
from enum import Enum
from typing import Optional
try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False


# ── UART Protocol Constants (mirrors app_parser.h / app_parser.c) ────────────
START_CHAR  = ord('S')
END_CHAR    = ord('E')
CMD_CHAR    = ord('C')
MOTOR_CHAR  = ord('M')
FWD_CHAR    = ord('F')
BWD_CHAR    = ord('B')
LEFT_CHAR   = ord('L')
RIGHT_CHAR  = ord('R')
HALT_CHAR   = ord('H')
LINEAR_CHAR = ord('V')
NULL_CHAR   = ord('X')
BAUD_RATE   = 115200
FRAME_LEN   = 10


# ── Detection zones (fraction of frame width) ─────────────────────────────────
ZONE_NEAR   = 0.25    # >25% frame area → immediate halt
ZONE_MEDIUM = 0.10    # 10–25% → slow / steer
ZONE_FAR    = 0.03    # 3–10% → warn only


class ObstacleZone(Enum):
    CLEAR  = "CLEAR"
    FAR    = "FAR"
    MEDIUM = "MEDIUM"
    NEAR   = "NEAR"


@dataclass
class DetectionResult:
    zone:           ObstacleZone
    contours_left:  list
    contours_right: list
    contours_centre:list
    frame_area:     int
    largest_area:   float
    annotated_frame: np.ndarray


# ── UART frame builder ────────────────────────────────────────────────────────

def build_uart_frame(direction: int, arg: int = 0,
                     modifier1: int = NULL_CHAR,
                     modifier2: int = NULL_CHAR) -> bytes:
    """
    Build a 10-byte motor command frame for the STM32 UART parser.

    Frame layout (from app_parser.c):
      [0] START   [1] CMD_CHAR  [2] MOTOR_CHAR  [3] direction
      [4-6] arg   [7] modifier1 [8] modifier2   [9] END
    """
    arg_bytes = f"{arg:03d}".encode("ascii")   # e.g. 090 → b'090'
    frame = bytes([
        START_CHAR, CMD_CHAR, MOTOR_CHAR, direction,
        arg_bytes[0], arg_bytes[1], arg_bytes[2],
        modifier1, modifier2,
        END_CHAR,
    ])
    assert len(frame) == FRAME_LEN, f"Frame length error: {len(frame)}"
    return frame


HALT_FRAME      = build_uart_frame(HALT_CHAR,  arg=0)
FWD_SLOW_FRAME  = build_uart_frame(FWD_CHAR,   arg=50)
FWD_NORM_FRAME  = build_uart_frame(FWD_CHAR,   arg=90)
LEFT_FRAME      = build_uart_frame(LEFT_CHAR,  arg=30)
RIGHT_FRAME     = build_uart_frame(RIGHT_CHAR, arg=30)


# ── Vision pipeline ──────────────────────────────────────────────────────────

class ObstacleDetector:
    """
    Frame-by-frame obstacle detector using background subtraction
    and contour analysis.

    The detector divides each frame into three vertical zones
    (left / centre / right) and classifies obstacles by area
    relative to the total frame area.

    Design matches the robot's hardware sensing layout:
      - HC-SR04 (front, centre)   → vision centre zone reinforces
      - Sharp IR left/right       → vision left/right zones reinforce
    """

    def __init__(self, history: int = 120, var_threshold: float = 40.0):
        self.bg_subtractor = cv2.createBackgroundSubtractorMOG2(
            history=history,
            varThreshold=var_threshold,
            detectShadows=False,
        )
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        # Colour coding for zones
        self.zone_colours = {
            "left":   (255, 140, 0),    # orange
            "centre": (0,   80, 255),   # blue
            "right":  (0,  200, 100),   # green
        }
        self.alert_colour = {
            ObstacleZone.CLEAR:  (50,  200, 50),
            ObstacleZone.FAR:    (200, 200, 0),
            ObstacleZone.MEDIUM: (200, 100, 0),
            ObstacleZone.NEAR:   (0,   0,  220),
        }

    def detect(self, frame: np.ndarray) -> DetectionResult:
        h, w = frame.shape[:2]
        area  = h * w
        third = w // 3
        annotated = frame.copy()

        # ── Background subtraction ─────────────────────────────────────────
        fg_mask = self.bg_subtractor.apply(frame)
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_OPEN,  self.kernel)
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, self.kernel)

        # ── Contour detection ──────────────────────────────────────────────
        contours, _ = cv2.findContours(
            fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        MIN_AREA = area * 0.005    # ignore tiny noise
        contours = [c for c in contours if cv2.contourArea(c) > MIN_AREA]

        # ── Zone assignment ────────────────────────────────────────────────
        left_c, centre_c, right_c = [], [], []
        largest_area = 0.0

        for c in contours:
            cx = int(cv2.moments(c)["m10"] / (cv2.moments(c)["m00"] + 1e-5))
            ca = cv2.contourArea(c)
            largest_area = max(largest_area, ca)

            if cx < third:
                left_c.append(c)
                col = self.zone_colours["left"]
            elif cx > 2 * third:
                right_c.append(c)
                col = self.zone_colours["right"]
            else:
                centre_c.append(c)
                col = self.zone_colours["centre"]

            cv2.drawContours(annotated, [c], -1, col, 2)
            x, y, bw, bh = cv2.boundingRect(c)
            cv2.rectangle(annotated, (x, y), (x+bw, y+bh), col, 1)
            cv2.putText(annotated, f"{ca/area*100:.1f}%",
                        (x, y-4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)

        # ── Zone classification ────────────────────────────────────────────
        ratio = largest_area / area
        if ratio >= ZONE_NEAR:
            zone = ObstacleZone.NEAR
        elif ratio >= ZONE_MEDIUM:
            zone = ObstacleZone.MEDIUM
        elif ratio >= ZONE_FAR:
            zone = ObstacleZone.FAR
        else:
            zone = ObstacleZone.CLEAR

        # ── HUD overlay ───────────────────────────────────────────────────
        self._draw_hud(annotated, zone, ratio, w, h, third)

        return DetectionResult(
            zone=zone,
            contours_left=left_c,
            contours_right=right_c,
            contours_centre=centre_c,
            frame_area=area,
            largest_area=largest_area,
            annotated_frame=annotated,
        )

    def _draw_hud(self, frame, zone, ratio, w, h, third):
        col = self.alert_colour[zone]

        # Zone dividers
        cv2.line(frame, (third, 0),   (third, h),   (80, 80, 80), 1)
        cv2.line(frame, (2*third, 0), (2*third, h), (80, 80, 80), 1)

        # Zone labels
        for label, x in [("L", 10), ("C", third+10), ("R", 2*third+10)]:
            cv2.putText(frame, label, (x, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (120,120,120), 1)

        # Status bar
        cv2.rectangle(frame, (0, h-32), (w, h), (20, 20, 20), -1)
        cv2.putText(frame, f"Zone: {zone.value}  |  Largest: {ratio*100:.1f}%",
                    (8, h-10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1)

        # Border alert for NEAR
        if zone == ObstacleZone.NEAR:
            cv2.rectangle(frame, (0, 0), (w-1, h-1), col, 3)


# ── Command arbiter ───────────────────────────────────────────────────────────

class CommandArbiter:
    """
    Translates a DetectionResult into a UART frame for the STM32.

    Logic:
      CLEAR  → forward at normal speed
      FAR    → forward at normal speed (warning only)
      MEDIUM → forward slow; steer away from largest obstacle zone
      NEAR   → halt immediately
    """

    def __init__(self, cooldown_s: float = 0.15):
        self._last_sent  = 0.0
        self._last_frame = HALT_FRAME
        self.cooldown_s  = cooldown_s

    def get_command(self, result: DetectionResult) -> Optional[bytes]:
        now = time.monotonic()
        if now - self._last_sent < self.cooldown_s:
            return None                 # rate-limit

        if result.zone == ObstacleZone.NEAR:
            frame = HALT_FRAME

        elif result.zone == ObstacleZone.MEDIUM:
            # Steer away from the side with more obstacle area
            left_area  = sum(cv2.contourArea(c) for c in result.contours_left)
            right_area = sum(cv2.contourArea(c) for c in result.contours_right)
            centre_area= sum(cv2.contourArea(c) for c in result.contours_centre)

            if centre_area > left_area and centre_area > right_area:
                frame = HALT_FRAME      # centre-blocked, stop
            elif left_area > right_area:
                frame = RIGHT_FRAME     # obstacle left → steer right
            else:
                frame = LEFT_FRAME      # obstacle right → steer left

        else:   # CLEAR or FAR
            frame = FWD_NORM_FRAME

        if frame != self._last_frame:   # only send on change
            self._last_frame = frame
            self._last_sent  = now
            return frame
        return None


# ── Serial interface ──────────────────────────────────────────────────────────

class RobotSerial:
    def __init__(self, port: str, baud: int = BAUD_RATE):
        if not SERIAL_AVAILABLE:
            raise ImportError("pyserial not installed: pip install pyserial")
        self.ser = serial.Serial(port, baud, timeout=0.1)
        print(f"Serial connected: {port} @ {baud}")

    def send(self, frame: bytes) -> bool:
        try:
            self.ser.write(frame)
            return True
        except serial.SerialException as e:
            print(f"Serial error: {e}")
            return False

    def close(self):
        if self.ser.is_open:
            self.ser.write(HALT_FRAME)   # safety: halt on disconnect
            self.ser.close()


# ── Main loop ─────────────────────────────────────────────────────────────────

def run(source: int | str = 0, port: Optional[str] = None,
        show: bool = True, save: Optional[str] = None):

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video source: {source}")

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    print(f"Source: {w}×{h} @ {fps:.0f} fps")

    detector = ObstacleDetector()
    arbiter  = CommandArbiter()
    robot    = RobotSerial(port) if port else None

    writer = None
    if save:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(save, fourcc, fps, (w, h))

    frame_count = 0
    t0 = time.monotonic()

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break

            result  = detector.detect(frame)
            command = arbiter.get_command(result)

            if command and robot:
                robot.send(command)

            if writer:
                writer.write(result.annotated_frame)

            if show:
                cv2.imshow("MDP Obstacle Detector", result.annotated_frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

            frame_count += 1

    finally:
        elapsed = time.monotonic() - t0
        print(f"\nProcessed {frame_count} frames in {elapsed:.1f}s "
              f"({frame_count/elapsed:.1f} fps)")
        if robot:
            robot.close()
        cap.release()
        if writer:
            writer.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="MDP Robot obstacle detector")
    parser.add_argument("--source", default="0",
                        help="Camera index (0) or video file path")
    parser.add_argument("--port",   default=None,
                        help="Serial port for STM32 (e.g. COM5 or /dev/ttyUSB0)")
    parser.add_argument("--save",   default=None,
                        help="Output video path (e.g. output.mp4)")
    parser.add_argument("--no-show", action="store_true",
                        help="Disable display window (headless mode)")
    args = parser.parse_args()

    source = int(args.source) if args.source.isdigit() else args.source
    run(source=source, port=args.port,
        show=not args.no_show, save=args.save)
