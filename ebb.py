import serial
import time
import logging
import threading

logger = logging.getLogger(__name__)

STEPS_PER_MM = 80
PEN_HEIGHT_MIN = 7500
PEN_HEIGHT_MAX = 28000
# Physical travel of the pen tip across the full servo range (mm).
# Approximate for AxiDraw SE/A3 — measure empirically if accuracy matters:
#   lower pen to just touch paper → note that as 0mm reference.
PEN_TRAVEL_MM = 6.0
# Default lift above pen-down position (mm).
PEN_LIFT_MM_DEFAULT = 1.0
# Time (ms) for servo to travel the full physical range (empirical constant).
PEN_SERVO_FULL_MS = 400


class EBB:
    def __init__(self, port, baudrate=9600, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._lock = threading.Lock()

        # Physical travel range — can be overridden after construction for calibration.
        self.PEN_TRAVEL_MM = PEN_TRAVEL_MM
        # Pen positions in mm measured from the TOP of the travel range.
        #   0mm = pen fully lifted (highest)
        #   PEN_TRAVEL_MM = pen fully down (most contact)
        # pen_up_mm < pen_down_mm always.
        self.pen_up_mm   = 1.0   # pen-up position
        self.pen_down_mm = 3.5   # pen-down position (drawing)
        # Extra buffer (ms) added on top of estimated servo travel time.
        self.pen_delay_buffer_ms = 50

    def connect(self):
        self._serial = serial.Serial(
            self.port, baudrate=self.baudrate, timeout=self.timeout
        )
        time.sleep(0.1)
        self._serial.reset_input_buffer()
        self._serial.reset_output_buffer()
        ver = self.query("V")
        logger.info("EBB connected: %s", ver.strip())

    def disconnect(self):
        if self._serial and self._serial.is_open:
            self._serial.close()
            self._serial = None

    def send(self, cmd):
        with self._lock:
            self._serial.write((cmd + "\r").encode())
            logger.debug("TX: %s", cmd)

    def query(self, cmd):
        with self._lock:
            self._serial.write((cmd + "\r").encode())
            logger.debug("TX: %s", cmd)
            resp = self._serial.readline().decode().strip()
            logger.debug("RX: %s", resp)
            return resp

    def enable_motors(self, microstep=1):
        self.send(f"EM,{microstep},{microstep}")

    def disable_motors(self):
        self.send("EM,0,0")

    def _mm_to_ebb(self, mm):
        """Convert mm-from-top to EBB servo units.
        Standard AxiDraw: higher EBB = longer pulse = pen physically HIGHER (more lifted).
        0mm from top = pen fully up   → PEN_HEIGHT_MAX (highest EBB = pen up).
        PEN_TRAVEL_MM from top = pen fully down → PEN_HEIGHT_MIN (lowest EBB = pen down).
        """
        fraction = max(0.0, min(1.0, mm / self.PEN_TRAVEL_MM))
        return int(PEN_HEIGHT_MAX - fraction * (PEN_HEIGHT_MAX - PEN_HEIGHT_MIN))

    def calc_pen_delay(self):
        """Estimated servo travel time (pen_down_mm - pen_up_mm) + buffer."""
        lift_mm = max(0.1, self.pen_down_mm - self.pen_up_mm)
        return max(10, int((lift_mm / self.PEN_TRAVEL_MM) * PEN_SERVO_FULL_MS) + self.pen_delay_buffer_ms)

    def pen_up(self):
        self.send(f"SP,1,{self.calc_pen_delay()}")

    def pen_down(self):
        self.send(f"SP,0,{self.calc_pen_delay()}")

    def set_pen_positions(self, pen_down_mm: float, pen_up_mm: float):
        """Set pen-down (SC,4) and pen-up (SC,5) servo positions.

        pen_up_mm:   distance from top of travel when pen is lifted (smaller = pen higher).
        pen_down_mm: distance from top of travel when drawing (larger = pen lower / more contact).
        Requires pen_down_mm > pen_up_mm.

        Example: pen_up=1.0mm, pen_down=3.5mm → 2.5mm of lift between strokes.
        """
        pen_up_mm   = max(0.0, min(self.PEN_TRAVEL_MM, float(pen_up_mm)))
        pen_down_mm = max(pen_up_mm + 0.1, min(self.PEN_TRAVEL_MM, float(pen_down_mm)))
        self.pen_up_mm   = pen_up_mm
        self.pen_down_mm = pen_down_mm
        up_ebb   = self._mm_to_ebb(pen_up_mm)
        down_ebb = self._mm_to_ebb(pen_down_mm)
        # SP,0 → SC,5 (pen_down uses this) → must hold down_ebb (low value = pen down)
        # SP,1 → SC,4 (pen_up uses this)  → must hold up_ebb   (high value = pen up)
        self.send(f"SC,4,{up_ebb}")
        self.send(f"SC,5,{down_ebb}")
        logger.debug("Pen: up=%.1fmm (SC4=%d)  down=%.1fmm (SC5=%d)  lift=%.1fmm  delay=%dms",
                     pen_up_mm, up_ebb, pen_down_mm, down_ebb,
                     pen_down_mm - pen_up_mm, self.calc_pen_delay())

    def stepper_move(self, duration_ms, axis1_steps, axis2_steps):
        if duration_ms < 1:
            duration_ms = 1
        self.send(f"SM,{int(duration_ms)},{int(axis1_steps)},{int(axis2_steps)}")

    def linear_move(self, rate1, steps1, accel1, rate2, steps2, accel2, clear=3):
        """LM command: EBB firmware handles step timing via accumulator.
        rate = steps_per_sec * (2^31 / 25000)
        accel = rate delta per 40µs tick (0 = constant velocity)
        clear: 0=keep accum, 1=clear axis1, 2=clear axis2, 3=clear both
        """
        self.send(f"LM,{int(rate1)},{int(steps1)},{int(accel1)}"
                  f",{int(rate2)},{int(steps2)},{int(accel2)},{clear}")

    def is_moving(self):
        resp = self.query("QM")
        parts = resp.split(",")
        if len(parts) >= 3:
            return parts[1] == "1" or parts[2] == "1"
        return False

    def wait_until_idle(self, poll_interval=0.01):
        while self.is_moving():
            time.sleep(poll_interval)

    def query_position(self):
        resp = self.query("QS")
        parts = resp.split(",")
        if len(parts) >= 2:
            return int(parts[0]), int(parts[1])
        return None, None

    def reset_and_reconnect(self):
        self.send("R")
        self.disconnect()
        time.sleep(1.5)
        self.connect()
