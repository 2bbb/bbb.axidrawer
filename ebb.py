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
        # Pen-down height in mm (0 = lowest / most contact, PEN_TRAVEL_MM = highest).
        self.pen_height_mm = PEN_TRAVEL_MM / 2
        # How much the pen lifts above pen_height_mm when going up (mm).
        self.pen_lift_mm = PEN_LIFT_MM_DEFAULT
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
        """Convert mm to EBB servo units."""
        fraction = max(0.0, min(1.0, mm / self.PEN_TRAVEL_MM))
        return int(PEN_HEIGHT_MIN + fraction * (PEN_HEIGHT_MAX - PEN_HEIGHT_MIN))

    def calc_pen_delay(self):
        """Estimated servo travel time for pen lift + buffer."""
        lift_fraction = self.pen_lift_mm / self.PEN_TRAVEL_MM
        return max(10, int(lift_fraction * PEN_SERVO_FULL_MS) + self.pen_delay_buffer_ms)

    def pen_up(self):
        self.send(f"SP,1,{self.calc_pen_delay()}")

    def pen_down(self):
        self.send(f"SP,0,{self.calc_pen_delay()}")

    def set_pen_height(self, height_mm, lift_mm=None):
        """Set pen-down (SC,4) and pen-up (SC,5) positions.

        height_mm: pen-down position in mm (0 = lowest, PEN_TRAVEL_MM = highest).
        lift_mm:   how much to lift above height_mm for pen-up (default: self.pen_lift_mm).
        SC,5 is always above SC,4, so pen-up can never be below pen-down.
        """
        height_mm = max(0.0, min(PEN_TRAVEL_MM, float(height_mm)))
        if lift_mm is not None:
            self.pen_lift_mm = max(0.1, float(lift_mm))
        self.pen_height_mm = height_mm
        down_ebb = self._mm_to_ebb(height_mm)
        up_ebb   = min(PEN_HEIGHT_MAX, self._mm_to_ebb(height_mm + self.pen_lift_mm))
        self.send(f"SC,4,{down_ebb}")
        self.send(f"SC,5,{up_ebb}")
        logger.debug("Pen height: %.2fmm (down=%d) lift=%.2fmm (up=%d)",
                     height_mm, down_ebb, self.pen_lift_mm, up_ebb)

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
