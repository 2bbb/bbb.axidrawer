import serial
import time
import logging
import threading

logger = logging.getLogger(__name__)

STEPS_PER_MM = 80
PEN_HEIGHT_MIN = 7500
PEN_HEIGHT_MAX = 28000
# Time (ms) for servo to travel the full 0→1 range (empirical constant).
PEN_SERVO_FULL_MS = 400


class EBB:
    def __init__(self, port, baudrate=9600, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._lock = threading.Lock()

        # Pen-down servo position (0.0–1.0); pen-up is fixed at 1.0.
        self.pen_down_pos = 0.5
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

    def calc_pen_delay(self):
        """Estimated pen delay: travel from pen_down_pos to 1.0 (up) + buffer."""
        travel = 1.0 - self.pen_down_pos
        return max(10, int(travel * PEN_SERVO_FULL_MS) + self.pen_delay_buffer_ms)

    def pen_up(self):
        self.send(f"SP,1,{self.calc_pen_delay()}")

    def pen_down(self):
        self.send(f"SP,0,{self.calc_pen_delay()}")

    def set_pen_height(self, value):
        """Set pen-down servo position (SC,4). value: 0.0–1.0."""
        value = max(0.0, min(1.0, value))
        self.pen_down_pos = value
        ebb_val = int(PEN_HEIGHT_MIN + value * (PEN_HEIGHT_MAX - PEN_HEIGHT_MIN))
        self.send(f"SC,4,{ebb_val}")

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
