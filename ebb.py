import serial
import time
import logging
import threading

logger = logging.getLogger(__name__)

STEPS_PER_MM = 80
PEN_HEIGHT_MIN = 7500
PEN_HEIGHT_MAX = 28000
PEN_UP_DELAY = 300
PEN_DOWN_DELAY = 300


class EBB:
    def __init__(self, port, baudrate=9600, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._lock = threading.Lock()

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

    def pen_up(self):
        self.send(f"SP,1,{PEN_UP_DELAY}")

    def pen_down(self):
        self.send(f"SP,0,{PEN_DOWN_DELAY}")

    def set_pen_height(self, value):
        value = max(0.0, min(1.0, value))
        ebb_val = int(PEN_HEIGHT_MIN + value * (PEN_HEIGHT_MAX - PEN_HEIGHT_MIN))
        self.send(f"SC,4,{ebb_val}")

    def stepper_move(self, duration_ms, axis1_steps, axis2_steps):
        if duration_ms < 1:
            duration_ms = 1
        self.send(f"SM,{int(duration_ms)},{int(axis1_steps)},{int(axis2_steps)}")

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
