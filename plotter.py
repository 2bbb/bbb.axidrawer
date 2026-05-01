import logging
import math
import queue
import threading
import time
from ebb import EBB, STEPS_PER_MM

logger = logging.getLogger(__name__)

A3_WIDTH_MM = 430.0
A3_HEIGHT_MM = 297.0
DEFAULT_SPEED = 50.0


class Plotter:
    def __init__(self, ebb: EBB):
        self.ebb = ebb
        self.x = 0.0
        self.y = 0.0
        self.speed = DEFAULT_SPEED
        self.pen_is_down = False
        self._cmd_queue = queue.Queue()
        self._worker_thread = None
        self._running = False
        self._lock = threading.Lock()

    def start(self):
        self._running = True
        self._worker_thread = threading.Thread(target=self._worker, daemon=True)
        self._worker_thread.start()

    def stop(self):
        self._running = False
        if self._worker_thread:
            self._worker_thread.join(timeout=2)

    def _worker(self):
        while self._running:
            try:
                cmd = self._cmd_queue.get(timeout=0.05)
            except queue.Empty:
                continue
            self._execute(cmd)

    def _execute(self, cmd):
        name = cmd[0]
        if name == "move":
            self._do_move(cmd[1], cmd[2])
        elif name == "home":
            self._do_home()
        elif name == "pen":
            self._do_pen(cmd[1])
        elif name == "pen_height":
            self._do_pen_height(cmd[1])
        elif name == "pen_delay_buffer":
            self.ebb.pen_delay_buffer_ms = max(0, int(cmd[1]))
            logger.info("Pen delay buffer: %dms → calc delay: %dms",
                        self.ebb.pen_delay_buffer_ms, self.ebb.calc_pen_delay())
        elif name == "speed":
            self.speed = max(1.0, min(380.0, cmd[1]))
            logger.info("Speed set: %.1f mm/s", self.speed)
        elif name == "motors":
            if cmd[1]:
                self.ebb.enable_motors()
                logger.info("Motors ON")
            else:
                self.ebb.disable_motors()
                logger.info("Motors OFF")
        elif name == "calibrate":
            self.ebb.reset_and_reconnect()
            self.ebb.enable_motors()
            self.ebb.pen_up()
            with self._lock:
                self.x = 0
                self.y = 0
            logger.info("Calibrated - position reset to (0,0)")

    def _do_move(self, target_x, target_y):
        target_x = max(0, min(A3_WIDTH_MM, target_x))
        target_y = max(0, min(A3_HEIGHT_MM, target_y))

        with self._lock:
            dx = target_x - self.x
            dy = target_y - self.y

        dist = math.hypot(dx, dy)
        if dist < 0.01:
            return

        steps_x = dx * STEPS_PER_MM
        steps_y = dy * STEPS_PER_MM
        motor1 = steps_x + steps_y
        motor2 = steps_x - steps_y
        duration_ms = (dist / self.speed) * 1000.0
        duration_ms = max(1, min(60000, duration_ms))

        logger.info(
            "Move: (%.1f, %.1f) -> (%.1f, %.1f) dist=%.1fmm dur=%.0fms m1=%d m2=%d",
            self.x, self.y, target_x, target_y, dist, duration_ms, motor1, motor2,
        )

        self.ebb.stepper_move(duration_ms, motor1, motor2)
        time.sleep(duration_ms / 1000.0)

        with self._lock:
            self.x = target_x
            self.y = target_y

    def _do_pen(self, state):
        if state:
            self.ebb.pen_down()
            self.pen_is_down = True
            logger.info("Pen DOWN (delay=%dms)", self.ebb.calc_pen_delay())
        else:
            self.ebb.pen_up()
            self.pen_is_down = False
            logger.info("Pen UP (delay=%dms)", self.ebb.calc_pen_delay())

    def _do_pen_height(self, value):
        self.ebb.set_pen_height(value)
        logger.info("Pen height: %.3f → calc delay: %dms",
                    value, self.ebb.calc_pen_delay())

    def _do_home(self):
        with self._lock:
            dx = 0 - self.x
            dy = 0 - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.01:
            return
        steps_x = dx * STEPS_PER_MM
        steps_y = dy * STEPS_PER_MM
        motor1 = steps_x + steps_y
        motor2 = steps_x - steps_y
        duration_ms = (dist / self.speed) * 1000.0
        duration_ms = max(1, min(60000, duration_ms))
        logger.info("Home: (%.1f, %.1f) -> (0, 0) dist=%.1fmm dur=%.0fms",
                    self.x, self.y, dist, duration_ms)
        self.ebb.stepper_move(duration_ms, motor1, motor2)
        time.sleep(duration_ms / 1000.0)
        with self._lock:
            self.x = 0
            self.y = 0

    def enqueue_move(self, x, y):
        self._cmd_queue.put(("move", x, y))

    def enqueue_relative_move(self, dx, dy):
        with self._lock:
            self._cmd_queue.put(("move", self.x + dx, self.y + dy))

    def enqueue_pen(self, state):
        self._cmd_queue.put(("pen", bool(state)))

    def enqueue_pen_height(self, value):
        self._cmd_queue.put(("pen_height", float(value)))

    def enqueue_pen_delay_buffer(self, value):
        self._cmd_queue.put(("pen_delay_buffer", int(value)))

    def enqueue_speed(self, value):
        self._cmd_queue.put(("speed", float(value)))

    def enqueue_home(self):
        self._cmd_queue.put(("home",))

    def enqueue_motors(self, state):
        self._cmd_queue.put(("motors", bool(state)))

    def enqueue_calibrate(self):
        self._cmd_queue.put(("calibrate",))

    def get_status(self):
        with self._lock:
            return {
                "x": self.x,
                "y": self.y,
                "pen_down": self.pen_is_down,
                "speed": self.speed,
                "pen_height": self.ebb.pen_down_pos,
                "pen_delay_buffer_ms": self.ebb.pen_delay_buffer_ms,
                "pen_delay_ms": self.ebb.calc_pen_delay(),
            }
