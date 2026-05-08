import logging
import math
import queue
import threading
import time
from ebb import EBB, STEPS_PER_MM

# LM accumulator constant: steps/sec → EBB rate value
_LM_ACCUM = 0x80000000  # 2^31
_LM_CLOCK = 25000       # EBB internal clock Hz

# Sleep this fraction of move duration before returning to worker loop.
# The remaining fraction is "borrowed" so the next LM command can be queued
# in EBB FIFO before the current move finishes — eliminating stop-start.
_LOOKAHEAD_FACTOR = 0.90


def _steps_to_rate(steps, duration_s):
    """Convert (steps, duration_s) to EBB LM rate value."""
    if duration_s <= 0 or steps == 0:
        return 0
    return int(abs(steps) / duration_s * _LM_ACCUM / _LM_CLOCK)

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
        self.motors_enabled = False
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
        in_stroke = False  # True while drawing consecutive moves (pen down)
        while self._running:
            try:
                cmd = self._cmd_queue.get(timeout=0.05)
            except queue.Empty:
                in_stroke = False
                continue

            # First move of a stroke clears EBB accumulator; subsequent moves
            # keep it (clear=0) so the FIFO transition is velocity-continuous.
            if cmd[0] == "move":
                clear = 0 if in_stroke else 3
                self._execute(cmd, clear=clear)
                in_stroke = True
            else:
                in_stroke = False
                self._execute(cmd)

    def _execute(self, cmd, clear=3):
        name = cmd[0]
        if name == "move":
            self._do_move(cmd[1], cmd[2], clear=clear)
        elif name == "home":
            self._do_home()
        elif name == "pen":
            self._do_pen(cmd[1])
        elif name == "pen_positions":
            self._do_pen_positions(cmd[1], cmd[2])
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
                self.motors_enabled = True
                logger.info("Motors ON  (motors_enabled → True)")
            else:
                self.ebb.disable_motors()
                self.motors_enabled = False
                logger.info("Motors OFF (motors_enabled → False)")
        elif name == "calibrate":
            self.ebb.reset_and_reconnect()
            self.ebb.enable_motors()
            self.ebb.pen_up()
            with self._lock:
                self.x = 0
                self.y = 0
            logger.info("Calibrated - position reset to (0,0)")
        elif name == "set_origin":
            with self._lock:
                self.x = 0
                self.y = 0
            logger.info("Origin set to current position (0,0)")

    def _do_move(self, target_x, target_y, clear=3):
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
        duration_s = max(0.001, min(60.0, dist / self.speed))

        rate1 = _steps_to_rate(motor1, duration_s)
        rate2 = _steps_to_rate(motor2, duration_s)

        logger.debug(
            "LM: (%.1f,%.1f)->(%.1f,%.1f) dist=%.2fmm dur=%.0fms r1=%d r2=%d",
            self.x, self.y, target_x, target_y, dist, duration_s * 1000, rate1, rate2,
        )

        # Send LM; EBB queues it in FIFO if a move is already running.
        # clear=3 on first segment, clear=0 on subsequent to keep accumulator
        # continuity and reduce micro-stops at segment boundaries.
        self.ebb.linear_move(rate1, int(motor1), 0, rate2, int(motor2), 0, clear)

        # Sleep only LOOKAHEAD_FACTOR of the duration. The worker loop will
        # fetch the next command and dispatch it before this move finishes,
        # so EBB FIFO never empties mid-stroke.
        time.sleep(duration_s * _LOOKAHEAD_FACTOR)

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

    def _do_pen_positions(self, pen_down_mm, pen_up_mm):
        self.ebb.set_pen_positions(pen_down_mm, pen_up_mm)
        logger.info("Pen positions: up=%.2fmm down=%.2fmm → calc delay: %dms",
                    self.ebb.pen_up_mm, self.ebb.pen_down_mm, self.ebb.calc_pen_delay())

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
        logger.info("Home: (%.1f, %.1f) -> (0, 0) dist=%.1fmm", self.x, self.y, dist)
        duration_s = max(0.001, min(60.0, dist / self.speed))
        rate1 = _steps_to_rate(motor1, duration_s)
        rate2 = _steps_to_rate(motor2, duration_s)
        self.ebb.linear_move(rate1, int(motor1), 0, rate2, int(motor2), 0, clear=3)
        time.sleep(duration_s)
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

    def enqueue_pen_positions(self, pen_down_mm, pen_up_mm):
        self._cmd_queue.put(("pen_positions", float(pen_down_mm), float(pen_up_mm)))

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

    def enqueue_set_origin(self):
        """Set current physical position as (0, 0) without moving or resetting EBB."""
        self._cmd_queue.put(("set_origin",))

    def get_status(self):
        with self._lock:
            return {
                "x": self.x,
                "y": self.y,
                "pen_down": self.pen_is_down,
                "motors_enabled": self.motors_enabled,
                "speed": self.speed,
                "pen_up_mm": self.ebb.pen_up_mm,
                "pen_down_mm": self.ebb.pen_down_mm,
                "pen_travel_mm": self.ebb.PEN_TRAVEL_MM if hasattr(self.ebb, 'PEN_TRAVEL_MM') else 6.0,
                "pen_delay_buffer_ms": self.ebb.pen_delay_buffer_ms,
                "pen_delay_ms": self.ebb.calc_pen_delay(),
            }

