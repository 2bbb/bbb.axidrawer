import glob
import logging
import os
import signal
import threading

from config import SERIAL_PORT, SERIAL_BAUDRATE, SERIAL_TIMEOUT, OSC_HOST, OSC_PORT, OSC_REPLY_HOST, OSC_REPLY_PORT
from ebb import EBB
from osc_server import create_osc_server
from plotter import Plotter

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger(__name__)


def find_serial_port():
    candidates = sorted(glob.glob('/dev/tty.usbmodem*'))
    if candidates:
        logger.info("Auto-detected serial port: %s", candidates[0])
        return candidates[0]
    logger.warning("No /dev/tty.usbmodem* found, falling back to config: %s", SERIAL_PORT)
    return SERIAL_PORT


def main():
    port = find_serial_port()
    ebb = EBB(port, SERIAL_BAUDRATE, SERIAL_TIMEOUT)

    logger.info("Connecting to EBB at %s ...", port)
    try:
        ebb.connect()
    except Exception as e:
        logger.error("Failed to connect to EBB: %s", e)
        os._exit(1)

    ebb.enable_motors()
    ebb.pen_up()

    plotter = Plotter(ebb)
    plotter.start()

    server = create_osc_server(plotter, OSC_HOST, OSC_PORT, OSC_REPLY_HOST, OSC_REPLY_PORT)

    _shutdown_done = False

    def shutdown(signum, frame):
        nonlocal _shutdown_done
        if _shutdown_done:
            return
        _shutdown_done = True
        logger.info("Shutting down...")
        plotter.stop()
        if ebb._serial:
            ebb.pen_up()
            ebb.disable_motors()
            ebb.disconnect()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    logger.info("Ready. Listening on osc://%s:%d", OSC_HOST, OSC_PORT)
    logger.info("1. Move arm to home (bottom-left)")
    logger.info("2. Send /calibrate to set current position as (0,0)")
    logger.info("Commands: /move x y | /rmove dx dy | /pen 0|1 | /pen_height 0-1 | /speed mm/s | /home | /motors 0|1 | /calibrate | /status")
    server.serve_forever()


if __name__ == "__main__":
    main()
