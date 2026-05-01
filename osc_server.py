import logging
from pythonosc import dispatcher as osc_dispatcher
from pythonosc import osc_server
from pythonosc import udp_client
from plotter import Plotter

logger = logging.getLogger(__name__)


def create_osc_server(plotter: Plotter, host, port, reply_host, reply_port):
    disp = osc_dispatcher.Dispatcher()
    reply = udp_client.SimpleUDPClient(reply_host, reply_port)

    def on_move(address, *args):
        if len(args) >= 2:
            plotter.enqueue_move(float(args[0]), float(args[1]))

    def on_rmove(address, *args):
        if len(args) >= 2:
            plotter.enqueue_relative_move(float(args[0]), float(args[1]))

    def on_pen(address, *args):
        if len(args) >= 1:
            plotter.enqueue_pen(int(args[0]))

    def on_pen_height(address, *args):
        if len(args) >= 1:
            plotter.enqueue_pen_height(float(args[0]))

    def on_pen_delay_buffer(address, *args):
        if len(args) >= 1:
            plotter.enqueue_pen_delay_buffer(int(args[0]))

    def on_speed(address, *args):
        if len(args) >= 1:
            plotter.enqueue_speed(float(args[0]))

    def on_home(address, *args):
        plotter.enqueue_pen(False)
        plotter.enqueue_home()

    def on_motors(address, *args):
        if len(args) >= 1:
            plotter.enqueue_motors(int(args[0]))

    def on_calibrate(address, *args):
        plotter.enqueue_calibrate()

    def on_status(address, *args):
        s = plotter.get_status()
        reply.send_message("/status", [
            s["x"], s["y"], int(s["pen_down"]), s["speed"],
            s["pen_height"], s["pen_delay_buffer_ms"], s["pen_delay_ms"],
        ])
        logger.info(
            "Status: (%.1f, %.1f) pen=%s speed=%.1f height=%.3f delay=%dms",
            s["x"], s["y"], s["pen_down"], s["speed"],
            s["pen_height"], s["pen_delay_ms"],
        )

    disp.map("/move", on_move)
    disp.map("/rmove", on_rmove)
    disp.map("/pen", on_pen)
    disp.map("/pen_height", on_pen_height)
    disp.map("/pen_delay_buffer", on_pen_delay_buffer)
    disp.map("/speed", on_speed)
    disp.map("/home", on_home)
    disp.map("/motors", on_motors)
    disp.map("/calibrate", on_calibrate)
    disp.map("/status", on_status)

    server = osc_server.ThreadingOSCUDPServer((host, port), disp)
    logger.info("OSC server listening on %s:%d", host, port)
    return server
