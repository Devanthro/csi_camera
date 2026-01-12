#!/usr/bin/env python3
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

TOPIC = "/image/back/image_compressed"
HOST = "0.0.0.0"
PORT = 8000

# Shared state (latest frame)
_latest_lock = threading.Lock()
_latest_bytes = None
_latest_mime = "image/jpeg"  # default


def _mime_from_format(fmt: str) -> str:
    f = (fmt or "").lower()
    if "png" in f:
        return "image/png"
    # most common for CompressedImage is jpeg
    return "image/jpeg"


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?", 1)[0] != "/image":
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Not found. Use /image")
            return

        with _latest_lock:
            data = _latest_bytes
            mime = _latest_mime

        if data is None:
            self.send_response(503)
            self.end_headers()
            self.wfile.write(b"No image received yet.")
            return

        self.send_response(200)
        self.send_header("Content-Type", mime)
        # Prevent caching so the browser actually refreshes
        self.send_header(
            "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0"
        )
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format, *args):
        # quiet server logs (comment out to enable)
        return


class CompressedImageHttpServer(Node):
    def __init__(self):
        super().__init__("compressed_image_http_server")

        self.declare_parameter("topic", TOPIC)
        self.declare_parameter("host", HOST)
        self.declare_parameter("port", PORT)

        topic = self.get_parameter("topic").get_parameter_value().string_value
        host = self.get_parameter("host").get_parameter_value().string_value
        port = self.get_parameter("port").get_parameter_value().integer_value

        self._sub = self.create_subscription(
            CompressedImage, topic, self.ros_cb, 1
        )
        self.get_logger().info(f"Subscribed to {topic}")

        self._server = ThreadingHTTPServer((host, int(port)), Handler)
        self.get_logger().info(f"HTTP server on http://{host}:{port}/image")

        # Run HTTP server in background thread so rclpy can spin
        self._thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._thread.start()

    def ros_cb(self, msg: CompressedImage):
        global _latest_bytes, _latest_mime
        mime = _mime_from_format(msg.format)
        with _latest_lock:
            _latest_bytes = bytes(msg.data)
            _latest_mime = mime

    def destroy_node(self):
        # Clean shutdown
        try:
            self._server.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = CompressedImageHttpServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
