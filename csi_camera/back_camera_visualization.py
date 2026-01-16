#!/usr/bin/env python3
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

TOPIC = "/image/back/image_compressed"
HOST = "0.0.0.0"
PORT = 8000

class LatestFrame:
    def __init__(self):
        self._lock = threading.Lock()
        self._bytes = None
        self._mime = "image/jpeg"  # sensible default

    @staticmethod
    def mime_from_format(fmt: str) -> str:
        """Best-effort MIME detection from CompressedImage.format.

        `sensor_msgs/msg/CompressedImage.format` varies by source, but commonly
        contains strings like "jpeg" or "png" (sometimes with extra details).
        """

        f = (fmt or "").strip().lower()
        base = f.split(";", 1)[0].strip()

        if "png" in base:
            return "image/png"
        if "webp" in base:
            return "image/webp"
        if "jpg" in base or "jpeg" in base:
            return "image/jpeg"

        # Unknown/atypical value (e.g., custom encoders). Fall back to a safe
        # default rather than guessing incorrectly.
        return "application/octet-stream"

    def get(self):
        with self._lock:
            return self._bytes, self._mime

    def update(self, data, fmt: str) -> None:
        with self._lock:
            self._bytes = bytes(data)
            self._mime = self.mime_from_format(fmt)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?", 1)[0] != "/image":
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Not found. Use /image")
            return

        data, mime = self.server.latest_frame.get()

        if data is None:
            self.send_response(503)
            self.end_headers()
            self.wfile.write(b"No image received yet.")
            return

        # Handle clients that disconnect mid-response to avoid BrokenPipeError
        try:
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
        except (BrokenPipeError, ConnectionResetError):
            return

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

        # QoS depth=1 keeps only the latest frame (best for real-time preview).
        self._sub = self.create_subscription(CompressedImage, topic, self.ros_cb, 1)
        self.get_logger().info(f"Subscribed to {topic}")

        self._latest_frame = LatestFrame()
        self._server = ThreadingHTTPServer((host, int(port)), Handler)
        self._server.latest_frame = self._latest_frame
        self.get_logger().info(f"HTTP server on http://{host}:{port}/image")

        # Run HTTP server in background thread so rclpy can spin
        self._thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._thread.start()

    def ros_cb(self, msg: CompressedImage):
        self._latest_frame.update(msg.data, msg.format)

    def destroy_node(self):
        # Clean shutdown
        try:
            self._server.shutdown()
        except Exception as e:
            self.get_logger().warning(f"Error shutting down server: {e}")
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
