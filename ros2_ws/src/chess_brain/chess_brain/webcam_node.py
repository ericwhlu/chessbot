"""Publish a USB webcam (V4L2, through OpenCV) as sensor_msgs/Image, for vision_adapter_node.

    ros2 run chess_brain webcam_node --ros-args -p device:=0 -p rate:=2.0

The course image has no camera driver (no usb_cam, no v4l2_camera); OpenCV is in it. The container
must be started with the camera device (``--device /dev/video0``).

Parameters: ``device`` (index or path, default 0), ``width`` / ``height`` (default 1920 x 1080: the
board's 30 mm tags are about 45 px wide there at 0.9 m), ``fourcc`` (default MJPG, needed for full
resolution over USB 2 on a C920), ``rate`` (frames published per second, default 2.0),
``topic`` (default chessbot/camera/image), ``frame_id`` (default camera).

The camera is read in its own thread, continuously, so the published frame is always the newest
(OpenCV otherwise hands out frames that waited in the driver's buffer).

A frame whose last two rows are equal is dropped: that is an MJPG frame that arrived incomplete
(the decoder repeats the last row it got down to the bottom edge). On the lab bench about 3 frames in
100 were like that at 1920 x 1080.
"""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class WebcamNode(Node):
    def __init__(self):
        super().__init__("webcam")
        import cv2

        self.declare_parameter("device", "0")
        self.declare_parameter("width", 1920)
        self.declare_parameter("height", 1080)
        self.declare_parameter("fourcc", "MJPG")
        self.declare_parameter("rate", 2.0)
        self.declare_parameter("topic", "chessbot/camera/image")
        self.declare_parameter("frame_id", "camera")

        device = str(self.get_parameter("device").value).strip()
        if device.isdigit():   # a camera index: ask V4L2 directly (OpenCV tries GStreamer first otherwise)
            self._cam = cv2.VideoCapture(int(device), cv2.CAP_V4L2)
        else:
            self._cam = cv2.VideoCapture(device)
        if not self._cam.isOpened():
            raise RuntimeError(f"cannot open camera {device!r} (is the device passed to the container?)")
        fourcc = str(self.get_parameter("fourcc").value).strip()
        if len(fourcc) == 4:
            self._cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self._cam.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter("width").value))
        self._cam.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter("height").value))
        self._frame_id = str(self.get_parameter("frame_id").value)

        self._lock = threading.Lock()
        self._frame = None
        self._incomplete = 0
        self._running = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

        topic = str(self.get_parameter("topic").value)
        self._pub = self.create_publisher(Image, topic, 1)
        rate = max(0.1, float(self.get_parameter("rate").value))
        self.create_timer(1.0 / rate, self._publish)
        w = int(self._cam.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self._cam.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f"webcam {device} at {w} x {h}, publishing on '{topic}' at {rate:g} Hz")

    def _read_loop(self) -> None:
        failures = 0
        while self._running:
            ok, frame = self._cam.read()
            if ok and frame.shape[0] > 1 and (frame[-1] == frame[-2]).all():
                self._incomplete += 1          # an incomplete MJPG frame: wait for the next one
                continue
            if ok:
                failures = 0
                with self._lock:
                    self._frame = frame
            else:
                failures += 1
                if failures in (10, 100) or failures % 1000 == 0:
                    self.get_logger().warning(f"camera read failed {failures} times in a row")
                time.sleep(0.05)

    def _publish(self) -> None:
        with self._lock:
            frame = self._frame
            self._frame = None
        if frame is None:
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.height, msg.width = int(frame.shape[0]), int(frame.shape[1])
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self._pub.publish(msg)

    def shutdown(self) -> None:
        self._running = False
        self._reader.join(timeout=2.0)
        self._cam.release()
        if self._incomplete:
            self.get_logger().info(f"{self._incomplete} incomplete camera frames were dropped")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = WebcamNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
