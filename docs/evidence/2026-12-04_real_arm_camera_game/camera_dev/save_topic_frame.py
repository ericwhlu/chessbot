"""Save one frame of the camera topic (run inside the container; the webcam node holds the camera)."""
import sys, rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from chess_brain.vision_adapter import image_to_bgr
from chess_brain.tag_color_detector import detect, square_shares

out = sys.argv[1]
rclpy.init()
node = Node("frame_saver")
got = []
node.create_subscription(Image, "chessbot/camera/image", lambda m: got.append(m), 1)
while not got:
    rclpy.spin_once(node, timeout_sec=5.0)
m = got[-1]
img = image_to_bgr(m.height, m.width, m.encoding, m.step, m.data)
cv2.imwrite(out + "-raw.png", img)
r = detect(img)
print("detect:", None if r is None else (len(r), " ".join(r)))
g = square_shares(img)
if g:
    shares, greys, blobs, view = g
    cv2.imwrite(out + "-board.jpg", view)
    print("shares >= 0.03:", {k: round(v, 2) for k, v in sorted(shares.items()) if v >= 0.03 and k[1] in "3456"})
    print("largest blob mm2:", round(max(blobs)) if blobs else 0)
node.destroy_node(); rclpy.shutdown()
