"""Watch the camera topic for N frames and say why the detector refuses a frame (run in the container)."""
import sys, time, rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from chess_brain.vision_adapter import image_to_bgr
from chess_brain.tag_color_detector import _find_tags, square_shares, _dark, DEFAULTS

n_frames = int(sys.argv[1])
rclpy.init(); node = Node("why_none"); got = []
node.create_subscription(Image, "chessbot/camera/image", lambda m: got.append(m), 1)
seen = 0; stats = {"ok": 0, "tags": 0, "blob": 0, "grey": 0}; worst_grey = 0.0; worst_blob = 0.0
while seen < n_frames:
    rclpy.spin_once(node, timeout_sec=2.0)
    if not got: continue
    m = got.pop(); got.clear(); seen += 1
    img = image_to_bgr(m.height, m.width, m.encoding, m.step, m.data)
    tags = _find_tags(cv2, cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if not all(t in tags for t in (0, 1, 2, 3)):
        stats["tags"] += 1; print(f"frame {seen}: tags seen {sorted(tags)}"); cv2.imwrite(f"/tmp/none_{seen}.png", img); continue
    shares, greys, blobs, _ = square_shares(img)
    g = max(v for k, v in greys.items() if _dark(k)); b = max(blobs) if blobs else 0
    worst_grey = max(worst_grey, g); worst_blob = max(worst_blob, b)
    if b > DEFAULTS["max_blob_mm2"]: stats["blob"] += 1; print(f"frame {seen}: blob {b:.0f} mm2"); cv2.imwrite(f"/tmp/none_{seen}.png", img)
    elif g >= DEFAULTS["occluded_fraction"]: stats["grey"] += 1; print(f"frame {seen}: grey {g:.2f} on {max((v, k) for k, v in greys.items() if _dark(k))[1]}"); cv2.imwrite(f"/tmp/none_{seen}.png", img)
    else: stats["ok"] += 1
print(stats, "| worst grey share on a dark square", round(worst_grey, 3), "| largest blob", round(worst_blob))
node.destroy_node(); rclpy.shutdown()
