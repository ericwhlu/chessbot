"""Where do the orange pieces stand? One webcam frame, the board's four tags as the scale. Camera only."""
import cv2, numpy as np, os, sys
out = sys.argv[1]
cam = cv2.VideoCapture(0); cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920); cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), cv2.aruco.DetectorParameters())
best = None
for k in range(30):
    ok, frame = cam.read()
    if not ok or k < 8: continue
    corners, ids, _ = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    n = 0 if ids is None else len(set(int(i) for i in ids.ravel()) & {0, 1, 2, 3})
    if best is None or n > best[0]: best = (n, frame, corners, ids)
    if n == 4: break
cam.release()
n, frame, corners, ids = best
cv2.imwrite(out + "-raw.png", frame); cv2.imwrite(out + "-view.jpg", cv2.resize(frame, (960, 540)), [cv2.IMWRITE_JPEG_QUALITY, 80])
print("tags decoded:", n)
if n < 4: sys.exit(2)
c = {int(i): q.reshape(4, 2).mean(axis=0) for q, i in zip(corners, ids.ravel())}
H = cv2.getPerspectiveTransform(np.float32([c[0], c[1], c[2], c[3]]), np.float32([[-60, 20], [380, 20], [380, 300], [-60, 300]]))
mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), (3, 85, 55), (32, 255, 255))
num, lab, stats, cent = cv2.connectedComponentsWithStats(mask)
found = 0
for i in range(1, num):
    if stats[i, cv2.CC_STAT_AREA] < 150: continue
    X, Y = cv2.perspectiveTransform(np.float32([[cent[i]]]), H)[0, 0]
    if not (-80 <= X <= 400 and 0 <= Y <= 320): continue
    found += 1
    f, rk = int(X // 40), 8 - int(Y // 40)
    if 0 <= f < 8:
        print(f"piece on {'abcdefgh'[f]}{rk}: {X - (f * 40 + 20):+.1f} mm towards the h-file, {Y - ((8 - rk) * 40 + 20):+.1f} mm towards rank 1 from the square's centre (area {stats[i, cv2.CC_STAT_AREA]} px)")
    else:
        print(f"piece beside the board: X {X:.0f} mm, Y {Y:.0f} mm (area {stats[i, cv2.CC_STAT_AREA]} px)")
print("pieces on the sheet:", found)
