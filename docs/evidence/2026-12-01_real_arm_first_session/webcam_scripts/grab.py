import sys, cv2, numpy as np
out = sys.argv[1]
cam = cv2.VideoCapture(0)
assert cam.isOpened(), "cannot open camera 0"
cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920); cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
for _ in range(12): cam.grab()
ok, frame = cam.read(); cam.release()
assert ok, "no frame"
cv2.imwrite(out + "-raw.png", frame)
h, w = frame.shape[:2]
print("frame", w, "x", h, "| mean brightness", round(float(frame.mean()), 1))
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), cv2.aruco.DetectorParameters())
corners, ids, rejected = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
view = frame.copy()
if ids is not None:
    cv2.aruco.drawDetectedMarkers(view, corners, ids)
    for q, i in sorted(zip(corners, ids.ravel()), key=lambda t: t[1]):
        p = q.reshape(4, 2); c = p.mean(axis=0)
        print(f"tag {i}: centre ({c[0]:.0f}, {c[1]:.0f}) px, side {np.linalg.norm(p[0]-p[1]):.0f} px")
else:
    print("no tags found")
print("rejected candidates:", len(rejected))
small = cv2.resize(view, (w // 2, h // 2))
cv2.imwrite(out + "-view.jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 80])
