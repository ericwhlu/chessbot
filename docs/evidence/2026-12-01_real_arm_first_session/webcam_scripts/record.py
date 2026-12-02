import sys, time, os, cv2
out, seconds = sys.argv[1], float(sys.argv[2]); os.makedirs(out, exist_ok=True)
cam = cv2.VideoCapture(0); assert cam.isOpened(), "cannot open camera 0"
cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920); cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
t0 = time.time(); last = -1.0; n = 0
while time.time() - t0 < seconds:
    ok, frame = cam.read()
    if not ok: break
    t = time.time() - t0
    if t - last >= 0.5:
        cv2.imwrite(os.path.join(out, f"t{t:06.1f}_{time.strftime('%H%M%S')}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 80]); last = t; n += 1
cam.release(); print("frames saved:", n, "in", out)
