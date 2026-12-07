import sys, cv2
run, out = sys.argv[1], sys.argv[2]; ts = [float(t) for t in sys.argv[3].split(",")]
import os; os.makedirs(out, exist_ok=True)
for cam in ("wrist", "overhead", "diagonal"):
    cap = cv2.VideoCapture(f"{run}/{cam}.mp4"); n = cap.get(cv2.CAP_PROP_FRAME_COUNT); fps = cap.get(cv2.CAP_PROP_FPS)
    for t in ts:
        cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000.0); ok, fr = cap.read()
        if ok:
            cv2.imwrite(f"{out}/{cam}_{t:05.1f}.jpg", fr)
    print(cam, "frames", int(n), "fps", round(fps, 1), "length", round(n / max(fps, 1), 1), "s")
