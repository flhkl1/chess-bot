import sys, cv2, json
d = sys.argv[1]; ts = [float(t) for t in sys.argv[2].split(",")]
ev = [json.loads(l) for l in open(f"{d}/events.jsonl")]
for view in ("overhead", "diagonal", "wrist"):
    cap = cv2.VideoCapture(f"{d}/{view}.mp4")
    n, fps = cap.get(cv2.CAP_PROP_FRAME_COUNT), cap.get(cv2.CAP_PROP_FPS)
    print(view, "frames", int(n), "fps", round(fps, 1), "duration", round(n / max(fps, 1), 1), "s")
    for t in ts:
        cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000.0); ok, f = cap.read()
        if ok:
            cv2.imwrite(f"{d}/v_{view}_{t:.1f}.jpg", f)
