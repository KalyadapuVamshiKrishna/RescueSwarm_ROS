#!/usr/bin/env python3
# Offline person detection on saved frames.  Usage: detect_frames.py [dir] [model]
import sys, os, glob, cv2
from ultralytics import YOLO
src = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/rescueswarm_sim/frames')
model = YOLO(sys.argv[2] if len(sys.argv) > 2 else 'yolo11s.pt')
out = src.rstrip('/') + '_det'; os.makedirs(out, exist_ok=True)
print(f"{'frame':22s} {'n@640':>6s} {'n@1280':>7s} {'best':>5s} {'box px':>9s}")
for f in sorted(glob.glob(os.path.join(src, '*.jpg'))):
    img = cv2.imread(f)
    r640, r1280 = [model.predict(img, classes=[0], conf=0.10, imgsz=s, device=0, verbose=False)[0]
                   for s in (640, 1280)]
    best, size = 0.0, '-'
    for b in r1280.boxes:
        x1, y1, x2, y2 = map(int, b.xyxy[0]); c = float(b.conf[0])
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 1)
        cv2.putText(img, f'{c:.2f}', (x1, max(10, y1 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        if c > best: best, size = c, f'{x2-x1}x{y2-y1}'
    cv2.imwrite(os.path.join(out, os.path.basename(f)), img)
    print(f"{os.path.basename(f):22s} {len(r640.boxes):6d} {len(r1280.boxes):7d} {best:5.2f} {size:>9s}")
print('annotated ->', out)
