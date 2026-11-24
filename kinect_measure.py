"""Measure Kinect v1 depth at the image centre: median over N frames of a
small centre patch. Saves a colour snapshot with the patch outlined so we can
confirm what was measured. Usage: kinect_measure.py LABEL [N] [HALF]"""
import sys
import numpy as np
import cv2
import freenect

label = sys.argv[1] if len(sys.argv) > 1 else "test"
n = int(sys.argv[2]) if len(sys.argv) > 2 else 30
half = int(sys.argv[3]) if len(sys.argv) > 3 else 10

for _ in range(5):  # let auto exposure / depth settle
    freenect.sync_get_depth(format=freenect.DEPTH_REGISTERED)
meds, fill = [], []
for _ in range(n):
    d, _ = freenect.sync_get_depth(format=freenect.DEPTH_REGISTERED)
    h, w = d.shape
    p = d[h//2-half:h//2+half, w//2-half:w//2+half]
    v = p[p > 0]
    fill.append(v.size / p.size)
    if v.size:
        meds.append(np.median(v))
rgb, _ = freenect.sync_get_video()
freenect.sync_stop()

img = rgb[:, :, ::-1].copy()
cv2.rectangle(img, (w//2-half, h//2-half), (w//2+half, h//2+half), (0, 255, 0), 2)
if meds:
    m = np.array(meds)
    txt = "%s: %.0f mm (std %.1f, %d/%d frames, fill %.0f%%)" % (
        label, np.median(m), m.std(), len(m), n, 100 * np.mean(fill))
else:
    txt = "%s: NO DEPTH at centre (too close/far or dark/shiny surface)" % label
cv2.putText(img, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
cv2.imwrite("/tmp/kmeasure_%s.jpg" % label, img)
print(txt)
