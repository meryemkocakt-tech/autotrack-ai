"""Classical lane detection on extracted frames (v2).
White-tape mask inside a trapezoid ROI, temporal sliding windows, polynomial fit,
plausibility checks, lane centre and lateral error. Writes annotated frames, CSV and MP4."""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("frames")
p.add_argument("-o", "--out", default="lane_out")
p.add_argument("--width", type=int, default=640)
p.add_argument("--roi", type=float, default=0.45, help="bottom fraction of the image to search")
p.add_argument("--top-left", type=float, default=0.25, help="ROI top-left x as fraction of width")
p.add_argument("--top-right", type=float, default=0.80, help="ROI top-right x as fraction of width")
p.add_argument("--tophat", type=int, default=35)
p.add_argument("--sat", type=int, default=50, help="max saturation for white tape")
p.add_argument("--fps", type=float, default=8)
a = p.parse_args()

out = Path(a.out)
(out / "frames").mkdir(parents=True, exist_ok=True)
files = sorted(Path(a.frames).glob("frame_*.jpg"))
kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (61, 61))


def white_mask(roi):
    h, w = roi.shape[:2]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    top = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel)
    sat = cv2.cvtColor(roi, cv2.COLOR_BGR2HLS)[:, :, 2]
    m = ((top > a.tophat) & (sat < a.sat)).astype(np.uint8) * 255
    trap = np.zeros_like(m)
    poly = np.array([[0, h], [w, h], [int(w * a.top_right), 0], [int(w * a.top_left), 0]], np.int32)
    cv2.fillPoly(trap, [poly], 255)
    m = cv2.bitwise_and(m, trap)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    keep = np.zeros_like(m)
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] >= 80 and stats[k, cv2.CC_STAT_HEIGHT] >= 15:
            keep[lab == k] = 255
    return keep


def track(mask, base, nwin=8, margin=40, minpix=30):
    h = mask.shape[0]
    ys, xs = mask.nonzero()
    win_h = h // nwin
    keep = []
    for k in range(nwin):
        y_lo, y_hi = h - (k + 1) * win_h, h - k * win_h
        idx = ((ys >= y_lo) & (ys < y_hi) & (xs >= base - margin) & (xs < base + margin)).nonzero()[0]
        keep.append(idx)
        if len(idx) > minpix:
            base = int(xs[idx].mean())
    idx = np.concatenate(keep)
    if len(idx) < 60:
        return None
    return np.polyfit(ys[idx], xs[idx], 2)


def pick_base(hist, lo, hi, prev):
    seg = hist[lo:hi]
    if seg.max() <= 10:
        return None
    if prev is not None and lo <= prev < hi:
        a0, b0 = max(lo, int(prev) - 60), min(hi, int(prev) + 60)
        near = hist[a0:b0]
        if near.max() > 10:
            return a0 + int(near.argmax())
    return lo + int(seg.argmax())


writer, lane_widths, rows = None, [], []
prev = {"L": None, "R": None}
counts = {"both": 0, "one": 0, "none": 0}
for i, f in enumerate(files):
    img = cv2.imread(str(f))
    scale = a.width / img.shape[1]
    img = cv2.resize(img, (a.width, int(img.shape[0] * scale)))
    H, W = img.shape[:2]
    y0 = int(H * (1 - a.roi))
    mask = white_mask(img[y0:])
    h = mask.shape[0]
    hist = mask[h * 2 // 3:].sum(axis=0) / 255
    mid = W // 2

    fits = {}
    bl = pick_base(hist, 0, mid, prev["L"])
    br = pick_base(hist, mid, W, prev["R"])
    if bl is not None:
        fits["L"] = track(mask, bl)
    if br is not None:
        fits["R"] = track(mask, br)
    fits = {s: c for s, c in fits.items() if c is not None}
    bottom = {s: float(np.polyval(c, h - 1)) for s, c in fits.items()}

    if "L" in bottom and "R" in bottom:
        width = bottom["R"] - bottom["L"]
        if not (0.3 * W <= width <= 1.3 * W):
            drop = "L"
            if prev["R"] is not None and prev["L"] is not None:
                drop = "L" if abs(bottom["L"] - prev["L"]) > abs(bottom["R"] - prev["R"]) else "R"
            fits.pop(drop)
            bottom.pop(drop)
    measured = set(bottom)
    if len(measured) == 2:
        lane_widths.append(bottom["R"] - bottom["L"])
    lw = float(np.median(lane_widths[-30:])) if lane_widths else W * 0.6
    if measured == {"L"}:
        bottom["R"] = bottom["L"] + lw
    if measured == {"R"}:
        bottom["L"] = bottom["R"] - lw
    for s in measured:
        prev[s] = bottom[s]

    vis = img.copy()
    overlay = vis.copy()
    yy = np.linspace(0, h - 1, 30)
    pts = {s: np.stack([np.polyval(c, yy), yy + y0], 1).astype(np.int32) for s, c in fits.items()}
    if "L" in pts and "R" in pts:
        cv2.fillPoly(overlay, [np.vstack([pts["L"], pts["R"][::-1]])], (0, 180, 0))
        vis = cv2.addWeighted(overlay, 0.3, vis, 0.7, 0)
    for s in pts:
        cv2.polylines(vis, [pts[s]], False, (0, 255, 255), 4)

    status = "both" if len(measured) == 2 else ("one" if measured else "none")
    counts[status] += 1
    err = (bottom["L"] + bottom["R"]) / 2 - W / 2 if status != "none" else None
    cv2.line(vis, (W // 2, H - 40), (W // 2, H), (255, 255, 255), 2)
    if err is not None:
        cx = int((bottom["L"] + bottom["R"]) / 2)
        cv2.circle(vis, (cx, H - 20), 8, (0, 0, 255) if status == "both" else (0, 165, 255), -1)
        txt = f"lateral error: {err:+.0f} px" + ("" if status == "both" else "  (one line, estimated)")
    else:
        txt = "lane not found"
    cv2.rectangle(vis, (0, 0), (W, 34), (0, 0, 0), -1)
    cv2.putText(vis, f"{f.stem}   {txt}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

    cv2.imwrite(str(out / "frames" / f.name), vis)
    if writer is None:
        writer = cv2.VideoWriter(str(out / "lane_detection.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (W, H))
    writer.write(vis)
    rows.append([f.name, status, "" if err is None else round(err, 1)])
    if (i + 1) % 100 == 0:
        print(f"  {i + 1}/{len(files)}")

writer.release()
with open(out / "lateral_error.csv", "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["frame", "lines_found", "lateral_error_px"])
    w.writerows(rows)
n = len(rows)
print(f"Both lines: {counts['both']}/{n} ({100 * counts['both'] / n:.0f}%), "
      f"one line: {counts['one']}/{n} ({100 * counts['one'] / n:.0f}%), "
      f"none: {counts['none']}/{n} ({100 * counts['none'] / n:.0f}%). Output: {out}")
