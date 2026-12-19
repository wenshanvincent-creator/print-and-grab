"""Overhead vision on the Mac: find the black pad, map pixels -> table cm, find coloured parts.

    python table_vision.py [--url http://CAM:8080/snap.jpg | --img file.jpg] [--out annotated.jpg] [--json parts.json]

Table frame (same as edge/panthera/table_frame.json): origin = pad bottom-left corner
(the corner nearest the arm on the left), X along the bottom edge to the right (35.5 cm),
Y toward the far edge (24 cm). Image bottom = near the arm, image left = operator's left.
Pad corners come from the dark-region contour; parts = saturated / bright blobs inside the pad.
"""
import argparse, json, os, sys, urllib.request
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PAD_W, PAD_H = 35.5, 24.0

ap = argparse.ArgumentParser()
ap.add_argument("--url", default="http://10.30.246.196:8080/snap.jpg")
ap.add_argument("--img")
ap.add_argument("--out")
ap.add_argument("--json")
ap.add_argument("--min-area", type=float, default=2.0, help="cm^2, smallest part")
a = ap.parse_args()


def load():
    if a.img:
        return cv2.imread(a.img)
    data = urllib.request.urlopen(a.url, timeout=5).read()
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


img = load()
H, W = img.shape[:2]
cfg = json.load(open(os.path.join(HERE, "vignette.json")))
cx, cy, r = cfg["circle"]
sx, sy = W / cfg["size"][0], H / cfg["size"][1]
inside = np.zeros((H, W), np.uint8)
cv2.circle(inside, (int(cx * sx), int(cy * sy)), int(r * 0.95 * sx), 255, -1)
# working-area crop (crop.json, image px): everything outside is ignored
CROP = None
if os.path.exists(os.path.join(HERE, "crop.json")):
    _c = json.load(open(os.path.join(HERE, "crop.json")))
    _kx, _ky = W / _c["size"][0], H / _c["size"][1]
    x0, y0, x1, y1 = _c["rect"]
    CROP = (int(x0 * _kx), int(y0 * _ky), int(x1 * _kx), int(y1 * _ky))
    _m = np.zeros((H, W), np.uint8)
    _m[CROP[1]:CROP[3], CROP[0]:CROP[2]] = 255
    inside = cv2.bitwise_and(inside, _m)

hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# ---- pad: largest dark, low-saturation region inside the lens circle ----
dark = ((gray < 145) & (hsv[..., 1] < 90)).astype(np.uint8) * 255
dark = cv2.bitwise_and(dark, inside)
dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((15, 15), np.uint8))
cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
def pad_score(c):
    """how much a dark blob looks like the pad: filled rectangle with the pad's aspect ratio"""
    area = cv2.contourArea(c)
    (w, h) = cv2.minAreaRect(c)[1]
    if area < 0.01 * H * W or min(w, h) == 0:
        return -1
    fill = area / (w * h)
    aspect = max(w, h) / min(w, h)
    return fill - abs(aspect - PAD_W / PAD_H)  # 1.0 = perfect


CACHE = os.path.join(HERE, "pad_cache.json")
cnts = [c for c in cnts if pad_score(c) > 0.6]
_cache = json.load(open(CACHE)) if os.path.exists(CACHE) else None
if _cache and _cache.get("manual") and _cache["size"] == [W, H]:
    cnts = []  # corners clicked by hand in the viewer: trust them over detection (camera is fixed)
if cnts and os.path.exists(CACHE) and json.load(open(CACHE))["size"] == [W, H]:
    # camera is fixed: a pad far from the last good one is something else (arm covering the pad)
    cc = np.array(list(json.load(open(CACHE))["corners"].values())).mean(0)
    cnts = [c for c in cnts if np.linalg.norm(c.reshape(-1, 2).mean(0) - cc) < 0.1 * W]
if cnts:
    pad = max(cnts, key=pad_score)
    hull = cv2.convexHull(pad).reshape(-1, 2).astype(float)
    s, d = hull.sum(1), hull[:, 0] - hull[:, 1]
    img_c = {"TL": hull[np.argmin(s)], "BR": hull[np.argmax(s)], "TR": hull[np.argmax(d)], "BL": hull[np.argmin(d)]}
    json.dump({"size": [W, H], "corners": {k: v.tolist() for k, v in img_c.items()}}, open(CACHE, "w"))
    pad_source = "detected"
else:
    # pad partly covered (arm, lid...): reuse the last good corners if the camera hasn't moved
    if not os.path.exists(CACHE) or json.load(open(CACHE))["size"] != [W, H]:
        sys.exit("pad not found")
    img_c = {k: np.array(v) for k, v in json.load(open(CACHE))["corners"].items()}
    pad = np.array([img_c[k] for k in ("TL", "TR", "BR", "BL")]).reshape(-1, 1, 2).astype(np.int32)
    pad_source = "manual" if json.load(open(CACHE)).get("manual") else "cached"
    print("pad covered: using cached corners", file=sys.stderr)
tab_c = {"TL": (0, PAD_H), "TR": (PAD_W, PAD_H), "BL": (0, 0), "BR": (PAD_W, 0)}
src = np.float32([img_c[k] for k in ("TL", "TR", "BR", "BL")])
dst = np.float32([tab_c[k] for k in ("TL", "TR", "BR", "BL")])
Hm = cv2.getPerspectiveTransform(src, dst)
px_per_cm = np.linalg.norm(img_c["BR"] - img_c["BL"]) / PAD_W


def to_table(u, v):
    p = cv2.perspectiveTransform(np.float32([[[u, v]]]), Hm)[0, 0]
    return float(p[0]), float(p[1])


# ---- parts: coloured or bright blobs inside the (shrunk) pad ----
padmask = np.zeros((H, W), np.uint8)
cv2.drawContours(padmask, [pad], -1, 255, -1)
padmask = cv2.erode(padmask, np.ones((21, 21), np.uint8))
obj = (((hsv[..., 1] > 80) & (hsv[..., 2] > 70)) | (gray > 150)).astype(np.uint8) * 255
obj = cv2.bitwise_and(cv2.bitwise_and(obj, padmask), inside)
obj = cv2.morphologyEx(obj, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
n, lab, stats, cents = cv2.connectedComponentsWithStats(obj)
parts = []
for i in range(1, n):
    area_cm2 = stats[i, cv2.CC_STAT_AREA] / px_per_cm ** 2
    if area_cm2 < a.min_area:
        continue
    u, v = cents[i]
    X, Y = to_table(u, v)
    if not (0.5 < X < PAD_W - 0.5 and 0.5 < Y < PAD_H - 0.5):
        continue  # centroid off the pad (cables, edge clutter)
    ys, xs = np.where(lab == i)
    hue = int(np.median(hsv[ys, xs, 0]))
    color = "red" if hue < 12 or hue > 165 else "yellow" if hue < 35 else "green" if hue < 85 else "blue" if hue < 135 else "purple"
    # shape in TABLE cm (perspective-correct): principal axes of the blob's pixels
    T = cv2.perspectiveTransform(np.c_[xs, ys].astype(np.float32)[None], Hm)[0]
    T0 = T - T.mean(0)
    ev, evec = np.linalg.eigh(np.cov(T0.T))
    long_ax = evec[:, 1]
    proj_l, proj_s = T0 @ long_ax, T0 @ evec[:, 0]
    ang = float(np.degrees(np.arctan2(long_ax[1], long_ax[0]))) % 180
    parts.append({"id": len(parts) + 1, "px": [round(u, 1), round(v, 1)], "table_cm": [round(X, 1), round(Y, 1)],
                  "area_cm2": round(area_cm2, 1), "color": color,
                  "length_cm": round(float(np.ptp(proj_l)), 1), "width_cm": round(float(np.ptp(proj_s)), 1),
                  "long_axis_deg": round(ang, 1)})  # in table frame, 0 = along +X
parts.sort(key=lambda p: p["table_cm"][0])
for i, p in enumerate(parts):
    p["id"] = i + 1

# ---- bin: the open cardboard box (tan, bright) ----
tan = ((hsv[..., 0] >= 8) & (hsv[..., 0] <= 32) & (hsv[..., 1] > 45) & (hsv[..., 2] > 170)).astype(np.uint8) * 255
tan = cv2.bitwise_and(tan, inside)
tan = cv2.morphologyEx(tan, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
bins = []
bc, _ = cv2.findContours(tan, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
for c in sorted(bc, key=cv2.contourArea, reverse=True)[:1]:
    if cv2.contourArea(c) / px_per_cm ** 2 > 100:
        x, y, w, h = cv2.boundingRect(c)
        M = cv2.moments(c); u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
        corners_t = [to_table(px, py) for px, py in ((x, y), (x + w, y), (x, y + h), (x + w, y + h))]
        bins.append({"px": [round(u, 1), round(v, 1)], "table_cm": [round(c_, 1) for c_ in to_table(u, v)],
                     "bbox_table_cm": [round(min(p[0] for p in corners_t), 1), round(max(p[0] for p in corners_t), 1),
                                       round(min(p[1] for p in corners_t), 1), round(max(p[1] for p in corners_t), 1)],
                     "bbox_px": [x, y, w, h]})

res = {"pad_corners_px": {k: [round(float(v[0]), 1), round(float(v[1]), 1)] for k, v in img_c.items()},
       "px_per_cm": round(float(px_per_cm), 2), "pad_source": pad_source, "parts": parts, "bins": bins}
print(json.dumps(res, ensure_ascii=False))
if a.json:
    json.dump(res, open(a.json, "w"), indent=1, ensure_ascii=False)
if a.out:
    vis = img.copy()
    cv2.polylines(vis, [src.astype(np.int32)], True, (0, 255, 255), 3)
    for k, v in img_c.items():
        cv2.circle(vis, tuple(int(c) for c in v), 10, (0, 255, 255), -1)
        cv2.putText(vis, k, (int(v[0]) + 12, int(v[1]) - 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
    for p in parts:
        u, v = map(int, p["px"])
        cv2.drawMarker(vis, (u, v), (126, 46, 255), cv2.MARKER_CROSS, 40, 4)
        cv2.putText(vis, f'#{p["id"]}', (u - 12, v - 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (126, 46, 255), 2)
    for b in bins:
        x, y, w, h = b["bbox_px"]
        cv2.rectangle(vis, (x, y), (x + w, y + h), (255, 200, 0), 3)
        cv2.putText(vis, "bin", (x + 8, y + 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 200, 0), 2)
    cv2.imwrite(a.out, vis)
