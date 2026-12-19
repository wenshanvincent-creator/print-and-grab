"""Remove the PineaCAM's circular vignette (dark ring around the lens view).

    python vignette.py fit  snap.jpg            # fit the circle, save vignette.json
    python vignette.py limit x0 y0 x1 y1        # extra manual cut in full-frame px (kept on re-fit)
    python vignette.py crop snap.jpg out.jpg    # crop with the saved circle + limit

The crop is the largest axis-aligned rectangle inside the bright circle (3% margin).
Re-fit whenever the camera, lens or resolution changes. Needs numpy + Pillow.
"""
import json, os, sys
import numpy as np
from PIL import Image

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vignette.json")


def fit(path, thresh=60, margin=0.97):
    im = np.asarray(Image.open(path).convert("L")).astype(float)
    H, W = im.shape
    pts = []
    for y in range(0, H, 10):
        xs = np.where(im[y] > thresh)[0]
        if len(xs) > 50:
            pts += [(xs[0], y), (xs[-1], y)]
    pts = np.array([p for p in pts if 5 < p[0] < W - 5], float)
    A = np.c_[2 * pts[:, 0], 2 * pts[:, 1], np.ones(len(pts))]
    cx, cy, c = np.linalg.lstsq(A, (pts ** 2).sum(1), rcond=None)[0]
    r = float(np.sqrt(c + cx * cx + cy * cy))
    old = json.load(open(CFG)) if os.path.exists(CFG) else {}
    best = best_rect((cx, cy, r * margin), old.get("limit", [0, 0, W, H]), W, H)
    cfg = {"size": [W, H], "circle": [round(float(cx)), round(float(cy)), round(r)], "crop": list(best[1:]),
           "limit": old.get("limit", [0, 0, W, H])}
    json.dump(cfg, open(CFG, "w"), indent=1)
    return cfg


def best_rect(circle, limit, W, H, step=8):
    """Largest axis-aligned rectangle inside the circle and inside limit=[x0,y0,x1,y1]."""
    cx, cy, R = circle
    L = [max(0, limit[0]), max(0, limit[1]), min(W, limit[2]), min(H, limit[3])]
    xs = np.arange(max(L[0], cx - R), min(L[2], cx + R) + 1, step)
    best = (0, 0, 0, W, H)
    for i, x0 in enumerate(xs):
        for x1 in xs[i + 1:]:
            hy = R * R - max((x0 - cx) ** 2, (x1 - cx) ** 2)
            if hy <= 0:
                continue
            hy = np.sqrt(hy)
            y0, y1 = max(L[1], cy - hy), min(L[3], cy + hy)
            a = (x1 - x0) * (y1 - y0)
            if y1 > y0 and a > best[0]:
                best = (a, int(x0), int(y0), int(x1), int(y1))
    return best


def set_limit(x0, y0, x1, y1):
    """Extra manual cut (full-frame pixels), e.g. to drop the CAM stand. Kept across re-fits."""
    cfg = json.load(open(CFG)); cfg["limit"] = [x0, y0, x1, y1]
    cx, cy, r = cfg["circle"]
    cfg["crop"] = list(best_rect((cx, cy, r * 0.97), cfg["limit"], *cfg["size"])[1:])
    json.dump(cfg, open(CFG, "w"), indent=1)
    return cfg


def crop_box(size):
    cfg = json.load(open(CFG))
    sx, sy = size[0] / cfg["size"][0], size[1] / cfg["size"][1]
    x0, y0, x1, y1 = cfg["crop"]
    return int(x0 * sx), int(y0 * sy), int(x1 * sx), int(y1 * sy)


if __name__ == "__main__":
    if sys.argv[1] == "fit":
        print(fit(sys.argv[2]))
    elif sys.argv[1] == "limit":
        print(set_limit(*[int(v) for v in sys.argv[2:6]]))
    else:
        im = Image.open(sys.argv[2])
        b = crop_box(im.size)
        im.crop(b).save(sys.argv[3], quality=92)
        print("cropped", b, "->", sys.argv[3])
