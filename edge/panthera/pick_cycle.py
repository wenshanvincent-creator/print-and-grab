"""One verified pick: park -> photo -> pick -> park -> photo -> did it leave the pad and land in the box?

    python -u pick_cycle.py [--id N | --color red] [--dry-run] [extra pick_place args after --]

The arm parks out of the overhead camera's view (curled up behind its base) before each photo.
Verification uses two independent signals:
  * pick_place's squeeze probe after lifting (exit 6 = jaws empty),
  * before/after photos: the part's blob is gone from the pad, and something new appeared
    inside the box interior (image difference inside the box polygon).
Box interior and drop point live in bin.json (table cm).
"""
import argparse, json, os, subprocess, sys, time
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
CAM_DIR = os.path.join(HERE, "..", "pineacam")
PY = sys.executable

ap = argparse.ArgumentParser()
ap.add_argument("--id", type=int, help="part id in the fresh detection (default: first part)")
ap.add_argument("--color", help="pick the first part of this colour")
ap.add_argument("--cam", default="10.30.246.196")
ap.add_argument("--work", default=os.environ.get("PICK_WORK", "/tmp/pick_cycle"))
ap.add_argument("--dry-run", action="store_true", help="photos + plan only, no pick motion")
ap.add_argument("rest", nargs=argparse.REMAINDER, help="extra args for pick_place.py (after --)")
a = ap.parse_args()
os.makedirs(a.work, exist_ok=True)
BIN = json.load(open(os.path.join(HERE, "bin.json")))
extra = [x for x in a.rest if x != "--"]


def run(cmd, check=True):
    print("$", " ".join(os.path.basename(c) if i < 2 else c for i, c in enumerate(cmd)), flush=True)
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    for line in r.stdout.splitlines():
        if not line.startswith("["):  # drop SDK chatter
            print("   ", line, flush=True)
    if check and r.returncode != 0:
        print(f"step failed (exit {r.returncode})", flush=True); sys.exit(r.returncode)
    return r.returncode


def photo(tag):
    """Grab a frame (camera runs on battery and may be rebooting: retry) and run table vision."""
    img, js, vis = (os.path.join(a.work, f"{tag}.{e}") for e in ("jpg", "json", "vis.jpg"))
    for k in range(4):
        r = subprocess.run(["timeout", "45", os.path.join(CAM_DIR, "grab.sh"), a.cam, img, "1280", "720", "10"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if r.returncode == 0 and os.path.exists(img):
            break
        print(f"  camera not answering (try {k + 1}), waiting 30 s", flush=True); time.sleep(30)
    else:
        sys.exit("camera unavailable")
    r = subprocess.run([PY, "-I", os.path.join(CAM_DIR, "table_vision.py"), "--img", img, "--json", js, "--out", vis],
                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    if r.returncode != 0:
        sys.exit(f"vision failed: {r.stderr.strip()}")
    d = json.load(open(js))
    print(f"  photo '{tag}': pad {d.get('pad_source')}, parts: " +
          ", ".join(f"#{p['id']} {p['color']} {p['table_cm']}" for p in d["parts"]), flush=True)
    return img, js, d


def table_to_px(corners):
    c = json.load(open(os.path.join(CAM_DIR, "pad_cache.json")))["corners"]
    src = np.float32([(0, 24), (35.5, 24), (35.5, 0), (0, 0)])
    dst = np.float32([c[k] for k in ("TL", "TR", "BR", "BL")])
    H = cv2.getPerspectiveTransform(src, dst)
    return cv2.perspectiveTransform(np.float32([corners]), H)[0], np.linalg.inv(H)


def box_change(before, after):
    """New stuff inside the box interior: returns (found, table_cm of the biggest change, area px)."""
    x0, x1, y0, y1 = BIN["interior_table_cm"]
    poly, Hinv = table_to_px([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    A, B = cv2.imread(before), cv2.imread(after)
    mask = np.zeros(A.shape[:2], np.uint8); cv2.fillPoly(mask, [poly.astype(np.int32)], 255)
    mask = cv2.erode(mask, np.ones((9, 9), np.uint8))  # ignore the walls' edges
    d = cv2.absdiff(cv2.GaussianBlur(A, (5, 5), 0), cv2.GaussianBlur(B, (5, 5), 0)).max(axis=2)
    d = ((d > 45) & (mask > 0)).astype(np.uint8) * 255
    d = cv2.morphologyEx(d, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(d, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return False, None, 0
    c = max(cnts, key=cv2.contourArea); area = cv2.contourArea(c)
    M = cv2.moments(c); cx, cy = M["m10"] / max(M["m00"], 1), M["m01"] / max(M["m00"], 1)
    t = cv2.perspectiveTransform(np.float32([[[cx, cy]]]), Hinv)[0, 0]
    out = B.copy(); cv2.polylines(out, [poly.astype(np.int32)], True, (255, 200, 0), 2)
    cv2.drawContours(out, [c], -1, (0, 0, 255), 2)
    cv2.imwrite(os.path.join(a.work, "box_change.jpg"), out)
    return area > 150, np.round(t, 1).tolist(), int(area)


pp = [PY, "-I", "-u", os.path.join(HERE, "pick_place.py")]
print("1) park out of view", flush=True)
run(pp + ["--park"] + (["--dry-run"] if a.dry_run else []))
print("2) photo before", flush=True)
img0, js0, d0 = photo("before")
parts = d0["parts"]
if a.color:
    parts = [p for p in parts if p["color"] == a.color]
if a.id is not None:
    parts = [p for p in parts if p["id"] == a.id]
if not parts:
    sys.exit("no matching part on the pad")
target = parts[0]
print(f"   target: #{target['id']} {target['color']} at {target['table_cm']} cm", flush=True)

print("3) pick and drop in the box", flush=True)
drop = ",".join(str(v) for v in BIN["drop_table_cm"])
rc = run(pp + ["--parts", js0, "--id", str(target["id"]), "--drop", drop, "--drop-z", str(BIN["drop_z_cm"]),
               "--travel", "16", "--grasp-z", "0.5", "--open", "1.9"] + extra + (["--dry-run"] if a.dry_run else []),
         check=False)
if rc not in (0, 6):
    sys.exit(f"pick aborted (exit {rc}); arm is holding where it stopped")
missed = rc == 6
if a.dry_run:
    print("dry run: stopping before the second photo", flush=True); sys.exit(0)

print("4) park out of view", flush=True)
run(pp + ["--park"])
print("5) photo after", flush=True)
img1, js1, d1 = photo("after")

# ---------- verdict ----------
tx, ty = target["table_cm"]
still_there = [p for p in d1["parts"] if np.hypot(p["table_cm"][0] - tx, p["table_cm"][1] - ty) < 2.5]
moved_on_pad = [p for p in d1["parts"] if p["color"] == target["color"]
                and not any(np.hypot(p["table_cm"][0] - q["table_cm"][0], p["table_cm"][1] - q["table_cm"][1]) < 2.5
                            for q in d0["parts"])]
in_box, where, area = box_change(img0, img1)
print("\n=== result ===", flush=True)
print(f"gripper probe : {'EMPTY after lift' if missed else 'part held after lift'}")
print(f"pad           : {'part STILL at its spot' if still_there else 'part gone from its spot'}"
      + (f"; a {target['color']} part appeared at {moved_on_pad[0]['table_cm']} (dropped on the pad?)" if moved_on_pad else ""))
print(f"box           : {'new object inside the box at table ' + str(where) + f' cm ({area} px)' if in_box else 'no change inside the box'}")
ok = (not still_there) and in_box and not missed
print("VERDICT:", "SUCCESS - part is in the box" if ok else "FAILED - see above", flush=True)
print(f"images: {a.work}/before.vis.jpg  {a.work}/after.vis.jpg  {a.work}/box_change.jpg", flush=True)
sys.exit(0 if ok else 7)
