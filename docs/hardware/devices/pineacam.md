# 松果 CAM (PineaCam)

First connected to the Mac on 2026-12-19.

## What it is
- The hardware inside is a Sipeed **MaixCAM2**: USB vendor `sipeed` (VID 13727, PID 8704), product `maixcam2`. The SoC is an Axera AX630C.
- It runs **Ubuntu 22.04** (OpenSSH 8.9p1 Ubuntu-3ubuntu0.16) with nginx on port 80, still showing the default page.

## Connecting (USB network)
- Plug it into the Mac over USB-C. macOS shows a network interface named **`maixcam2`** (`en7` on this Mac).
- The Mac gets `10.171.29.101`; the camera is at **`10.171.29.1`**.
- `ssh root@10.171.29.1` asks for a password; key login isn't set up yet. A teammate types the password once, then runs
  `ssh-copy-id root@10.171.29.1` so agents can log in without one.

## Wi-Fi + SSH (unit 1, 2026-12-19)
- On the venue LAN at `10.30.246.196` (hostname `maixcam2-943c`, mDNS `maixcam2-943c.local`). SSH key login for root works from the team Mac.
- Software: MaixPy (`from maix import camera, image`), Python at `/usr/local/bin/python3`. The built-in apps live in `/maixapp/apps/`:
  local_vlm, local_chat, ocr, rtsp_stream, rtmp_live, hand_landmarks, human_pose, face_*, detector, classifier, mono_depth_estimation, etc.
  The `/root/models` folder holds the on-device models.

## Capturing stills
- [edge/pineacam/grab.sh](../../../edge/pineacam/grab.sh) `<ip> <out.jpg>`: grabs one 2560×1440 JPEG to the Mac in about 12 s, most of it camera start-up.
- The camera's **launcher UI holds the sensor**. Pause `launcher_daemon` (SIGSTOP), kill `launcher`, capture, then resume the daemon (SIGCONT). grab.sh does all of this.
- Resolutions: **2560×1440 works** (YVU420SP format, then encode to JPEG). 3840×2160 hangs. RGB888 only works below 1920×1080 (1920×1080 itself is rejected).
- After one failed camera start in a process, later starts in that same process also fail ("vi init failed"). Use one camera per process.
- ⚠️ The first test shot (scene at about 0.5–3 m) is **soft/blurry everywhere**. It could be focus, the lens, or a protective film. We still need to test close-up focus at 10–15 cm.
- ⚠️ Don't use `pgrep -f`/`pkill -f` with a pattern over SSH: it can match your own SSH command and kill the session.

## To do
- [ ] SSH key login, then check: which camera / NPU / MiniCPM-V demo apps are installed, and the Python + MaixPy version.
- [ ] Find out whether it can stream frames to the Mac (MJPEG/RTSP) or run the VLM on the device and send back only text.
