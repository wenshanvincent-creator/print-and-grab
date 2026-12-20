#!/bin/sh
# Run on the Mac: grab one full-res still from the PineaCAM.
#   edge/pineacam/grab.sh [cam_ip] [local_out.jpg] [width height]
# Pauses the camera's launcher UI while capturing (it holds the sensor), then resumes it.
set -e
IP=${1:-10.30.246.196}
OUT=${2:-snap_$(date +%H%M%S).jpg}
W=${3:-2560}; H=${4:-1440}; N=${5:-25}
DIR=$(cd "$(dirname "$0")" && pwd)
SSH_OPTS="-o BatchMode=yes -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new"
scp -q $SSH_OPTS "$DIR/cam_snap.py" root@$IP:/root/cam_snap.py
ssh $SSH_OPTS root@$IP "sh -s" <<REMOTE
D=\$(pidof launcher_daemon); kill -STOP \$D
L=\$(pidof launcher); [ -n "\$L" ] && kill -9 \$L; sleep 2
timeout 30 python3 -u /root/cam_snap.py $W $H /root/snap.jpg $N 2>&1 | grep -E "^OK|rror" || true
kill -CONT \$D
REMOTE
scp -q $SSH_OPTS root@$IP:/root/snap.jpg "$OUT"
echo "saved $OUT"
