#!/bin/sh
# Start/stop an on-camera streamer from the Mac.
#   edge/pineacam/cam_ctl.sh start [cam_ip] [mac_ip] [script=mouth_stream.py] [port=9998]
#   edge/pineacam/cam_ctl.sh stop  [cam_ip]
# Scripts: mouth_stream.py (port 9998), pose_stream.py (port 9999).
# "start" pauses the camera's launcher UI (it holds the sensor). "stop" kills the
# streamer and resumes the launcher.
CMD=${1:-start}
IP=${2:-10.30.246.196}
MAC=${3:-$(ipconfig getifaddr en0)}
SCRIPT=${4:-mouth_stream.py}
PORT=${5:-9998}
DIR=$(cd "$(dirname "$0")" && pwd)
if [ "$CMD" = start ]; then
  scp -q "$DIR/$SCRIPT" root@$IP:/root/$SCRIPT
  ssh root@$IP "sh -s" <<REMOTE
D=\$(pidof launcher_daemon); [ -n "\$D" ] && kill -STOP \$D
L=\$(pidof launcher); [ -n "\$L" ] && kill -9 \$L
for p in \$(pidof python3); do grep -q _stream /proc/\$p/cmdline 2>/dev/null && kill \$p; done
sleep 2
setsid nohup /usr/local/bin/python3 -u /root/$SCRIPT $MAC $PORT > /root/stream.log 2>&1 < /dev/null &
echo \$! > /root/pose.pid
echo "started pid \$(cat /root/pose.pid), $SCRIPT streaming to $MAC:$PORT"
REMOTE
else
  ssh root@$IP "sh -s" <<'REMOTE'
for p in $(pidof python3); do grep -q _stream /proc/$p/cmdline 2>/dev/null && kill $p; done; rm -f /root/pose.pid
sleep 1
D=$(pidof launcher_daemon); [ -n "$D" ] && kill -CONT $D
echo stopped
REMOTE
fi
