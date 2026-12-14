#!/bin/bash
# nano_tunnel.sh -- run on the Mac: links the Jetson Nano to the detector on Brev through two ssh tunnels.
#   Nano 127.0.0.1:8231 --ssh -R--> Mac 127.0.0.1:8231 --ssh -L (Brev gateway)--> Brev 127.0.0.1:8231
# Nothing listens on the campus network: both ends only use 127.0.0.1. Each tunnel restarts if it drops.
#   bash nano_tunnel.sh <nano user@host> <brev instance> [port: 8231 sim detector, 8232 Kinect map]      Ctrl+C stops both.
if [ $# -lt 2 ]; then
  echo "usage: bash nano_tunnel.sh <NANO_USER>@<NANO_IP> <INSTANCE_NAME> [port: 8231 sim detector, 8232 Kinect map]" >&2
  exit 1
fi
NANO=$1
BREV=$2
PORT=${3:-8231}
OPTS="-o ControlMaster=no -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=3 -N"

keep() {   # keep one ssh tunnel up
  while true; do
    ssh $OPTS "$@"
    echo "$(date +%T) tunnel '$*' dropped, restarting in 3 s"; sleep 3
  done
}
trap 'kill 0' EXIT INT TERM
keep -F ~/.brev/ssh_config -L $PORT:127.0.0.1:$PORT "$BREV" &
keep -R $PORT:127.0.0.1:$PORT "$NANO" &
echo "tunnels up: Nano 127.0.0.1:$PORT -> Mac -> $BREV 127.0.0.1:$PORT (Ctrl+C stops)"
wait
