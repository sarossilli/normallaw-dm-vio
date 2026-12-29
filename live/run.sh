#!/usr/bin/env bash
#
# Run DM-VIO live on the USB camera, and watch it in a browser on any computer
# that can reach this one. Camera only: no IMU, and it never talks to the
# flight controller.
#
# Usage:
#   live/run.sh                # then open the address it prints
#   live/run.sh --calibrate    # start with measuring the lens
#   live/run.sh --help         # every option
#
# Stop it with Ctrl-C. The first run also builds, which is slow, unless
# bench/run.sh has built already.
#
# Environment:
#   DMVIO_DATA    where the lens calibration is kept (default ~/dmvio-data)
#   DMVIO_JOBS    compiler jobs (default: what the memory allows)
#   LIVE_CAMERA   the camera (default: the Arducam OV9281, or else the first one)
#   LIVE_ADDRESS  the address to serve on (default: Tailscale's if it is up,
#                 or else every network this computer is on)
#   LIVE_PORT     default 8090
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA="${DMVIO_DATA:-$HOME/dmvio-data}"
IMAGE=normallaw-dm-vio-live
PORT="${LIVE_PORT:-8090}"
# shellcheck source=bench/build.sh
. "$HERE/bench/build.sh"

for arg in "$@"; do
  case "$arg" in
    -h|--help)
      build live "$IMAGE" > /dev/null
      exec "${DOCKER[@]}" run --rm "$IMAGE" --help ;;
  esac
done

camera="${LIVE_CAMERA:-}"
if [ -z "$camera" ]; then
  for c in /dev/v4l/by-id/*OV9281*-video-index0 /dev/v4l/by-id/*-video-index0; do
    [ -e "$c" ] && { camera="$c"; break; }
  done
fi
[ -n "$camera" ] || die "no USB camera found. Is it plugged in?"

address="${LIVE_ADDRESS:-}"
[ -n "$address" ] || address="$(tailscale ip -4 2> /dev/null | head -1 || true)"
if [ -n "$address" ]; then
  open="$address"
else
  address=0.0.0.0
  open="$(hostname -I | awk '{print $1}')"
fi

build live "$IMAGE"

echo
echo "==> Open http://$open:$PORT in a browser on your laptop."
if [ "$address" = 0.0.0.0 ]; then
  echo "    There is no password: anyone on the same network can see the camera."
fi
echo

# /dev is shared so that the camera can be unplugged and plugged in again. The
# cgroup rule still limits the container to video devices (major number 81).
options=(--rm --init --name normallaw-live --user "$(id -u):$(id -g)"
  --group-add "$(stat -L -c %g "$camera")"
  -v "$DATA:/data" -v /sys:/sys:ro -v /dev:/dev:ro --device-cgroup-rule 'c 81:* rw'
  -p "$address:$PORT:8090")
[ -t 0 ] && options+=(-it)
exec "${DOCKER[@]}" run "${options[@]}" "$IMAGE" --camera "$camera" "$@"
