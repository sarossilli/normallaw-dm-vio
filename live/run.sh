#!/usr/bin/env bash
#
# Run DM-VIO live on the USB camera, and watch it in a browser on any computer
# that can reach this one. With the flight controller on USB it also uses its IMU,
# and asks it for nothing but motion data and the time.
#
# Usage:
#   live/run.sh                # then open the address it prints
#   live/run.sh --calibrate    # start with measuring the lens
#   live/run.sh --help         # every option
#
# Stop it with Ctrl-C. On 64-bit ARM, such as the Pi, it downloads a ready-built
# image. Anywhere else the first run compiles, which is slow.
#
# Environment:
#   DMVIO_DATA    where the lens calibration is kept (default ~/dmvio-data)
#   DMVIO_IMAGE   the ready-built image to use, or "build" to compile this
#                 checkout (default on 64-bit ARM: the newest published one)
#   DMVIO_JOBS    compiler jobs (default: what the memory allows)
#   LIVE_CAMERA   the camera (default: the Arducam OV9281, or else the first one)
#   LIVE_IMU      the flight controller's serial device, or 0 to leave its IMU out
#                 (default: an ArduPilot board on USB, also when plugged in later)
#   LIVE_ADDRESS  the address to serve on (default: Tailscale's if it is up,
#                 or else every network this computer is on)
#   LIVE_PORT     default 8090
#   LIVE_DEPTH    also guess depth and mark obstacles, on the NPU: 0 for off
#                 (default: on, where there is an RK3588's NPU)
#   DEPTH_IMAGE   the image for that (default: the newest published one)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA="${DMVIO_DATA:-$HOME/dmvio-data}"
DMVIO_IMAGE="${DMVIO_IMAGE:-}"
if [ -z "$DMVIO_IMAGE" ] && [ "$(uname -m)" = aarch64 ]; then
  DMVIO_IMAGE=ghcr.io/sarossilli/normallaw-dm-vio:master
fi
[ "$DMVIO_IMAGE" != build ] || DMVIO_IMAGE=
IMAGE="${DMVIO_IMAGE:-normallaw-dm-vio-live}"
PORT="${LIVE_PORT:-8090}"
# shellcheck source=bench/build.sh
. "$HERE/bench/build.sh"

for arg in "$@"; do
  case "$arg" in
    -h|--help)
      get_image live "$IMAGE" > /dev/null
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

get_image live "$IMAGE"

echo
echo "==> Open http://$open:$PORT in a browser on your laptop."
if [ "$address" = 0.0.0.0 ]; then
  echo "    There is no password: anyone on the same network can see the camera."
fi
echo

# /dev is shared so that the camera can be unplugged and plugged in again. The
# cgroup rule still limits the container to video devices (major number 81).
# The NPU, as Rockchip's own kernel shows it. Another kernel has none.
npu=(/dev/dri/by-path/platform-fdab0000.npu-*)
depth="${LIVE_DEPTH:-1}"
[ -e "${npu[0]}" ] || depth=0
depth_image="${DEPTH_IMAGE:-ghcr.io/sarossilli/normallaw-dm-vio-depth:master}"
if [ "$depth" != 0 ]; then
  # Depth is an extra. Without it, DM-VIO runs as before.
  "${DOCKER[@]}" pull "$depth_image" || "${DOCKER[@]}" image inspect "$depth_image" > /dev/null || {
    echo "No depth: could not get $depth_image"
    depth=0
  }
fi
if [ "$depth" != 0 ]; then
  # No network and no camera. The NPU's library finds out which chip this is
  # from /proc/device-tree, which Docker hides unless systempaths is unconfined.
  # It keeps to the slow cores, because DM-VIO has the fast ones.
  depth_options=(--rm --init --name normallaw-depth --detach --network none
    --user "$(id -u):$(id -g)" --cap-drop ALL
    --security-opt no-new-privileges --security-opt systempaths=unconfined
    --cpuset-cpus 0-3 --memory 1g -v "$DATA:/data")
  for device in "${npu[@]}"; do
    device="$(readlink -f "$device")"
    depth_options+=(--device "$device" --group-add "$(stat -c %g "$device")")
  done
  "${DOCKER[@]}" rm --force normallaw-depth > /dev/null 2>&1 || true
  # It ends by itself, a minute after the live view does.
  "${DOCKER[@]}" run "${depth_options[@]}" "$depth_image" > /dev/null \
    || echo "No depth: its container did not start"
fi

# Its USB port shows up as a modem (major number 166), a serial adapter as 188.
imu="${LIVE_IMU:-/dev/serial/by-id/usb-ArduPilot*-if00}"
imu_options=() imu_arguments=()
if [ "$imu" != 0 ]; then
  imu_options=(--device-cgroup-rule 'c 166:* rw' --device-cgroup-rule 'c 188:* rw'
    --group-add "$(getent group dialout | cut -d: -f3)")
  imu_arguments=(--imu "$imu")
fi

options=(--rm --init --name normallaw-live --user "$(id -u):$(id -g)"
  --group-add "$(stat -L -c %g "$camera")"
  -v "$DATA:/data" -v /sys:/sys:ro -v /dev:/dev:ro --device-cgroup-rule 'c 81:* rw'
  "${imu_options[@]}" -p "$address:$PORT:8090")
[ -t 0 ] && options+=(-it)
exec "${DOCKER[@]}" run "${options[@]}" "$IMAGE" --camera "$camera" "${imu_arguments[@]}" "$@"
