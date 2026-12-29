#!/usr/bin/env bash
#
# Can this computer run DM-VIO in real time? Builds it, downloads one recorded
# drone flight, plays it back at real speed, and prints a table.
#
# Usage:
#   bench/run.sh                 # the test: about 7 minutes once built
#   bench/run.sh --minutes 20    # and then 20 more, to see what heat does
#   bench/run.sh --help          # every option
#
# The first run also builds (10 to 30 minutes on an Orange Pi 5 Max, estimated)
# and downloads 1.1 GB. Both are kept. If it is interrupted, run it again and
# it carries on.
#
# Environment:
#   DMVIO_DATA   where recordings and results go (default ~/dmvio-data)
#   DMVIO_JOBS   compiler jobs (default: what the memory allows)
#   DMVIO_IMAGE  use this ready-built image and compile nothing, for example
#                ghcr.io/sarossilli/normallaw-dm-vio:master (64-bit ARM only)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA="${DMVIO_DATA:-$HOME/dmvio-data}"
IMAGE="${DMVIO_IMAGE:-normallaw-dm-vio}"

die() { printf 'error: %s\n' "$*" >&2; exit 1; }

command -v docker > /dev/null || die "Docker is not installed"
DOCKER=(docker)
if ! docker info > /dev/null 2>&1; then
  echo "Docker needs root here, so this may ask for your password."
  DOCKER=(sudo docker)
fi
"${DOCKER[@]}" info > /dev/null || die "Docker is not running"

mkdir -p "$DATA"
free_gb=$(( $(df --output=avail -k "$DATA" | tail -1) / 1048576 ))
[ "$free_gb" -ge 10 ] || die "needs 10 GB free in $DATA, and there is $free_gb"

if [ -n "${DMVIO_IMAGE:-}" ]; then
  echo "==> Using $IMAGE"
  # Offline, or an image only this computer has: use the copy that is here.
  "${DOCKER[@]}" pull "$IMAGE" || "${DOCKER[@]}" image inspect "$IMAGE" > /dev/null
else
  # GTSAM's templates take close to 2 GB per compiler job. More jobs than memory
  # gets the build killed part way.
  mem_gb=$(( $(awk '/MemTotal/ {print $2}' /proc/meminfo) / 1048576 + 1 ))
  jobs=$(( mem_gb / 2 ))
  [ "$jobs" -le "$(nproc)" ] || jobs=$(nproc)
  [ "$jobs" -ge 1 ] || jobs=1
  jobs="${DMVIO_JOBS:-$jobs}"

  echo "==> Building DM-VIO with $jobs jobs. The first time is slow."
  "${DOCKER[@]}" build --build-arg "JOBS=$jobs" -t "$IMAGE" \
    -f "$HERE/bench/Dockerfile" "$HERE"
fi

run() {
  # Its own user, so that results are not owned by root. No network settings,
  # no devices and nothing privileged: this never talks to the drone.
  "${DOCKER[@]}" run --rm --init --user "$(id -u):$(id -g)" \
    -v "$DATA:/data" -v /sys:/sys:ro "$IMAGE" "$@"
}

flight=MH_03_medium
args=("$@")
for ((i = 0; i < ${#args[@]}; i++)); do
  case "${args[i]}" in
    --flight) flight="${args[i + 1]:-}" ;;
    --flight=*) flight="${args[i]#*=}" ;;
    -h|--help) run /opt/dmvio/bench.py --help; exit 0 ;;
  esac
done

echo "==> Getting the recording"
run /opt/dmvio/fetch.py --flight "$flight"
echo "==> Playing it back at real speed. Leave the computer alone meanwhile."
status=0
run /opt/dmvio/bench.py "$@" || status=$?
echo "Saved in $DATA/results"
exit "$status"
