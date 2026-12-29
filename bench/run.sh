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

# shellcheck source=bench/build.sh
. "$HERE/bench/build.sh"
get_image bench "$IMAGE"

run() {
  # Its own user, so that results are not owned by root. No network settings,
  # no devices and nothing privileged: this never talks to the drone.
  "${DOCKER[@]}" run --rm --init --entrypoint python3 --user "$(id -u):$(id -g)" \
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
