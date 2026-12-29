# Sourced by bench/run.sh and live/run.sh. Needs HERE and DATA set, and sets
# DOCKER. Both build in the same way, so the second one reuses the first's work.

die() { printf 'error: %s\n' "$*" >&2; exit 1; }

command -v docker > /dev/null || die "Docker is not installed"
DOCKER=(docker)
if ! docker info > /dev/null 2>&1; then
  echo "Docker needs root here, so this may ask for your password."
  DOCKER=(sudo docker)
fi
"${DOCKER[@]}" info > /dev/null || die "Docker is not running"

mkdir -p "$DATA"

# get_image TARGET IMAGE: compile it, or download it if DMVIO_IMAGE names one.
get_image() {
  local free_gb mem_gb jobs
  free_gb=$(( $(df --output=avail -k "$DATA" | tail -1) / 1048576 ))
  [ "$free_gb" -ge 10 ] || die "needs 10 GB free in $DATA, and there is $free_gb"

  if [ -n "${DMVIO_IMAGE:-}" ]; then
    echo "==> Using $2"
    # Offline, or an image only this computer has: use the copy that is here.
    "${DOCKER[@]}" pull "$2" || "${DOCKER[@]}" image inspect "$2" > /dev/null
    return
  fi

  # GTSAM's templates take close to 2 GB per compiler job. More jobs than
  # memory gets the build killed part way.
  mem_gb=$(( $(awk '/MemTotal/ {print $2}' /proc/meminfo) / 1048576 + 1 ))
  jobs=$(( mem_gb / 2 ))
  [ "$jobs" -le "$(nproc)" ] || jobs=$(nproc)
  [ "$jobs" -ge 1 ] || jobs=1
  jobs="${DMVIO_JOBS:-$jobs}"

  echo "==> Building DM-VIO with $jobs jobs. The first time is slow."
  "${DOCKER[@]}" build --build-arg "JOBS=$jobs" --target "$1" -t "$2" \
    -f "$HERE/bench/Dockerfile" "$HERE"
}
