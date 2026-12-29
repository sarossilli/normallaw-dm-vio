# DM-VIO speed test

Can this computer run DM-VIO in real time? It plays a recorded
drone flight ([EuRoC](https://doi.org/10.3929/ethz-b-000690084), MH_03) at real
speed and compares the position with the ground truth.

```bash
bench/run.sh                # the test
bench/run.sh --minutes 20   # and then 20 more, for heat
```

Compiling DM-VIO is heavy work for a Pi. To download it ready-built instead:

```bash
DMVIO_IMAGE=ghcr.io/sarossilli/normallaw-dm-vio:master bench/run.sh
```

It needs Docker, 10 GB of disk and no camera. It has no access to devices, so
it cannot talk to the flight controller. Results go to `~/dmvio-data/results`.

| Settings | Image | Points | Keyframes |
|---|---|---|---|
| `full` | 640x480 | 2000 | 5 to 7 |
| `flight` | 640x480 | 800 | 4 to 6 |
| `small` | 416x320 | 800 | 4 to 6 |

**A run passes** when DM-VIO never loses tracking or skips a frame, 95% of
frames are tracked in under half the frame interval (25 ms at 20 fps), and the
position error is under 3 times the paper's for that flight. The error is
measured without correcting the scale, because the drone cannot do that either.
The two "busy" figures are how much of the time the tracking and keyframe
threads were working. Near 100% on either means no margin.

It only uses the fastest cores (the four A76), as it would in flight.

Changes to DM-VIO itself, for this: every tracking and keyframe time is written
to `timings.txt.raw`, four settings that only presets could change can be set
from the command line, and `thirdparty/sse2neon` is the maintained version.

## The published image

`.github/workflows/image.yml` builds this Dockerfile on a 64-bit ARM machine,
plays the flight through it at the `flight` settings, and only then publishes it as
`ghcr.io/sarossilli/normallaw-dm-vio`. `master` is the newest one and
`sha-<commit>` is an exact one. Pull requests publish under their own `sha-`
tag, so that a change can be tried on the Pi before it is merged.

[normallaw](https://github.com/sarossilli/normallaw) runs this image, pinned by
digest. The workflow's summary prints the line to paste there.
