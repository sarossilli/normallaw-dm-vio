# Live DSO in a browser

Runs DM-VIO on the USB camera and shows, on any computer that can reach this
one: the picture with the tracked points on it, a 3D map, and the camera's path.

```bash
live/run.sh
```

It prints the address to open. Nothing needs installing on the laptop. Ctrl-C
stops it. On a 64-bit ARM computer such as the Pi it downloads the ready-built
image; anywhere else it compiles.

**Camera only for now** (`useimu=0`, which is basically DSO). Shape and path are
right, but size is not: one camera cannot tell a small near scene from a large
far one, and the size it assumes drifts. It never talks to the flight controller.

## First use

1. **Focus the lens**, on something a few metres away, and lock it.
2. **Press Calibrate lens** on the page. The laptop's screen becomes the
   checkerboard, so there is nothing to print. Move the camera around it until
   the three bars are full. It saves the result only if it is good enough.
   Until then a rough guess is used: fine for a first look, but the map bends.
3. **Move slowly sideways** to start. DSO finds depth from sideways or forward
   movement, not from turning on the spot, and needs visible detail. A blank
   wall will not do.

If tracking is lost for a second it starts again with an empty map. DSO cannot
find its old place.

## Depth and obstacles

On an RK3588 with Rockchip's kernel, such as the Pi, it also guesses the depth of
the whole picture and marks what is nearer than about 4 metres as cubes in the
map. It is a guess, for looking at only. [depth/README.md](../depth/README.md)
says how it works and how far to trust it. `LIVE_DEPTH=0 live/run.sh` leaves it out.

With `live/run.sh --use-depth`, DM-VIO uses that depth too. It then starts within
half a second, also when the camera only turns, instead of needing sideways
movement first. [How, and what was measured](../depth/README.md#depth-for-dm-vio-itself).

## Settings

`live/run.sh --help` has them all. The usual ones:

| | |
|---|---|
| `--use-depth` | DM-VIO uses the guessed depth, for starting and for new points |
| `--full` | 2000 points instead of 800. A denser map for more work. |
| `--fps 30` | Frames given to DM-VIO, from the camera's 100 |
| `--exposure-ms 4` | Fixed exposure. By default it is chosen at the start, at most 8.3 ms, and then locked. |
| `LIVE_CAMERA=/dev/video2` | Another camera (environment variable) |
| `DMVIO_IMAGE=build` | Compile this checkout instead of downloading (environment variable) |

The camera runs at 1280x800, decoded at half size, so DM-VIO gets 640x400 with
the whole view.

**Who can see it.** The page has no password. With Tailscale running it is only
served on the Tailscale address. Without, anyone on the same network can open it.

## Files

In `~/dmvio-data`: `camera/lens.json` is the calibration, worth copying before
the card is reflashed, and `live/log.txt` is DM-VIO's own output
(`live/crashes.txt` keeps the end of it for each crash). The messages
between DM-VIO and the page are described in `src/live/StreamWrapper.h`.

## Trying it without a camera

```bash
docker run --rm -p 127.0.0.1:8090:8090 -v ~/dmvio-data:/data normallaw-dm-vio-live \
  --replay /data/MH_03_medium/mav0/cam0/data --replay-times /data/MH_03_medium/mav0/cam0/times.txt \
  --calib /data/MH_03_medium/mav0/cam0/camera.txt --replay-start 410
```

`bench/run.sh` downloads that flight.
