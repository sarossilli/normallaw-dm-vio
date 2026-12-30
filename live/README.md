# Live DSO in a browser

Runs DM-VIO on the USB camera and shows, on any computer that can reach this
one: the picture with the tracked points on it, a 3D map, and the camera's path.

```bash
live/run.sh
```

It prints the address to open. Nothing needs installing on the laptop. Ctrl-C
stops it. On a 64-bit ARM computer such as the Pi it downloads the ready-built
image; anywhere else it compiles.

With only the camera, shape and path are right but size is not: one camera cannot
tell a small near scene from a large far one, and the size it assumes drifts. With
the flight controller's IMU as well, sizes are in metres, down is the real down,
and it can get through moments when the picture is no use.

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

## With the IMU

**Take the propellers off.**

1. Fix the camera and the flight controller to the same stiff frame. If one can
   move against the other, the IMU makes tracking worse, not better.
2. Connect the flight controller's own USB port to this computer. It can be
   plugged in at any time. The numbers at the top then show `IMU 200 per second`.
3. Calibrate the lens first, if that has not been done. Then press **Calibrate
   IMU** and turn the whole drone in front of the board until the three bars are
   full. This measures which way the camera points relative to the flight
   controller, and the delay between them. Do it again if either is moved.
4. Move, with changes of speed. It starts as camera only and switches over once it
   is sure of the size. **from start** at the top is then a real distance: carry
   the drone along a tape measure to check it.

Without a flight controller, or before calibrating, it uses only the camera. If
the motion data stops it starts again without it, and again with it once it is back.

It asks the flight controller for its IMU data 200 times a second, on the USB
link only and until it restarts, and for the time. It sends nothing else: no
settings, no position and no commands. `live/imu.py` has the whole list.

What it does not know yet:

- **Where the flight controller is**, as opposed to how it is turned. A few
  centimetres matter little. `--imu-at 0.02,0.05,-0.08` gives it, in metres from
  the lens: right, down, ahead.
- **How noisy this drone is.** The settings are the ones for the EuRoC drone, and
  have not been tried with this one's motors running.
- ArduPilot's IMU data has been through its own filters, which delay it. The
  calibration includes that delay, so calibrate again after changing
  `INS_GYRO_FILTER` or `INS_ACCEL_FILTER`.

## Depth and obstacles

On an RK3588 with Rockchip's kernel, such as the Pi, it also guesses the depth of
the whole picture and marks what is nearer than about 4 metres as cubes in the
map. It is a guess, for looking at only. [depth/README.md](../depth/README.md)
says how it works and how far to trust it. `LIVE_DEPTH=0 live/run.sh` leaves it out.

## Settings

`live/run.sh --help` has them all. The usual ones:

| | |
|---|---|
| `--full` | 2000 points instead of 800. A denser map for more work. |
| `--fps 30` | Frames given to DM-VIO, from the camera's 100 |
| `--exposure-ms 4` | Fixed exposure. By default it is chosen at the start, at most 8.3 ms, and then locked. |
| `LIVE_IMU=0` | Leave the IMU out. Or name another serial device, for example an adapter on a MAVLink port at 921600 baud (environment variable) |
| `LIVE_CAMERA=/dev/video2` | Another camera (environment variable) |
| `DMVIO_IMAGE=build` | Compile this checkout instead of downloading (environment variable) |

The camera runs at 1280x800, decoded at half size, so DM-VIO gets 640x400 with
the whole view.

**Who can see it.** The page has no password. With Tailscale running it is only
served on the Tailscale address. Without, anyone on the same network can open it.

## Files

In `~/dmvio-data`: `camera/lens.json` and `camera/imu.json` are the calibrations,
worth copying before the card is reflashed, and `live/log.txt` is DM-VIO's own output
(`live/crashes.txt` keeps the end of it for each crash). The messages
between DM-VIO and the page are described in `src/live/StreamWrapper.h`.

## Trying it without a camera

```bash
docker run --rm -p 127.0.0.1:8090:8090 -v ~/dmvio-data:/data normallaw-dm-vio-live \
  --replay /data/MH_03_medium/mav0/cam0/data --replay-times /data/MH_03_medium/mav0/cam0/times.txt \
  --calib /data/MH_03_medium/mav0/cam0/camera.txt --replay-start 410
```

`bench/run.sh` downloads that flight. Add
`--replay-imu /data/MH_03_medium/mav0/cam0/imu.txt` to use its IMU too.

`python3 -m unittest test_imu` in this folder tests the link to the flight
controller and the IMU calibration, without either.
