# Depth and obstacles, next to DM-VIO

Guesses the distance of every pixel in the camera's picture with a small neural
network, and marks what is in the way as red cubes in the live 3D map. It runs
on the RK3588's NPU, so DM-VIO keeps the fast CPU cores.

`live/run.sh` starts it with the live view. `LIVE_DEPTH=0 live/run.sh` leaves it out.

**Do not let anything steer by the obstacles. They are for looking at.**

- The distances are a guess. The network has never measured anything, and it does
  not know this lens. On one recorded flight (EuRoC MH_03) its metre was right to
  about 15% over the whole flight, but off by up to 2 times in single pictures.
  How it does in other places is not known.
- It can be wrong about glass, mirrors, wires, thin branches and scenes unlike
  its training pictures. No mark does not mean no obstacle.
- An IMU in DM-VIO will give the map a real metre, and this can then use it.

## How it works

1. `live/server.py` passes it the pictures, poses and points that DM-VIO already
   makes, over a socket in the data folder. The camera has only one reader.
2. The network ([YOLO26n depth](https://docs.ultralytics.com/tasks/depth)) turns
   the picture, at 640x384, into a depth for every 4x4 pixels.
3. That is fitted to DM-VIO's own points, overall and then in each part of the
   picture, which places it in the map. If they disagree too much, nothing is
   marked. On the same flight, at points it was not given, the typical depth
   error went from 17% to 9%, not counting the length of a metre.
4. Things nearer than 4 metres become 20 cm cubes. The floor and the ceiling are
   left out when they can be told apart. A cube needs 3 pictures to appear, and
   goes when a later picture sees through it.

A new DM-VIO map (after tracking is lost) starts with no obstacles, and needs
about ten pictures with enough DM-VIO points before it marks any.

## Depth for DM-VIO itself

Off, unless `live/run.sh` gets `--use-depth`. DM-VIO normally has to see things
from two places before it knows any depth, so it cannot start while the camera
only turns. With `--use-depth` it takes the network's depth for:

- **Starting.** The first picture gets its shape from the network, and tracking
  starts two pictures later. DM-VIO waits up to half a second for that depth.
- **New points.** Each is looked for near the guessed depth, not everywhere. While
  the camera only turns, new points are held at the guess until movement
  measures them.

No obstacles are marked until the camera has moved, because there is nothing measured
to compare the guess with.

Only the shape is used, never the metre. The size of the map is as unknown as before.

Measured on a PC, with the depth arriving as late as on the Pi (0.1 s):

| | without | with |
|---|---|---|
| Starts that failed, on three EuRoC flights (MH_03, 04 and 05), restarting every 4 s | 13 of 94 | 0 of 84 |
| Camera that only turns, 28 s, three made-up recordings | never starts | tracks from the second start on |
| Position error over each flight, about 65 s, after scaling | 0.11, 0.16, 0.08 m | 0.11, 0.13, 0.09 m |

So it helps with starting, and changes little once DM-VIO is running. The turning
recordings are one still picture each, panned with noise added. A hand-held camera
and other places are not tested, and nor is this on the Pi. With an IMU the quick
start stays off, because DM-VIO finds out which way is down during the longer one.

## Speed

On the Pi's NPU the model alone takes 84.5 ms (median of 300 runs, at most 89),
so 11 to 12 pictures per second. How warm the Pi gets, and how fast it is next to
DM-VIO, is not measured yet. The model is not reduced to 8 bits, because that
needs hundreds of example pictures with known depth. If it is too slow, try
416x256 first: on the recorded flight it was slightly less accurate.

## Changing the model

The size and the weights are in the `Dockerfile`; `convert.py` does the rest.
Measure a new one on the Pi before keeping it.

## Testing

`python3 -m unittest` in this folder. On a PC, with a recorded flight in
`~/dmvio-data` (see `live/README.md`, "Trying it without a camera"):

```bash
docker build -t normallaw-depth-cpu --target cpu depth
docker run --rm --network none -v ~/dmvio-data:/data normallaw-depth-cpu
```

Licences: [NOTICE.md](NOTICE.md).
