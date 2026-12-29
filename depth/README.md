# Depth and obstacles, next to DM-VIO

Guesses the distance of every pixel in the camera's picture with a small neural
network, and marks what is in the way as red cubes in the live 3D map. It runs
on the RK3588's NPU, so DM-VIO keeps the fast CPU cores.

`live/run.sh` starts it with the live view. `LIVE_DEPTH=0 live/run.sh` leaves it out.

**It only shows obstacles. Do not let anything steer by it.**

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

## Speed

Not measured on the Pi yet. The model is not reduced to 8 bits, because that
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
