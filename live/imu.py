"""Read the flight controller's IMU over MAVLink, on the camera's clock.

ArduPilot stamps each sample with its own clock. TIMESYNC messages, answered by
the flight controller, tell how far that clock is from this computer's. Wire
delays then do not matter, only that the answer takes about as long as the
question. What is left is a constant, which calibrate_imu.py measures.

This only ever sends the three messages below: "I am here", "what time is it"
and "send me this message this often". The last one is not a setting, and the
flight controller forgets it when it restarts. No position, no command.
"""
import collections
import errno
import glob
import os
import select
import struct
import termios
import threading
import time
import tty

import numpy as np

HEARTBEAT, RAW_IMU, COMMAND_LONG, COMMAND_ACK, HIGHRES_IMU, TIMESYNC = 0, 27, 76, 77, 105, 111
# A number per message that both ends mix into the checksum, from MAVLink's definitions.
EXTRA = {HEARTBEAT: 50, RAW_IMU: 144, COMMAND_LONG: 152, COMMAND_ACK: 143, HIGHRES_IMU: 93, TIMESYNC: 34}
SET_MESSAGE_INTERVAL = 511
ONBOARD_CONTROLLER, NO_AUTOPILOT, ARDUPILOT = 18, 8, 3
VISUAL_INERTIAL_ODOMETRY = 197  # our component number

RATE = 200  # samples per second to ask for
LOWEST_RATE = 90  # DM-VIO wants about 100 or more
KEEP_SECONDS = 90  # of samples, for calibrating
RECORD = struct.Struct("<d6f")  # what src/live/ImuStream.h reads


def checksum(data):
    crc = 0xFFFF
    for b in data:
        b ^= crc & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        crc = (crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)
    return crc


def pack(sequence, system, component, message, payload):
    payload = payload.rstrip(b"\0") or b"\0"  # MAVLink 2 leaves out zeros at the end.
    body = struct.pack("<BBBBBB", len(payload), 0, 0, sequence & 255, system, component) \
        + message.to_bytes(3, "little") + payload
    return b"\xfd" + body + struct.pack("<H", checksum(body + bytes([EXTRA[message]])))


class Parser:
    """Finds the messages above in a stream of bytes, MAVLink 1 or 2."""

    def __init__(self):
        self.data = bytearray()

    def feed(self, data):
        self.data += data
        d, at, out = self.data, 0, []
        while at < len(d):
            if d[at] not in (0xFD, 0xFE):
                at += 1
                continue
            two = d[at] == 0xFD
            head = 10 if two else 6
            if len(d) - at < head:
                break
            size = head + d[at + 1] + 2 + (13 if two and d[at + 2] & 1 else 0)
            if len(d) - at < size:
                break
            end = at + head + d[at + 1]
            message = int.from_bytes(d[at + 7:at + 10], "little") if two else d[at + 5]
            if message in EXTRA:
                good = struct.unpack_from("<H", d, end)[0] == checksum(d[at + 1:end] + bytes([EXTRA[message]]))
                if not good:
                    at += 1
                    continue
                source = (d[at + 5], d[at + 6]) if two else (d[at + 3], d[at + 4])
                out.append((message, *source, bytes(d[at + head:end])))
                at += size
            elif at + size == len(d):
                break  # What comes next tells if this was a message.
            elif d[at + size] in (0xFD, 0xFE):
                at += size  # Some other message.
            else:
                at += 1  # Not a message at all, or damaged.
        del d[:at]
        return out


def unpack(layout, payload):
    size = struct.calcsize(layout)
    return struct.unpack(layout, payload[:size].ljust(size, b"\0"))


class Clock:
    """How far the flight controller's clock is from ours, from question and answer pairs."""

    def __init__(self):
        self.pairs = collections.deque(maxlen=100)  # 10 seconds

    def add(self, sent, theirs, received):
        self.pairs.append((received - sent, (sent + received) / 2 - theirs))

    @property
    def best(self):
        """The quickest answer had the least room for being lopsided."""
        return min(self.pairs) if len(self.pairs) >= 5 else (None, None)


class FlightController(threading.Thread):
    def __init__(self, device, changed=lambda: None):
        super().__init__(daemon=True)
        self.device, self.changed = device, changed
        self.lock = threading.Lock()
        self.sinks = []
        self.samples = collections.deque(maxlen=KEEP_SECONDS * 400)
        self.state, self.ready = {"state": "none"}, False

    # ---- for the rest of the program

    def feed(self, fd):
        """Give every sample from about now on to this file descriptor, until it is closed at the other end."""
        os.set_blocking(fd, False)
        with self.lock:
            recent = [RECORD.pack(*s) for s in self.samples if s[0] > time.monotonic() - 1]
            os.write(fd, b"".join(recent[-1000:]))
            self.sinks.append(fd)

    def between(self, start, end):
        """time, accelerometer and gyroscope as one array."""
        with self.lock:
            return np.array([s for s in self.samples if start <= s[0] <= end]).reshape(-1, 7)

    # ---- the link

    def run(self):
        while True:
            try:
                path = next(iter(sorted(glob.glob(self.device))), None)
                if path:
                    self.talk(path)
            except (OSError, termios.error) as e:
                if getattr(e, "errno", None) == errno.EACCES:
                    print(f"imu: not allowed to open {path}", flush=True)
            self.tell("none", False)
            time.sleep(1)

    def tell(self, state, ready, **numbers):
        new = {"state": state, **numbers}
        if new != self.state or ready != self.ready:
            became = ready != self.ready
            self.state, self.ready = new, ready
            if became:
                print(f"imu: {new}", flush=True)
            self.changed()

    def talk(self, path):
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd)
            settings = termios.tcgetattr(fd)
            settings[2] |= termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B921600  # USB ignores it.
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            termios.tcflush(fd, termios.TCIOFLUSH)
            self.listen(fd)
        finally:
            os.close(fd)

    def listen(self, fd):
        parser, clock, sequence = Parser(), Clock(), 0
        target, message, asked, refused = None, HIGHRES_IMU, -9, set()
        beat = ping = report = heard = time.monotonic()
        count = 0
        last = None  # (their time, our time) of the newest sample

        def send(kind, payload):
            nonlocal sequence
            data = pack(sequence, target[0] if target else 1, VISUAL_INERTIAL_ODOMETRY, kind, payload)
            sequence += 1
            try:
                os.write(fd, data)
            except BlockingIOError:
                pass  # It is not reading. Everything here is sent again anyway.

        while True:
            now = time.monotonic()
            if now >= beat:
                beat = now + 1
                send(HEARTBEAT, struct.pack("<IBBBBB", 0, ONBOARD_CONTROLLER, NO_AUTOPILOT, 0, 4, 3))
            if target and now >= ping:
                ping = now + 0.1
                send(TIMESYNC, struct.pack("<qq", 0, int(time.monotonic() * 1e9)))
            if target and now - heard > 1 and now - asked > 2:
                asked = now
                # Ask for the coarser message only if this firmware does not have the better one.
                message = RAW_IMU if HIGHRES_IMU in refused else HIGHRES_IMU
                send(COMMAND_LONG, struct.pack("<7fHBBB", message, 1e6 / RATE, 0, 0, 0, 0, 0,
                                               SET_MESSAGE_INTERVAL, *target, 0))
            if now >= report + 1:
                rate, count = count / (now - report), 0
                report = now
                delay = clock.best[0]
                ready = rate >= LOWEST_RATE and delay is not None and delay < 0.02
                state = ("ready" if ready else "waiting" if not target else
                         "silent" if rate == 0 else "slow" if rate < LOWEST_RATE else "timing")
                self.tell(state, ready, rate=5 * round(rate / 5),
                          delayMs=None if delay is None else round(delay * 1000, 1))

            if not select.select([fd], [], [], 0.05)[0]:
                continue
            data = os.read(fd, 4096)
            received = time.monotonic()
            if not data:
                raise OSError(errno.EIO, "unplugged")
            for kind, system, component, payload in parser.feed(data):
                if kind == HEARTBEAT and unpack("<IBBBBB", payload)[2] == ARDUPILOT:
                    target = (system, component)
                elif target != (system, component):
                    continue
                elif kind == COMMAND_ACK:
                    command, result = unpack("<HB", payload)
                    if command == SET_MESSAGE_INTERVAL and result not in (0, 5) and message == HIGHRES_IMU:
                        refused.add(message)
                        asked = -9
                elif kind == TIMESYNC:
                    theirs, ours = unpack("<qq", payload)
                    # Zero is a question. Ours come back within a moment.
                    if theirs and 0 <= received - ours / 1e9 < 1:
                        clock.add(ours / 1e9, theirs / 1e9, received)
                elif kind == message:
                    heard = received
                    if kind == HIGHRES_IMU:
                        values = unpack("<Q6f", payload)
                        theirs, motion = values[0] / 1e6, values[1:]
                    else:
                        values = unpack("<Q6h", payload)
                        theirs = values[0] / 1e6
                        motion = [v * 9.80665e-3 for v in values[1:4]] + [v * 1e-3 for v in values[4:]]
                    count += 1
                    if last and theirs < last[0] - 1:
                        raise OSError(errno.EIO, "the flight controller restarted")
                    offset = clock.best[1]
                    if offset is None:
                        continue
                    ours = theirs + offset
                    # The offset is measured again and again, so it moves by some microseconds.
                    if last and ours <= last[1]:
                        continue
                    last = (theirs, ours)
                    self.store((ours, *motion))

    def store(self, sample):
        record = RECORD.pack(*sample)
        with self.lock:
            self.samples.append(sample)
            for fd in list(self.sinks):
                try:
                    os.write(fd, record)
                except OSError:  # Closed, or stuck for thousands of samples.
                    os.close(fd)
                    self.sinks.remove(fd)


class Recording:
    """An IMU file in the EuRoC layout instead of a flight controller, for testing."""

    def __init__(self, path):
        d = np.loadtxt(path)
        self.records = b"".join(RECORD.pack(r[0] * 1e-9, *r[4:7], *r[1:4]) for r in d)
        self.state, self.ready = {"state": "ready", "rate": 200, "delayMs": 0}, True

    def feed(self, fd):
        def write():
            with os.fdopen(fd, "wb") as f:
                try:
                    f.write(self.records)
                except BrokenPipeError:
                    pass
        threading.Thread(target=write, daemon=True).start()

    def start(self):
        pass
