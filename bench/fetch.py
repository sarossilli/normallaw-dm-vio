#!/usr/bin/env python3
"""Download one EuRoC machine hall flight and lay it out for DM-VIO.

ETH publishes the five flights as a single 12.7 GB zip. This reads only the
left camera and the IMU of one of them, about 1 GB, with HTTP range requests.
The recordings are ETH's (https://doi.org/10.3929/ethz-b-000690084), so they
are downloaded from there and never stored in this repository or the image.
"""
import argparse
import io
import shutil
import sys
import time
import urllib.error
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

URL = ("https://www.research-collection.ethz.ch/server/api/core/bitstreams/"
       "7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content")
REF = Path("/opt/dmvio")
BLOCK = 8 << 20
# EuRoC cam0, from DM-VIO's own download script.
CAMERA = """458.654 457.296 367.215 248.375 -0.28340811 0.07395907 0.00019359 1.76187114e-05
752 480
crop
640 480
"""


def get_range(first, last):
    req = urllib.request.Request(URL, headers={"Range": f"bytes={first}-{last}"})
    for attempt in range(8):
        try:
            with urllib.request.urlopen(req, timeout=120) as r:
                if r.status != 206:
                    raise OSError(f"no range support (HTTP {r.status})")
                data = r.read()
                if len(data) != last - first + 1:
                    raise OSError("short read")
                return data, int(r.headers["Content-Range"].split("/")[1])
        except OSError as e:
            if attempt == 7:
                sys.exit(f"download failed: {e}")
            wait = 2**attempt
            if isinstance(e, urllib.error.HTTPError) and e.code == 429:
                # Too many requests. The limit is per address, and GitHub's
                # machines share theirs, so this can take minutes to clear.
                after = e.headers.get("Retry-After", "")
                wait = min(int(after), 300) if after.isdigit() else 60
                print(f"the server is busy, waiting {wait} s", flush=True)
            time.sleep(wait)


class Remote(io.RawIOBase):
    """A file on the server, read in blocks, four ahead at a time."""

    def __init__(self):
        self.size = get_range(0, 0)[1]
        self.pos, self.blocks, self.pool = 0, {}, ThreadPoolExecutor(4)

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = off + (0, self.pos, self.size)[whence]
        return self.pos

    def _want(self, n):
        if n not in self.blocks and n * BLOCK < self.size:
            last = min((n + 1) * BLOCK, self.size) - 1
            self.blocks[n] = self.pool.submit(get_range, n * BLOCK, last)

    def readinto(self, buf):
        n, off = divmod(self.pos, BLOCK)
        if self.pos >= self.size:
            return 0
        self._want(n)
        # Read ahead only once reading is sequential, not while seeking.
        if n - 1 in self.blocks:
            for k in range(1, 5):
                self._want(n + k)
        data = self.blocks[n].result()[0][off:off + len(buf)]
        for old in [k for k in self.blocks if k < n - 1]:
            del self.blocks[old]
        buf[:len(data)] = data
        self.pos += len(data)
        return len(data)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--flight", default="MH_03_medium")
    ap.add_argument("--data", type=Path, default=Path("/data"))
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()
    cam = args.data / args.flight / "mav0" / "cam0"
    if (cam / "imu.txt").exists():
        print(f"{args.flight} is already downloaded")
        return

    outer = zipfile.ZipFile(io.BufferedReader(Remote(), 1 << 16))
    if args.list:
        for i in outer.infolist():
            print(i.file_size, i.compress_size, i.compress_type, i.filename)
        return
    info = outer.getinfo(f"machine_hall/{args.flight}/{args.flight}.zip")
    args.data.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(args.data).free < 3 * info.file_size:
        sys.exit(f"needs {3 * info.file_size / 1e9:.0f} GB free in {args.data}")
    part = args.data / f"{args.flight}.zip.part"
    print(f"downloading {args.flight}, {info.file_size / 1e9:.1f} GB", flush=True)
    done, shown = 0, 0
    with outer.open(info) as src, open(part, "wb") as dst:
        while chunk := src.read(1 << 20):
            dst.write(chunk)
            done += len(chunk)
            if done * 10 // info.file_size > shown:
                shown = done * 10 // info.file_size
                print(f"  {shown * 10}%", flush=True)

    # Reading to the end above also checked the outer zip's checksum.
    (cam / "data").mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(part) as inner:
        images = [n for n in inner.namelist()
                  if n.startswith("mav0/cam0/data/") and n.endswith(".png")]
        for n in images:
            with inner.open(n) as src, open(cam / "data" / Path(n).name, "wb") as dst:
                shutil.copyfileobj(src, dst)
        imu = inner.read("mav0/imu0/data.csv").decode()
    shutil.copy(REF / "times" / f"mav_{args.flight}.txt", cam / "times.txt")
    count = len((cam / "times.txt").read_text().split("\n")) - 1
    if count != len(images):
        sys.exit(f"{len(images)} images but {count} timestamps")
    (cam / "camera.txt").write_text(CAMERA)
    lines = [x.replace(",", " ") for x in imu.splitlines() if x and x[0] != "#"]
    # Written last: this file is what marks the flight as complete.
    (cam / "imu.txt").write_text("\n".join(lines) + "\n")
    part.unlink()
    print(f"{args.flight}: {len(images)} images", flush=True)


if __name__ == "__main__":
    main()
