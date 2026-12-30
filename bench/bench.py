#!/usr/bin/env python3
"""Play a recorded EuRoC drone flight through DM-VIO at real speed and report
whether this computer keeps up, and whether the position is right.

Runs inside the image. Use run.sh.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

REF = Path("/opt/dmvio")

# Start and end frames are the ones DM-VIO's authors use, and so is the error:
# Table I of https://arxiv.org/pdf/2201.04114, the median of ten runs.
FLIGHTS = {
    "MH_01_easy": (950, 3600, 0.065),
    "MH_02_easy": (800, 3000, 0.044),
    "MH_03_medium": (410, 2600, 0.097),
    "MH_04_difficult": (445, 1925, 0.102),
    "MH_05_difficult": (460, 2200, 0.096),
}

# preset=1 is DM-VIO's own real-time setting: 2000 points, 5 to 7 keyframes.
# "flight" is a lighter version for a drone's own computer, and "small" also
# shrinks the image. speed and preload come after the preset, which sets both.
FLIGHT = [
    "preset=1",
    "setting_desiredImmatureDensity=600",
    "setting_desiredPointDensity=800",
    "setting_minFrames=4",
    "setting_maxFrames=6",
    "setting_maxOptIterations=4",
]
PROFILES = {
    "full": ("640x480, 2000 points", ["preset=1"]),
    "flight": ("640x480, 800 points", FLIGHT),
    "small": ("416x320, 800 points", ["preset=3"]),
}


def fast_cores():
    """The fast cores: the four A76 on an RK3588. Two of them can rate slightly below the others."""
    caps = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        try:
            caps[cpu] = int(Path(f"/sys/devices/system/cpu/cpu{cpu}/cpu_capacity").read_text())
        except OSError:
            return sorted(os.sched_getaffinity(0))
    return [c for c, v in caps.items() if v >= 0.8 * max(caps.values())]


class Monitor(threading.Thread):
    """Hottest sensor and slowest clock while a run is going."""

    def __init__(self, cores):
        super().__init__(daemon=True)
        self.cores, self.temps, self.freqs = cores, [], []
        self.stopping = threading.Event()

    def run(self):
        while not self.stopping.wait(1.0):
            temps = []
            for zone in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
                try:
                    temps.append(int(zone.read_text()) / 1000)
                except (OSError, ValueError):
                    pass
            if temps:
                self.temps.append(max(temps))
            for c in self.cores:
                try:
                    f = Path(f"/sys/devices/system/cpu/cpu{c}/cpufreq/scaling_cur_freq")
                    self.freqs.append(int(f.read_text()) / 1e6)
                except (OSError, ValueError):
                    pass


def trajectory_error(result, truth):
    """RMS position error in metres after rotating and shifting the path onto
    the ground truth, but NOT scaling it, plus the scale error in percent."""
    try:
        est = np.loadtxt(result, ndmin=2)
    except (OSError, ValueError):
        return None
    if len(est) < 50:
        return None
    gt = np.genfromtxt(truth)
    gt = gt[~np.isnan(gt[:, 1])]
    idx = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    idx -= (est[:, 0] - gt[idx - 1, 0]) < (gt[idx, 0] - est[:, 0])
    ok = np.abs(gt[idx, 0] - est[:, 0]) < 0.01
    if ok.sum() < 50:
        return None
    a, b = est[ok, 1:4], gt[idx[ok], 1:4]
    a0, b0 = a - a.mean(0), b - b.mean(0)
    u, s, vt = np.linalg.svd(b0.T @ a0)
    d = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    rot = u @ d @ vt
    rmse = float(np.sqrt(((b0 - a0 @ rot.T) ** 2).sum(1).mean()))
    scale = float((s * np.diag(d)).sum() / (a0**2).sum())
    path = float(np.linalg.norm(np.diff(b, axis=0), axis=1).sum())
    return {"rmse_m": rmse, "scale_error_pct": abs(1 / scale - 1) * 100,
            "path_m": path, "poses": int(ok.sum())}


def timings(raw):
    out = {"track": [], "keyframe": []}
    if raw.exists():
        for line in raw.read_text().splitlines():
            kind, sec = line.split()
            out[kind].append(float(sec) * 1000)
    return {k: np.array(v) for k, v in out.items()}


def run_once(flight, profile, data, out, cores, frames, max_seconds):
    start, end, paper = FLIGHTS[flight]
    if frames:
        end = min(end, start + frames)
    out.mkdir(parents=True, exist_ok=True)
    cam = data / flight / "mav0" / "cam0"
    cmd = ["taskset", "-c", ",".join(map(str, cores)), "dmvio_dataset",
           f"files={cam}/data", f"calib={cam}/camera.txt", f"tsFile={cam}/times.txt",
           f"imuFile={cam}/imu.txt", f"settingsFile={REF}/euroc.yaml", "mode=1",
           *PROFILES[profile][1], "speed=1", "preload=0", "nogui=1", "quiet=1", "useimu=1",
           f"start={start}", f"end={end}", f"resultsPrefix={out}/"]
    monitor = Monitor(cores)
    monitor.start()
    with open(out / "log.txt", "w") as log:
        try:
            code = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=out,
                                  timeout=max_seconds).returncode
        except subprocess.TimeoutExpired:
            code = "timeout"
    monitor.stopping.set()
    monitor.join()

    log = (out / "log.txt").read_text(errors="replace")
    t = timings(out / "timings.txt.raw")
    track, kf = t["track"], t["keyframe"]
    times = np.loadtxt(cam / "times.txt", usecols=1)[start:end]
    span = float(times[-1] - times[0])
    pct = lambda a, p: float(np.percentile(a, p)) if len(a) else None
    skipped = len(re.findall(r"^SKIPFRAME", log, re.M))
    result = {
        "flight": flight, "profile": profile, "exit": code,
        "lost": "LOST!!" in log, "restarts": log.count("RESETTING!"),
        "frames": len(times), "skipped": skipped, "seconds": span,
        "interval_ms": span / (len(times) - 1) * 1000,
        "track_ms": {"median": pct(track, 50), "p95": pct(track, 95), "max": pct(track, 100)},
        "keyframe_ms": {"median": pct(kf, 50), "p95": pct(kf, 95), "max": pct(kf, 100)},
        "keyframes_per_s": len(kf) / span,
        # How much of the time each of the two threads was busy.
        "track_busy_pct": float(track.sum()) / span / 10,
        "keyframe_busy_pct": float(kf.sum()) / span / 10,
        "error": trajectory_error(out / "resultScaled.txt",
                                  REF / "gt" / f"mav_{flight}.txt"),
        "paper_rmse_m": None if frames else paper,
        "max_temp_c": max(monitor.temps, default=None),
        "min_ghz": min(monitor.freqs, default=None),
        "max_ghz": max(monitor.freqs, default=None),
    }
    result["verdict"] = verdict(result)
    (out / "result.json").write_text(json.dumps(result, indent=1))
    return result


def verdict(r):
    """Every reason this run does not count as real time. Empty is a pass."""
    bad = []
    if r["exit"] != 0:
        bad.append(f"DM-VIO ended with {r['exit']}")
    if r["lost"]:
        bad.append("lost tracking")
    if r["skipped"]:
        bad.append(f"skipped {r['skipped']} frames")
    p95 = r["track_ms"]["p95"]
    if p95 is None:
        bad.append("no timings")
    elif p95 > r["interval_ms"] / 2:
        bad.append(f"tracking p95 {p95:.0f} ms is over half the frame interval")
    e = r["error"]
    if e is None:
        bad.append("no position to compare")
    elif r["paper_rmse_m"] and e["rmse_m"] > 3 * r["paper_rmse_m"]:
        bad.append(f"position error {e['rmse_m']:.2f} m is over 3x the paper's")
    return bad


def fmt(v, spec="{:.0f}"):
    return "-" if v is None else spec.format(v)


def report(results, info):
    rows = ["| Settings | Track p50/p95/max ms | Keyframe p50/p95 ms | Keyframes/s "
            "| Busy track/kf | Skipped | Error m (paper) | Scale | Max C | GHz | Result |",
            "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        t, k, e = r["track_ms"], r["keyframe_ms"], r["error"] or {}
        rows.append("| " + " | ".join([
            f"{r['profile']} ({PROFILES[r['profile']][0]})",
            "/".join(fmt(t[x]) for x in ("median", "p95", "max")),
            "/".join(fmt(k[x]) for x in ("median", "p95")),
            f"{r['keyframes_per_s']:.1f}",
            f"{r['track_busy_pct']:.0f}%/{r['keyframe_busy_pct']:.0f}%",
            f"{r['skipped']}/{r['frames']}",
            f"{fmt(e.get('rmse_m'), '{:.3f}')} ({fmt(r['paper_rmse_m'], '{:.3f}')})",
            fmt(e.get("scale_error_pct"), "{:.1f}%"),
            fmt(r["max_temp_c"]),
            f"{fmt(r['min_ghz'], '{:.2f}')}-{fmt(r['max_ghz'], '{:.2f}')}",
            "PASS" if not r["verdict"] else "FAIL: " + "; ".join(r["verdict"]),
        ]) + " |")
    head = [f"{k}: {v}" for k, v in info.items()]
    return "\n".join(head + [""] + rows) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--flight", default="MH_03_medium", choices=FLIGHTS)
    ap.add_argument("--profiles", default="full,flight,small")
    ap.add_argument("--minutes", type=float, default=0,
                    help="then repeat the flight profile this long, to see if heat slows it")
    ap.add_argument("--frames", type=int, default=0, help="only this many frames, for a quick check")
    ap.add_argument("--data", type=Path, default=Path("/data"))
    args = ap.parse_args()
    profiles = args.profiles.split(",")
    if unknown := set(profiles) - set(PROFILES):
        ap.error(f"unknown profile: {', '.join(unknown)}")
    if not (args.data / args.flight / "mav0/cam0/imu.txt").exists():
        sys.exit(f"{args.flight} is not in {args.data}; run fetch.py first")

    cores = fast_cores()
    out = args.data / "results" / time.strftime("%Y%m%d-%H%M%S")
    try:
        model = Path("/proc/device-tree/model").read_bytes().rstrip(b"\0").decode()
    except OSError:
        model = os.uname().machine
    mem = re.search(r"MemTotal:\s+(\d+)", Path("/proc/meminfo").read_text())
    info = {"Computer": model, "Cores used": ",".join(map(str, cores)),
            "Memory": f"{int(mem[1]) / 1048576:.0f} GB", "Flight": args.flight,
            "Kernel": os.uname().release}

    results = []

    def go(profile, label):
        print(f"running {label} ...", flush=True)
        r = run_once(args.flight, profile, args.data, out / label.replace(" ", "-"),
                     cores, args.frames, 900)
        results.append(r)
        print("  " + ("PASS" if not r["verdict"] else "FAIL: " + "; ".join(r["verdict"])),
              flush=True)

    for p in profiles:
        go(p, p)
    deadline = time.monotonic() + args.minutes * 60
    n = 0
    while time.monotonic() < deadline:
        n += 1
        go("flight", f"flight soak {n}")

    text = report(results, info)
    (out / "report.md").write_text(text)
    (out / "report.json").write_text(json.dumps({"info": info, "runs": results}, indent=1))
    shutil.copy(out / "report.md", args.data / "results" / "latest.md")
    print("\n" + text)
    sys.exit(any(r["verdict"] for r in results))


if __name__ == "__main__":
    main()
