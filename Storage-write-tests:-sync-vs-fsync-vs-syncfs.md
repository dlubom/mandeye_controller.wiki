# Storage write tests: `sync` vs `fsync` vs `syncfs`

Test session: 2 Dec 2026, Raspberry Pi 4 Model B Rev 1.1, `mandeye-cavetronic.h`, 2× MID-360.

## Background
In a 36 min continuous recording the typical chunk save took ~3.4 s (p95 5.7 s), but some saves took 7–11.5 s. Each slow save was followed by an oversized chunk (up to 4.7 M input points instead of ~2.0 M), because data keeps accumulating while the previous chunk is being written. Above 4 M points the recorder decimates the chunk, so slow saves can cost data.

After every chunk the controller calls `system("sync")` in `saveStatusData()`. We tested whether this call, the USB drive or something else causes the spikes.

## Recording drive
- USB 3.0 flash drive, 57 GB, exFAT, connected at 5000M with the `uas` driver (`lsusb -t`).
- Mounted by usbmount at `/media/usb` with:
  `rw,nosuid,nodev,noexec,noatime,nodiratime,sync,fmask=0000,dmask=0000,allow_utime`
- The **`sync` mount option** makes every write synchronous: a write returns only after the data is on the drive.

## Method
`sync_bench.py` (below) imitates one saved chunk: a 6 MB "LAZ" file plus three small files (IMU, status, `.sn`). It then flushes them with each method in turn:

| Method | What it flushes |
|---|---|
| `sync` | `system("sync")`, as the controller does today: all filesystems, including the SD card |
| `fsync` | `fsync()` of each written file + `fsync()` of the directory |
| `syncfs` | `syncfs()` on the recording filesystem only |

Methods run interleaved, 40 rounds each. The controller was stopped during the test. The `--sd-load` run keeps writing to the SD card in the background, imitating logs and journal traffic during a real recording.

## Results
Without SD-card load:

| method | flush p50 | flush p95 | flush max | write + flush p50 | MB/s |
|---|---:|---:|---:|---:|---:|
| sync | 0.029 s | 0.073 s | 0.099 s | 0.286 s | 21.0 |
| fsync | 0.002 s | 0.003 s | 0.003 s | 0.263 s | 22.8 |
| syncfs | 0.001 s | 0.001 s | 0.002 s | 0.259 s | 23.1 |

With SD-card load (`--sd-load`):

| method | flush p50 | flush p95 | flush max | write + flush p50 | MB/s |
|---|---:|---:|---:|---:|---:|
| sync | 0.102 s | 0.328 s | **3.336 s** | 0.367 s | 16.3 |
| fsync | 0.002 s | 0.003 s | 0.017 s | 0.264 s | 22.7 |
| syncfs | 0.001 s | 0.003 s | 0.025 s | 0.266 s | 22.5 |

## Conclusions
1. **The USB drive is not the bottleneck.** Writing 6 MB takes ~0.26 s (~23 MB/s, synchronous). The recorder needs ~1.6 MB/s on average (~5.8 GB/h with the zero-return filter on), so there is ~10× headroom. Moving the drive to another port does not help (it already runs at USB 3.0 with UAS).
2. **Most of the ~3.4 s chunk save time is LAZ compression** (CPU), not the drive.
3. **`fsync`/`syncfs` take milliseconds** because, with the `sync` mount option, the data is already on the drive when the write returns.
4. **`system("sync")` adds no protection for the USB data, it only waits for the SD card.** Under SD-card write load it reached 3.3 s, which is the most likely cause of the 7–11 s save spikes seen during recording.
5. **Keep the `sync` mount option.** It is the main protection against data loss on a sudden power cut, which is a realistic scenario in the field.

## Recommendations
- In `saveStatusData()`, replace `system("sync")` with `syncfs()` on the recording filesystem. It keeps the same guarantees for the USB data (all files and directory entries), cannot forget a file, and does not wait for the SD card.
- Per-file `fsync()` is equally fast here but needs an `fsync()` for every file type and for the directory; forgetting one risks silent data loss. `syncfs()` is the safer one-line change.
- Independently, reduce SD-card writes (journald in RAM: `Storage=volatile`, `RuntimeMaxUse=50M`). This shortens the spikes even with the current code.
- After changing the flush, verify with a power-cut test: cut power during recording several times and check that all chunks except the last are complete and open in HDMapping.

## Reproducing
```bash
sudo systemctl stop mandeye_controller.service
python3 sync_bench.py --rounds 40
python3 sync_bench.py --rounds 40 --sd-load
sudo systemctl start mandeye_controller.service
findmnt -no OPTIONS /media/usb   # check for the sync option
lsusb -t                          # 5000M = USB 3.0
```

## `sync_bench.py`
```python
#!/usr/bin/env python3
"""Benchmark sync vs fsync vs syncfs on the MandEye recording drive.

Each iteration imitates one saved chunk: one ~6 MB "LAZ" file plus small
IMU / status / .sn files, then flushes them with one of the methods:
  sync    - system("sync")              (what the controller does today)
  fsync   - fsync() of every file + fsync() of the directory
  syncfs  - syncfs() on the recording filesystem only

Usage:
  python3 sync_bench.py                       # 20 rounds per method on /media/usb
  python3 sync_bench.py --dir /media/usb --rounds 40 --size-mb 6
  python3 sync_bench.py --sd-load             # also keep writing to the SD card meanwhile
Stop the controller first so its own writes do not disturb the numbers:
  sudo systemctl stop mandeye_controller.service
"""
import argparse
import ctypes
import os
import shutil
import statistics
import subprocess
import threading
import time

libc = ctypes.CDLL("libc.so.6", use_errno=True)


def write_chunk(d, i, payload):
    names = []
    for name, data in ((f"lidar{i:04d}.laz", payload),
                       (f"imu{i:04d}.csv", os.urandom(120_000)),
                       (f"status{i:04d}.json", os.urandom(3_000)),
                       (f"lidar{i:04d}.sn", b"0 47MDN1E0030018\n1 47MDN1E0030456\n")):
        p = os.path.join(d, name)
        with open(p, "wb") as f:
            f.write(data)
        names.append(p)
    return names


def flush_sync(d, files):
    subprocess.run(["sync"], check=True)


def flush_fsync(d, files):
    for p in files:
        fd = os.open(p, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    dfd = os.open(d, os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def flush_syncfs(d, files):
    fd = os.open(d, os.O_RDONLY)
    try:
        if libc.syncfs(fd) != 0:
            raise OSError(ctypes.get_errno(), "syncfs failed")
    finally:
        os.close(fd)


METHODS = {"sync": flush_sync, "fsync": flush_fsync, "syncfs": flush_syncfs}


def sd_writer(stop):
    # Imitates logs/journal traffic on the SD card (what plain sync also flushes).
    p = os.path.expanduser("~/.sync_bench_sd_load")
    while not stop.is_set():
        with open(p, "ab") as f:
            f.write(os.urandom(256_000))
        time.sleep(0.2)
    os.remove(p)


def pct(v, q):
    s = sorted(v)
    return s[min(len(s) - 1, int(q * (len(s) - 1) + 0.5))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="/media/usb")
    ap.add_argument("--rounds", type=int, default=20)
    ap.add_argument("--size-mb", type=float, default=6.0)
    ap.add_argument("--sd-load", action="store_true")
    a = ap.parse_args()

    work = os.path.join(a.dir, "sync_bench_tmp")
    os.makedirs(work, exist_ok=True)
    payload = os.urandom(int(a.size_mb * 1024 * 1024))
    stop = threading.Event()
    if a.sd_load:
        threading.Thread(target=sd_writer, args=(stop,), daemon=True).start()

    results = {m: {"write": [], "flush": []} for m in METHODS}
    try:
        subprocess.run(["sync"], check=True)
        for r in range(a.rounds):
            for m, fn in METHODS.items():  # interleave methods to share the drive's state fairly
                d = os.path.join(work, m)
                os.makedirs(d, exist_ok=True)
                t0 = time.perf_counter()
                files = write_chunk(d, r, payload)
                t1 = time.perf_counter()
                fn(d, files)
                t2 = time.perf_counter()
                results[m]["write"].append(t1 - t0)
                results[m]["flush"].append(t2 - t1)
            print(f"round {r + 1}/{a.rounds} done", end="\r", flush=True)
    finally:
        stop.set()
        shutil.rmtree(work, ignore_errors=True)
        subprocess.run(["sync"])

    print(f"\nDrive: {a.dir}, chunk {a.size_mb} MB + 3 small files, {a.rounds} rounds"
          + (", with SD-card load" if a.sd_load else ""))
    print("| method | flush p50 s | flush p95 s | flush max s | write+flush p50 s | MB/s (p50) |")
    print("|---|---:|---:|---:|---:|---:|")
    for m, v in results.items():
        f, w = v["flush"], v["write"]
        tot = [x + y for x, y in zip(w, f)]
        mbps = a.size_mb / statistics.median(tot)
        print(f"| {m} | {statistics.median(f):.3f} | {pct(f, 0.95):.3f} | {max(f):.3f} | "
              f"{statistics.median(tot):.3f} | {mbps:.1f} |")


if __name__ == "__main__":
    main()
```