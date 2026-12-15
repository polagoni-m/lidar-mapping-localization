#!/usr/bin/env python3
"""Fetch selected members of a KITTI raw *_sync.zip without downloading the archive.

The KITTI raw archives are multi-GB zips. This script reads the zip central
directory through HTTP range requests and extracts only the members that match
the requested filters (for example OXTS packets and every 2nd Velodyne scan).
Nothing but the extracted files is written to disk.

KITTI raw data: (c) Geiger, Lenz, Stiller, Urtasun, CC BY-NC-SA 3.0.
"""

from __future__ import annotations

import argparse
import fnmatch
import io
import os
import re
import sys
import urllib.request
import zipfile

BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"


class HttpRangeFile(io.RawIOBase):
    """Minimal seekable read-only file backed by HTTP range requests."""

    def __init__(self, url: str) -> None:
        super().__init__()
        self.url = url
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req, timeout=60) as r:
            self.size = int(r.headers["Content-Length"])
        self.pos = 0
        self.bytes_fetched = 0

    def seekable(self) -> bool:
        return True

    def readable(self) -> bool:
        return True

    def tell(self) -> int:
        return self.pos

    def seek(self, offset: int, whence: int = io.SEEK_SET) -> int:
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        else:
            self.pos = self.size + offset
        return self.pos

    def readinto(self, b) -> int:  # type: ignore[override]
        if self.pos >= self.size:
            return 0
        end = min(self.pos + len(b), self.size) - 1
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{end}"})
        for attempt in range(5):
            try:
                with urllib.request.urlopen(req, timeout=120) as r:
                    data = r.read()
                break
            except OSError:
                if attempt == 4:
                    raise
        n = len(data)
        b[:n] = data
        self.pos += n
        self.bytes_fetched += n
        return n


def frame_index(name: str) -> int | None:
    m = re.search(r"(\d{10})\.(bin|txt|png)$", name)
    return int(m.group(1)) if m else None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("drive", help="e.g. 2011_09_30_drive_0027")
    ap.add_argument("--out", required=True, help="output root (date folder is created)")
    ap.add_argument("--include", nargs="+", default=["*/oxts/*"], help="glob patterns")
    ap.add_argument("--stride", type=int, default=1, help="keep frames with index %% stride == 0")
    ap.add_argument("--stride-pattern", default="*/velodyne_points/data/*", help="members the stride applies to")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument(
        "--archive",
        default="sync",
        choices=["sync", "extract"],
        help="sync (10 Hz, frame-aligned) or extract (raw rates, e.g. 100 Hz OXTS)",
    )
    ap.add_argument(
        "--concat",
        default=None,
        help="write */data/*.txt members as '<index> <line>' rows of this one file "
        "instead of one small file each (saves disk blocks)",
    )
    args = ap.parse_args()

    url = f"{BASE}/{args.drive}/{args.drive}_{args.archive}.zip"
    raw = HttpRangeFile(url)
    print(f"{url}: {raw.size / 1e9:.2f} GB on server", flush=True)
    zf = zipfile.ZipFile(io.BufferedReader(raw, buffer_size=4 << 20))
    members = []
    for info in zf.infolist():
        if info.is_dir() or not any(fnmatch.fnmatch(info.filename, p) for p in args.include):
            continue
        if fnmatch.fnmatch(info.filename, args.stride_pattern):
            idx = frame_index(info.filename)
            if idx is not None and idx % args.stride != 0:
                continue
        members.append(info)
    total = sum(i.file_size for i in members)
    print(f"selected {len(members)} members, {total / 1e6:.1f} MB uncompressed", flush=True)
    if args.dry_run:
        return 0
    concat = None
    if args.concat:
        os.makedirs(os.path.dirname(os.path.abspath(args.concat)), exist_ok=True)
        concat = open(args.concat + ".part", "w")
    for k, info in enumerate(members):
        idx = frame_index(info.filename)
        if concat is not None and idx is not None and "/data/" in info.filename:
            with zf.open(info) as src:
                concat.write(f"{idx} {src.read().decode().strip()}\n")
            continue
        dst = os.path.join(args.out, info.filename)
        if os.path.exists(dst) and os.path.getsize(dst) == info.file_size:
            continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with zf.open(info) as src, open(dst + ".part", "wb") as f:
            f.write(src.read())
        os.replace(dst + ".part", dst)
        if k % 100 == 0:
            print(f"  {k}/{len(members)} fetched={raw.bytes_fetched / 1e6:.0f} MB", flush=True)
    if concat is not None:
        concat.close()
        os.replace(args.concat + ".part", args.concat)
    print(f"done, fetched {raw.bytes_fetched / 1e6:.1f} MB over HTTP", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
