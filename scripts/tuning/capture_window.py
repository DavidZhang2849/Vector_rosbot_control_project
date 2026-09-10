#!/usr/bin/env python3
"""Capture an X11 window to PNG, for verifiable GUI evidence.

The desktop session is Wayland, but Qt (RViz, Gazebo GUI) ignores
``XDG_SESSION_TYPE=wayland`` here and creates X11/XWayland windows, so the
windows are reachable through ``DISPLAY``.  ``xwd -root`` does not work under
XWayland (BadMatch), but capturing a specific window id does.

The window is located by a title substring using ``xwininfo -root -tree``, then
captured with ``xwd`` and decoded in-process: Pillow cannot read the XWD format,
and no netpbm/ImageMagick converter is installed, so the small XWD header is
parsed directly.

Usage:
  capture_window.py --title RViz --out rviz.png
  capture_window.py --list                 # show candidate windows
"""

from __future__ import annotations

import argparse
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image


def list_windows(display: str) -> list[tuple[str, str, str]]:
    """Return (window_id, title, geometry) for every mapped top-level window."""
    out = subprocess.run(
        ["xwininfo", "-root", "-tree", "-display", display],
        capture_output=True, text=True, timeout=20,
    ).stdout
    windows = []
    for line in out.splitlines():
        stripped = line.strip()
        if not stripped.startswith("0x") or ":" not in stripped:
            continue
        parts = stripped.split(None, 1)
        window_id = parts[0]
        remainder = parts[1] if len(parts) > 1 else ""
        title = ""
        if remainder.startswith('"'):
            end = remainder.find('"', 1)
            title = remainder[1:end] if end > 0 else ""
            remainder = remainder[end + 1:]
        windows.append((window_id, title, remainder.strip()))
    return windows


def find_window(display: str, title: str, geometry_filter: str = "") -> str:
    for window_id, window_title, geometry in list_windows(display):
        if title.lower() in window_title.lower():
            if geometry_filter and geometry_filter not in geometry:
                continue
            return window_id
    raise SystemExit(f"no window whose title contains {title!r} on {display}")


def decode_xwd(path: Path) -> Image.Image:
    raw = path.read_bytes()
    header = struct.unpack(">25I", raw[:100])
    (header_size, _version, _format, _depth, width, height, _xoffset, byte_order,
     _bitmap_unit, _bitmap_bit_order, _bitmap_pad, _bits_per_pixel, bytes_per_line,
     _visual_class, red_mask, green_mask, blue_mask, _bits_per_rgb,
     _colormap_entries, ncolors, *_rest) = header
    offset = header_size + ncolors * 12
    buffer = raw[offset:offset + bytes_per_line * height]
    dtype = "<u4" if byte_order == 0 else ">u4"  # 0 == LSBFirst for the pixels
    pixels = np.frombuffer(buffer, dtype=dtype, count=width * height).reshape(height, width)

    def channel(mask: int) -> np.ndarray:
        if mask == 0:
            return np.zeros_like(pixels, dtype=np.uint8)
        shift = (mask & -mask).bit_length() - 1
        scaled = mask >> shift
        return (((pixels >> shift) & scaled) * 255 // scaled).astype(np.uint8)

    rgb = np.dstack([channel(red_mask), channel(green_mask), channel(blue_mask)])
    return Image.fromarray(rgb, "RGB")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--title", default="", help="window title substring")
    parser.add_argument("--out", default="", help="output PNG path")
    parser.add_argument("--display", default=":0")
    parser.add_argument("--list", action="store_true", help="list candidate windows")
    args = parser.parse_args()

    if args.list or not args.title:
        for window_id, title, geometry in list_windows(args.display):
            print(f"{window_id:>12}  {geometry:<28} {title}")
        return 0 if args.list else 2

    window_id = find_window(args.display, args.title)
    out = Path(args.out).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    xwd_path = out.with_suffix(".xwd")
    subprocess.run(
        ["xwd", "-id", window_id, "-display", args.display, "-silent", "-out", str(xwd_path)],
        check=True, timeout=60,
    )
    image = decode_xwd(xwd_path)
    image.save(out)
    print(f"[capture_window] {args.title!r} ({window_id}) -> {out} ({image.width}x{image.height})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
