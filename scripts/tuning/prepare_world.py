#!/usr/bin/env python3
"""Create a chassis-tuning copy of the WPR world with GPU sensor rendering off.

Why this exists
---------------
On this machine the Gazebo server aborts while the ``Sensors`` system
initialises the ogre2 render engine for the robot's GPU sensors
(``LDR06`` gpu_lidar and the ``CAM02`` overhead camera)::

    [Err] [Ogre2RenderEngine.cc:993] Unable to create the rendering window:
        OGRE EXCEPTION(3:RenderingAPIException): Invalid parentWindowHandle
        (wrong server or screen) in GLXWindow::create
    ...
    [Err] [Ogre2RenderEngine.cc:919] Failed to create dummy render window.
    Segmentation fault (Address not mapped to object [0x220])

The crash happens while ``initialiseAllResourceGroups()`` builds ogre
datablocks after the failed window creation, so the whole simulation (and with
it ros2_control) dies within a second of spawn.  Reproduced both with and
without the NVIDIA/PRIME offload environment and with the GUI both on and off.

The chassis tuning chain does not consume any GPU sensor:

* ``/scan`` is produced by ``map_lidar`` (a raycast of the saved map), and the
  native lidar is already isolated to ``/scan_gazebo`` by the main launch;
* the cameras are not used by base control, odometry or navigation.

So the chassis experiments run against a copy of the world that keeps every
model, pose, collision, physics setting and plugin **except** the
``ignition-gazebo-sensors-system`` plugin.  The robot model itself is unchanged,
so masses, inertias and the collision envelope stay identical.  GPU sensor
rendering is therefore explicitly reported as *not verified* in this run.

The source world is never modified (it also lives outside the writable
workspace).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

SENSORS_PLUGIN_RE = re.compile(
    r"[ \t]*<plugin\b[^>]*filename=\"ignition-gazebo-sensors-system\"[^>]*>"
    r".*?</plugin>[ \t]*\r?\n?",
    re.DOTALL,
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", help="source .world file (left untouched)")
    parser.add_argument("output", help="path of the chassis-tuning copy to write")
    parser.add_argument(
        "--manifest",
        default="",
        help="optional JSON manifest path recording hashes and the delta",
    )
    args = parser.parse_args(argv)

    source = Path(args.source).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()
    if not source.is_file():
        print(f"source world not found: {source}", file=sys.stderr)
        return 2

    text = source.read_text(encoding="utf-8")
    matches = SENSORS_PLUGIN_RE.findall(text)
    if not matches:
        print(
            "WARNING: no ignition-gazebo-sensors-system plugin found; "
            "the output is byte-identical to the source",
            file=sys.stderr,
        )
    stripped = SENSORS_PLUGIN_RE.sub("", text)

    world_name = None
    match = re.search(r"<world\b[^>]*\bname=\"([^\"]+)\"", stripped)
    if match:
        world_name = match.group(1)

    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(stripped, encoding="utf-8")

    removed = matches[0].strip() if matches else ""
    manifest = {
        "source_world": str(source),
        "source_sha256": sha256(source),
        "output_world": str(output),
        "output_sha256": sha256(output),
        "world_name": world_name,
        "removed_plugins": ["ignition-gazebo-sensors-system"],
        "removed_block": removed,
        "reason": (
            "ogre2 render-engine init for the robot GPU sensors segfaults the "
            "Gazebo server on this machine; the chassis tuning chain uses "
            "map_lidar instead of the native lidar and no camera data."
        ),
    }
    if args.manifest:
        manifest_path = Path(args.manifest).expanduser().resolve()
        manifest_path.parent.mkdir(parents=True, exist_ok=True)
        manifest_path.write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    print(json.dumps(manifest, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
