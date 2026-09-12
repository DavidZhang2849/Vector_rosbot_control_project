#!/usr/bin/env python3
"""Comment-preserving editor for the YAML keys this tuning task changes.

Sub-commands
------------
show FILE PATH
    Print the current value and the exact source line for a dotted path.
set FILE PATH VALUE [--reason TEXT] [--log CHANGES.json] [--dry-run]
    Replace only the value token on that line, keeping indentation, comments,
    quoting style and the rest of the file byte-identical.  Every applied change
    is appended to a JSON change log with old value, new value, file and path.

Why not PyYAML
--------------
``yaml.safe_dump`` would drop every comment in ``controllers.yaml`` (the file
documents where each calibration number came from) and would reorder keys.  A
line-oriented edit keeps the reviewed file diff minimal and auditable.

Paths are indentation-aware, so an ambiguous short key such as
``wheel_radius`` can be addressed unambiguously as
``mecanum_drive_controller.ros__parameters.wheel_radius``.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

KEY_RE = re.compile(r"^(?P<indent>[ \t]*)(?P<key>[A-Za-z0-9_.\-/<>]+):(?P<rest>.*)$")


def iter_entries(text: str):
    """Yield (line_index, indent_width, path_tuple, key, rest_of_line)."""
    stack: list[tuple[int, str]] = []  # (indent, key)
    for index, line in enumerate(text.splitlines()):
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or stripped.startswith("---"):
            continue
        match = KEY_RE.match(line)
        if not match:
            continue
        indent = match.group("indent").replace("\t", "  ")
        width = len(indent)
        key = match.group("key")
        rest = match.group("rest")
        # A value-less key opens a mapping; a key with a value is a leaf.
        while stack and stack[-1][0] >= width:
            stack.pop()
        path = tuple(item[1] for item in stack) + (key,)
        yield index, width, path, key, rest
        if not rest.strip():
            stack.append((width, key))


def find_line(text: str, dotted: str) -> tuple[int, str, str]:
    wanted = tuple(dotted.split("."))
    matches = [entry for entry in iter_entries(text) if entry[2] == wanted]
    if not matches:
        # fall back to a suffix match and report ambiguity instead of guessing
        suffix = [entry for entry in iter_entries(text) if entry[2][-len(wanted):] == wanted]
        if len(suffix) == 1:
            matches = suffix
        elif len(suffix) > 1:
            raise SystemExit(
                f"path '{dotted}' is ambiguous; candidates:\n  "
                + "\n  ".join(".".join(entry[2]) for entry in suffix)
            )
        else:
            raise SystemExit(f"path '{dotted}' not found")
    if len(matches) > 1:
        raise SystemExit(
            f"path '{dotted}' matches several lines:\n  "
            + "\n  ".join(".".join(entry[2]) for entry in matches)
        )
    index, _width, path, _key, rest = matches[0]
    return index, ".".join(path), rest


def split_value(rest: str) -> tuple[str, str]:
    """Split '  # comment' from the value token, preserving the comment."""
    comment = ""
    value = rest
    hash_index = rest.find("#")
    if hash_index != -1:
        value = rest[:hash_index]
        comment = rest[hash_index:]
    return value, comment


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    show = sub.add_parser("show")
    show.add_argument("file")
    show.add_argument("path")

    setter = sub.add_parser("set")
    setter.add_argument("file")
    setter.add_argument("path")
    setter.add_argument("value")
    setter.add_argument("--reason", default="")
    setter.add_argument("--log", default="")
    setter.add_argument("--dry-run", action="store_true")

    args = parser.parse_args(argv)
    path = Path(args.file).expanduser()
    text = path.read_text(encoding="utf-8")

    if args.command == "show":
        index, full, rest = find_line(text, args.path)
        value, comment = split_value(rest)
        print(f"file:  {path}")
        print(f"path:  {full}")
        print(f"value: {value.strip()}")
        print(f"line {index + 1}: {text.splitlines()[index]}")
        return 0

    index, full, rest = find_line(text, args.path)
    old_value, _comment = split_value(rest)
    lines = text.splitlines(keepends=True)
    line = lines[index]
    newline = "\n" if line.endswith("\n") else ""

    # Rebuild the line as: indent + key + ':' + lead + value + trail + comment.
    # ``lead``/``trail`` are the whitespace around the old value token, so an
    # inline comment keeps the spaces that separate it from the value (dropping
    # them would turn "1.0  # note" into the plain scalar "1.0# note").
    match = KEY_RE.match(line.rstrip("\n"))
    head = f"{match.group('indent')}{match.group('key')}:"
    before, separator, after = rest.partition("#")
    lead = before[: len(before) - len(before.lstrip())]
    trail = before[len(before.rstrip()):]
    comment = f"#{after}" if separator else ""
    if comment and not trail:
        trail = " "  # keep at least one space before an inline comment
    lines[index] = f"{head}{lead}{args.value}{trail}{comment}{newline}"

    print(f"[param_edit] {path}")
    print(f"  path  : {full}")
    print(f"  old   : {old_value.strip()}")
    print(f"  new   : {args.value}")
    if args.dry_run:
        print("  (dry run, not written)")
        return 0

    path.write_text("".join(lines), encoding="utf-8")

    if args.log:
        log_path = Path(args.log).expanduser()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        history = []
        if log_path.is_file():
            try:
                history = json.loads(log_path.read_text(encoding="utf-8"))
            except json.JSONDecodeError:
                history = []
        history.append(
            {
                "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "file": str(path),
                "path": full,
                "old": old_value.strip(),
                "new": args.value,
                "reason": args.reason,
            }
        )
        log_path.write_text(json.dumps(history, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"  logged to {log_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
