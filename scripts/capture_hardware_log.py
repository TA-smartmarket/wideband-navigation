#!/usr/bin/env python3
"""Capture one physical Smart Trolley serial session without simulator data."""

from __future__ import annotations

import argparse
import json
import re
import sys
import hashlib
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
HARDWARE_LOGS = ROOT / "hardware_logs"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def safe_label(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", value.strip()).strip("_-")
    return cleaned[:48] or "hardware_run"


def make_session(label: str) -> Path:
    HARDWARE_LOGS.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = HARDWARE_LOGS / f"{stamp}_{safe_label(label)}"
    session = base
    suffix = 2
    while session.exists():
        session = HARDWARE_LOGS / f"{base.name}_{suffix:02d}"
        suffix += 1
    session.mkdir()
    return session


def decode_line(raw: bytes) -> tuple[str, dict[str, Any] | None]:
    text = raw.decode("utf-8", errors="replace").rstrip("\r\n")
    try:
        candidate = json.loads(text)
        json.dumps(candidate, allow_nan=False)
    except ValueError:
        return text, None
    return text, candidate if isinstance(candidate, dict) else None


def main() -> int:
    parser = argparse.ArgumentParser(description="Record ESP32 hardware serial output into an auditable session.")
    parser.add_argument("--port", required=True, help="serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--label", default="hardware_run", help="short experiment name")
    parser.add_argument("--experiment", type=Path, help="JSON experiment metadata (see docs/journal_experiments.md)")
    parser.add_argument("--command", action="append", default=[], help="line to send after the port opens; repeatable")
    args = parser.parse_args()
    experiment = {}
    if args.experiment:
        experiment = json.loads(args.experiment.read_text(encoding="utf-8"))
        if not isinstance(experiment, dict):
            parser.error("experiment metadata must be a JSON object")
        json.dumps(experiment, allow_nan=False)

    try:
        import serial  # type: ignore[import-not-found]
    except ImportError:
        print("pyserial is required: python -m pip install pyserial", file=sys.stderr)
        return 2

    session = make_session(args.label)
    manifest_path = session / "manifest.json"
    started = utc_now()
    manifest: dict[str, Any] = {
        "schema_version": 1,
        "kind": "smart_trolley_hardware_session",
        "started_at": started,
        "port": args.port,
        "baud": args.baud,
        "commands": args.command,
        "ended_at": None,
        "received_lines": 0,
        "json_packets": 0,
        "non_json_lines": 0,
        "experiment": experiment,
        "data_origin": experiment.get("data_origin", "unverified_serial"),
        "repository_files": {},
    }
    for name in ("config/map.json", "config/graph.json", "config/navigation.json", "platformio.ini"):
        data = (ROOT / name).read_bytes()
        target = session / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        manifest["repository_files"][name] = hashlib.sha256(data).hexdigest()
    for key, command in (("git_commit", ["git", "rev-parse", "HEAD"]),
                         ("git_status", ["git", "status", "--porcelain"])):
        try:
            manifest[key] = subprocess.check_output(command, cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            manifest[key] = None
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Recording hardware serial to {session}")

    try:
        with (
            serial.Serial(args.port, baudrate=args.baud, timeout=0.25, write_timeout=1) as device,
            (session / "raw_serial.log").open("wb") as raw_log,
            (session / "packets.jsonl").open("w", encoding="utf-8", newline="\n") as packets,
        ):
            for command in args.command:
                line = command.rstrip("\r\n") + "\n"
                device.write(line.encode("utf-8"))
                packets.write(json.dumps({"captured_at": utc_now(), "direction": "tx", "raw": command}) + "\n")
            device.flush()
            pending = bytearray()
            while True:
                incoming = device.readline()
                if not incoming:
                    continue
                raw_log.write(incoming)
                raw_log.flush()
                pending.extend(incoming)
                if not pending.endswith(b"\n"):
                    if len(pending) > 1048576:
                        raise ValueError("serial line exceeds 1 MiB; raw bytes preserved")
                    continue
                text, packet = decode_line(bytes(pending))
                pending.clear()
                entry: dict[str, Any] = {"captured_at": utc_now(), "captured_monotonic_ns": time.monotonic_ns(), "direction": "rx", "raw": text}
                if packet is not None:
                    entry["packet"] = packet
                    manifest["json_packets"] += 1
                else:
                    manifest["non_json_lines"] += 1
                manifest["received_lines"] += 1
                packets.write(json.dumps(entry, allow_nan=False) + "\n")
                packets.flush()
                encoding = sys.stdout.encoding or "utf-8"
                print(text.encode(encoding, errors="backslashreplace").decode(encoding))
    except KeyboardInterrupt:
        print("\nCapture stopped by operator.")
        return_code = 0
    except Exception as exc:  # Preserve a usable partial session on serial failures.
        print(f"Capture stopped: {exc}", file=sys.stderr)
        return_code = 1
    else:
        return_code = 0
    finally:
        manifest["ended_at"] = utc_now()
        manifest["capture_exit_code"] = return_code
        manifest["sha256"] = {}
        for name in ("raw_serial.log", "packets.jsonl"):
            path = session / name
            if path.exists():
                digest = hashlib.sha256()
                with path.open("rb") as handle:
                    for chunk in iter(lambda: handle.read(65536), b""):
                        digest.update(chunk)
                manifest["sha256"][name] = digest.hexdigest()
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        print(f"Session saved: {session}")
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
