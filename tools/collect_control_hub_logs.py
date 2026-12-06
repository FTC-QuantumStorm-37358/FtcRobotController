#!/usr/bin/env python3
"""Read-only Control Hub log collector. Works offline; never starts/stops an OpMode or clears logs."""
import argparse
import datetime as dt
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

PACKAGE = "com.qualcomm.ftcrobotcontroller"
DEFAULT_HOST = "192.168.43.1:5555"


def run_adb(adb, args, timeout=10):
    try:
        result = subprocess.run([adb, *args], capture_output=True, text=True,
                                errors="replace", timeout=timeout)
        return result.returncode, result.stdout, result.stderr
    except subprocess.TimeoutExpired:
        return 124, "", "ADB command timed out: " + " ".join(args)


def find_adb(requested):
    candidates = [requested, shutil.which("adb"),
                  str(Path.home() / "Library/Android/sdk/platform-tools/adb")]
    for name in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        if os.environ.get(name):
            candidates.append(str(Path(os.environ[name]) / "platform-tools/adb"))
    for candidate in candidates:
        if candidate and Path(candidate).is_file() and os.access(candidate, os.X_OK):
            return str(Path(candidate).resolve())
    raise RuntimeError("ADB not found. Pass --adb /path/to/platform-tools/adb.")


def choose_hub(devices, requested, host):
    available = []
    for row in devices.splitlines():
        fields = row.split()
        if len(fields) < 2 or fields[1] != "device":
            continue
        serial = fields[0]
        if requested:
            if serial == requested:
                return serial
        elif not serial.startswith("emulator-") and (
                serial == host or "control_hub" in row.lower() or "ch_v1_box" in row.lower()):
            available.append(serial)
    # Prefer the robot USB connection if both USB and Wi-Fi are present.
    usb = [s for s in available if s != host]
    if len(usb) == 1:
        return usb[0]
    if len(available) == 1:
        return available[0]
    if len(available) > 1:
        raise RuntimeError("Multiple Control Hubs detected; specify --serial SERIAL.")
    return None


def wait_for_hub(adb, args):
    deadline = time.monotonic() + args.wait_seconds
    print("Waiting for Control Hub USB or Wi-Fi. Internet/Codex is not needed.", flush=True)
    while True:
        _, devices, _ = run_adb(adb, ["devices", "-l"], timeout=5)
        serial = choose_hub(devices, args.serial, args.host)
        if serial:
            return serial
        if time.monotonic() >= deadline:
            raise RuntimeError("No online Control Hub. Check robot power, Wi-Fi/USB, then rerun.\n" + devices)
        # No kill-server/reboot/reset: reconnect only the explicitly selected robot address.
        if not args.usb_only and (not args.serial or args.serial == args.host):
            run_adb(adb, ["connect", args.host], timeout=4)
        time.sleep(min(2, max(0, deadline - time.monotonic())))


def capture(adb, serial, directory, args):
    errors = []
    def collect(name, command, timeout=15):
        rc, stdout, stderr = run_adb(adb, ["-s", serial, *command], timeout)
        (directory / name).write_text(stdout, encoding="utf-8")
        if rc:
            errors.append(f"{name}: exit {rc}: {stderr.strip()}")
        return rc, stdout

    rc, package = collect("app-path.txt", ["shell", "pm", "path", PACKAGE])
    if rc or "package:" not in package:
        raise RuntimeError("Selected device does not expose the FTC Robot Controller app. Check --serial.")
    collect("device-date.txt", ["shell", "date"])
    collect("device-model.txt", ["shell", "getprop", "ro.product.model"])
    collect("logcat-buffer-sizes.txt", ["logcat", "-b", "all", "-g"])
    collect("app-metadata.txt", ["shell", "dumpsys", "package", PACKAGE])
    collect("logcat-before.log", ["logcat", "-b", "all", "-d", "-v", "threadtime"], 30)
    if args.live_seconds:
        print(f"Recording for {args.live_seconds:g} seconds. Reproduce the issue if needed; this script commands no motors.", flush=True)
        with (directory / "logcat-live.log").open("wb") as out, (directory / "logcat-live-errors.txt").open("wb") as err:
            process = subprocess.Popen([adb, "-s", serial, "logcat", "-b", "all", "-v", "threadtime"], stdout=out, stderr=err)
            try:
                process.wait(timeout=args.live_seconds)
                errors.append(f"Live logcat ended early (exit {process.returncode}); device may have disconnected.")
            except subprocess.TimeoutExpired:
                pass
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
    # FTC's rotated persistent logs can retain events already evicted from logcat.
    listing = "ls -t /sdcard/*[Rr]obot[Cc]ontroller* /sdcard/FIRST/*[Rr]obot[Cc]ontroller* 2>/dev/null; true"
    _, files = collect("robot-log-files.txt", ["shell", listing])
    remote_dir = directory / "robot-logs"
    remote_dir.mkdir()
    candidates = [p.strip() for p in files.splitlines() if p.startswith("/sdcard/")]
    for i, remote in enumerate(candidates[:8]):
        local = remote_dir / f"{i:02d}-{Path(remote).name}"
        rc, _, stderr = run_adb(adb, ["-s", serial, "pull", remote, str(local)], 30)
        if rc:
            errors.append(f"pull {remote}: {stderr.strip()}")
    _, available = collect("saved-diagnostics-status.txt", ["shell",
        "if [ -d /sdcard/FIRST/quantumstorm-logs ]; then echo PRESENT; else echo ABSENT; fi"])
    if "PRESENT" in available:
        print("Downloading saved robot diagnostics and system logs (up to about 200 MB)...", flush=True)
        rc, _, stderr = run_adb(adb, ["-s", serial, "pull", "/sdcard/FIRST/quantumstorm-logs",
                                     str(directory / "saved-diagnostics")], 180)
        if rc:
            errors.append("pull saved diagnostics: " + stderr.strip())
    (directory / "capture-errors.txt").write_text("\n".join(errors), encoding="utf-8")
    return errors


def summarize(directory):
    relevant, seen, diagnostics = [], set(), []
    files = [directory / "logcat-before.log", directory / "logcat-live.log"]
    files += sorted((directory / "robot-logs").glob("*"))
    saved = sorted((directory / "saved-diagnostics").glob("qs-*.log"))
    files += saved
    files += sorted((directory / "saved-diagnostics" / "system").glob("*.log"))
    pattern = re.compile(r"ShooterDiag|RobotDiag|BioBuzzAuto|I2C_TIMEOUT|cbExpected=|odometry_1|FAULT_BAD_READ|FATAL EXCEPTION")
    for file in files:
        if not file.is_file():
            continue
        # Stream large system histories instead of loading every Android log line into memory.
        with file.open(encoding="utf-8", errors="replace") as stream:
            for raw in stream:
                line = raw.rstrip("\r\n")
                if not pattern.search(line) or line in seen:
                    continue
                seen.add(line)
                relevant.append(line)
                # Prefer complete per-session records over duplicate logcat copies when available.
                if "ShooterDiag" in line and (not saved or file in saved):
                    diagnostics.append(line)
    (directory / "shooter-and-odometry.log").write_text("\n".join(relevant) + "\n", encoding="utf-8")
    summary = [f"Captured at laptop time {dt.datetime.now().astimezone().isoformat()}",
               f"Folder: {directory}",
               f"Shooter diagnostic lines: {len(diagnostics)}",
               f"I2C timeout log lines (not unique faults): {sum('I2C_TIMEOUT' in s for s in relevant)}",
               f"Saved diagnostic files: {len(saved)}",
               "Voltage compensation scales applied motor power; it does not change target multiplier."]
    if diagnostics:
        summary += ["", "Last 12 diagnostic lines in collected log order:", *diagnostics[-12:]]
    else:
        summary += ["", "No ShooterDiag records found. The installed build may lack diagnostics, or no supported OpMode ran.",
                    "Install the latest diagnostic build, then INIT/run TeleOp or autonomous before collecting again.",
                    "Hardware/I2C errors are still available in shooter-and-odometry.log."]
    text = "\n".join(summary) + "\n"
    (directory / "summary.txt").write_text(text, encoding="utf-8")
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adb", help="ADB executable; auto-detected on macOS")
    parser.add_argument("--serial", help="Explicit ADB serial; emulators are ignored by default")
    parser.add_argument("--host", default=DEFAULT_HOST, help="Control Hub Wi-Fi address (default: %(default)s)")
    parser.add_argument("--usb-only", action="store_true", help="Do not try Wi-Fi connections")
    parser.add_argument("--wait-seconds", type=float, default=180, help="Wait for Hub connection (default: %(default)s)")
    parser.add_argument("--live-seconds", type=float, default=60, help="Record new logs after dumping existing logs; 0 for snapshot only")
    parser.add_argument("--output", type=Path, help="New capture directory (must not exist)")
    args = parser.parse_args()
    if not all(0 <= n <= 3600 for n in (args.wait_seconds, args.live_seconds)):
        parser.error("Wait/live durations must be finite and between 0 and 3600 seconds.")
    directory = None
    try:
        adb = find_adb(args.adb)
        serial = wait_for_hub(adb, args)
        directory = (args.output or Path("/tmp") / ("ftc-control-hub-" + dt.datetime.now().strftime("%Y%m%d-%H%M%S-%f"))).resolve()
        directory.mkdir(parents=True, exist_ok=False)
        (directory / "capture.json").write_text(json.dumps({"serial": serial, "laptopTime": dt.datetime.now().astimezone().isoformat(),
                                                            "liveSeconds": args.live_seconds}, indent=2), encoding="utf-8")
        print(f"Connected: {serial}\nSaving to: {directory}", flush=True)
        errors = capture(adb, serial, directory, args)
        print(summarize(directory), flush=True)
        if errors:
            print("Some reads failed; see capture-errors.txt. Other collected files are retained.", file=sys.stderr)
        print("Finished. Reconnect laptop to internet and tell Codex this folder path.", flush=True)
        return 0 if (directory / "logcat-before.log").stat().st_size else 2
    except (RuntimeError, OSError) as error:
        print(str(error), file=sys.stderr)
        if directory:
            print(f"Partial capture retained at: {directory}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        if directory:
            print(summarize(directory), flush=True)
        print("Capture interrupted; collected files were kept.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
