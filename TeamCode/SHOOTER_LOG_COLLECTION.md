# Automatic robot logging and later collection

Install the latest local build once. No laptop, Python process, Wi-Fi connection to a laptop, or internet is needed during the test.

## What is saved on the Control Hub

The enabled Quantum Storm TeleOp and Team One/Two/Backup autonomous entries automatically open a diagnostic session during INIT. They sample about five times per second, with extra samples for discrete state changes. Files live in:

`/sdcard/FIRST/quantumstorm-logs/qs-*.log`

Records include:

- Session ID, wall-clock time, monotonic elapsed time, INIT/RUN/STOP, app version/install timestamp, PIDF configuration and fixed/distance target mode.
- Selected multiplier, TeleOp manual trim, target/measured RPM, RPM error, voltage, raw/compensated/applied power, integral contribution, controller faults and sensor age. At logging cadence, stopped shooters get fresh RPM/voltage samples without running PIDF or commanding motors.
- Odometry X/Y/heading, validity/status, auto-aim target/error/turn power, and maximum observed loop interval since the previous sample. Distance/hive fields are available only when distance targeting is enabled.
- TeleOp gamepad buttons/sticks/triggers, wheel commands, shooter ON/OFF, intake, feeder and flower arm, plus trim and corner-reset events.
- Autonomous state, route destination, drive requests, feed pulses/forced pulses, detected launches, RPM dips, camera status/age/pipeline/tags, inventory counts and errors.

At the first supported INIT after the Robot Controller app starts, a separate background reader also starts `/system/bin/logcat -b all -v threadtime`. It captures the existing buffers and continues between OpModes for the rest of the app process lifetime, saving to:

`/sdcard/FIRST/quantumstorm-logs/system/system-*.log`

This includes Android/system/I2C/exception messages available to the app, not just our telemetry. Android permissions may expose additional privileged buffers to ADB that the Robot Controller app cannot read. The collector still requests all ADB buffers and device/package metadata when connected. Logcat capture failures are visible in Driver Station's **Saved system logs** field.

## Retention

- Our diagnostics: up to **20 files × 5 MiB = 100 MiB**, shared across all sessions/modes. A new session starts a new file; long sessions split into multiple files.
- Our system logs: up to **25 files × 4 MiB = 100 MiB**, shared across app restarts.
- FTC SDK logs remain separate: SDK 12.0 uses **one current 4 MiB file plus four rotated files**, approximately 20 MiB total.

The oldest files in our own logging directories rotate automatically. Retention is based on file count/size, not a guaranteed number of hours or runs. Many short INIT sessions can exhaust the 20-file history before reaching 100 MiB. Collect logs after important tests.

Disk writes run on background threads. A bounded 256-record queue prevents disk delays from waiting on the driving loop; any dropped records and disk errors appear in telemetry/log metadata. Diagnostics flush approximately once per second and drain on normal STOP. An abrupt power loss can lose recent buffered data; files are not a power-loss-proof recorder. System capture flushes each received chunk. Existing saved files survive ordinary app restarts/reboots until rotated.

## Download after the test

Run from the repository root, then connect the laptop to robot Wi-Fi (or connect USB):

```sh
python3 tools/collect_control_hub_logs.py --live-seconds 0
```

The script waits up to three minutes for a Control Hub, ignoring emulators. It captures current ADB metadata/buffers, pulls the SDK Robot Controller logs, and downloads our saved diagnostics/system logs (up to about 200 MiB). It never clears logs, installs an app, resets the robot, or commands motors.

The result is a unique `/tmp/ftc-control-hub-...` folder. Reconnect to internet and provide that folder path. Start with:

- `summary.txt`: capture overview and recent structured records.
- `shooter-and-odometry.log`: filtered errors and diagnostic records.
- `saved-diagnostics/qs-*.log`: per-session robot data, including tests that happened before the laptop connected.
- `saved-diagnostics/system/*.log`: complete saved logcat stream.
- `robot-logs/`: SDK rotating logs.
- `capture-errors.txt`: failed downloads/reads, if any.

To also stream new ADB logs while testing:

```sh
python3 tools/collect_control_hub_logs.py --live-seconds 120
```

The default without options still records 60 seconds live. The script does not upload any files.

## Format notes

`source=fixed` means the default **0.495 plus manual trim**, independent of position. Voltage compensation changes applied power, not target RPM. Autonomous has no driver trim. `source=compiled` identifies the optional distance-table mode, currently disabled.

Gamepad button masks are hexadecimal. Bits 0–15 are: A, B, X, Y, Back, Start, LB, RB, D-up, D-down, D-left, D-right, left-stick button, right-stick button, LT > 0.5, RT > 0.5. Analog values are logged separately. Autonomous `tags` entries are `id:tx:ty:heightInches`, separated by semicolons.

Wall-clock time can change when the Driver Station synchronizes the Hub. Use session ID and monotonic `elapsed` to order a session. `sensorAgeMs` describes the shooter reading's age; unavailable readings are NaN. `dropped` counts bounded-queue overflow. No record means no evidence; logging failures must not be interpreted as a healthy robot.

## Local verification

Android build and desktop controller/recording checks run without operating hardware. Collector checks use fake ADB:

```sh
python3 tools/test_collect_control_hub_logs.py
```

On-robot file permissions, full logcat-buffer visibility and performance still require installation and a physical test.
