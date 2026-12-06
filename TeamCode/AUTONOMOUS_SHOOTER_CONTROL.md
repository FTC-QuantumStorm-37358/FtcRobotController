# Autonomous shooter control

**Temporary fixed-RPM mode:** Distance compensation is disabled. TeleOp and autonomous use **0.495 (2970 RPM)** everywhere; TeleOp Back + LB/LT adjusts the target by **0.005** per press. Encoder PIDF and battery compensation remain enabled. Shooter readiness no longer depends on odometry; auto-aim/navigation still do. Automatic on-Hub logs are documented in [log collection](SHOOTER_LOG_COLLECTION.md). Distance-mode descriptions below explain retained code and do not describe active RPM selection.

Current local integration: one active TeleOp, **Biobuzz-Quantum Storm Tele-Op**; FTC Dashboard is disabled and saved calibration files are not loaded. TeleOp INIT uses **(-59, 21, -90°)**. Team 1/Team 2 autonomous entries remain. See [local integration and controls](LOCAL_INTEGRATION.md).

Team One, Team Two, the Team One backup, and the generic FTC autonomous adapter now use the same **FTCLib PIDF encoder-RPM feedback and battery-compensated motor power** as the latest TeleOp. Autonomous selects the target from distance to the same-quadrant hive each shooting loop. There is no gamepad trim in autonomous.

## Default target and geometry

The normal autonomous reference is `FieldLayout.hive[0]`: robot center **(-12.75, -62.9 inches), front heading -90 degrees**. The rear ball exit is 5.35 inches behind robot center, so its distance to hive center (-12.75, -6) is **51.55 inches**. Team Two starts at its opposite wall shot, with the same distance. With the seeded table, both alliances and all mirrored quadrants receive **0.495 × 6000 = 2970 RPM** at this reference distance.

TeleOp retains its separate (-12.75, -63.25, -90 degrees) reference and 51.90-inch distance. The seeded 50/55-inch plateau covers both starts without moving any autonomous start or waypoint. Source calibration edits to those entries change both starting targets.

`AutonomousShooter` uses the shared `AutoShooterTarget` with the autonomous reference. For heading h in radians and the selected hive (hx, hy):

```
shooterX = robotX - 5.35 * cos(h)
shooterY = robotY - 5.35 * sin(h)
distance = hypot(hx - shooterX, hy - shooterY)
targetRPM = 6000 * cubicMultiplierTable(distance)
```

The default fallback multiplier is **0.495**. It applies only before any usable pose has been accepted; valid poses use the compiled table directly. Zero configuration disables the shooter. There is no reference bias or autonomous RPM offset. The hive is (±12.75, ±6) in the robot center's quadrant, with positive-side axis ties. Autonomous's canonical role coordinates may be rotated 180 degrees from the physical alliance field frame; symmetric mirrored hives preserve this distance calculation.

The compiled 30–80-inch table, FTCLib cubic interpolation and rear offset are shared with the latest TeleOp. See [Dashboard editing and persistence](DASHBOARD_SHOOTER_TABLE.md). This does not estimate ball slip, change the fixed hood, or guarantee a successful shot.

## Feedback loop and feeding

Both hardware adapters use `Mechanisms/Shooter`, which holds one `ShooterPidfControl` instance across updates:

```
currentRPM = motor.getVelocity(DEGREES) / 6
rawPower = PIDF.calculate(currentRPM, targetRPM)
compensatedPower = rawPower * 12 / batteryVoltage
motor.setPower(clamp(compensatedPower, 0, 1))
```

The controller runs on every active output loop, including when the requested RPM stays constant. It reads the current battery voltage each loop. `RUN_WITHOUT_ENCODER` disables the Hub's competing velocity regulator while retaining encoder measurements. The confirmed shooter profile is 28 counts/revolution, 1:1, 6000 RPM. Gains and bounded integral correction are shared with the latest TeleOp; no new gains or blocking spin-up waits are added.

The autonomous state machine still decides whether shooting is authorized and retains its existing aim/tag/inventory checks, timed spin-up, feed windows, spindexer pulse/gap, route, parking and STOP behavior. Invalid RPM, battery, target or computed output commands **zero shooter and feeder power**; exceptions during controller updates attempt both stops. A later healthy loop may resume output if the routine still authorizes shooting. Existing time-based feed attempts continue to use their original timing; a controller fault does not guarantee completion or retry of all balls. The normal autonomous mechanism retains master’s RPM-readiness dwell, bounded feed wait, end-of-batch forcing, launch detection and parking cutoff.

The shooter target adapter holds the last valid distance when the supplied pose is missing, nonfinite or out of field. It uses the configured fallback multiplier only before receiving any valid pose. Fresh poses resume live distance targeting; RPM/voltage feedback continue during a hold. Existing autonomous motion, aim, shot authorization and STOP gates still apply.

INIT, STOP and zero target command zero motor power and clear PIDF accumulation. Autonomous never sends `setVelocity()` commands. Its legacy `RobotIO.Outputs.shooterPower` field still carries an RPM multiplier, not motor power.

## Telemetry and verification

Autonomous shows target/actual RPM, PIDF sampled RPM, controller state, battery voltage, raw/compensated/applied power, and integral correction. Normal QuantumStorm entries also show fresh shooter-to-hive distance, lookup distance and selected hive. Multiplier displays use three decimals so 0.495 is visible. Shot history records actual feeder pulses, not pulses blocked by a PIDF fault.

`AutonomousShooterChecks` exercises both alliances and Team One, Team Two, backup follow-up and generic routine target paths, including default 2970 RPM, moving targets, spin-up/permission gates, compiled-table updates, stationary fallback and STOP. `ShooterPowerChecks` runs the production mechanism and FTCLib controller against instrumented hardware interfaces, checking continuous encoder/voltage updates, feedback response, feed suppression on faults, sensor exceptions, INIT/STOP and rejection of every `setVelocity()` call. Shared PIDF steady-state, TeleOp target/trim, distance, aiming, spindexer and retained old-TeleOp velocity checks cover regression behavior.

See [Dashboard validation](DASHBOARD_SHOOTER_TABLE.md#validation) for the combined build and regression results. No robot deployment or physical shot/gain tuning was performed.
