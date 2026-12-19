# Latest distance-based shooter

**Temporary fixed-RPM mode:** Distance compensation is disabled. TeleOp and autonomous use **0.495 (2970 RPM)** everywhere; TeleOp Back + LB/LT adjusts the target by **0.005** per press. Encoder PIDF and battery compensation remain enabled. Shooter readiness no longer depends on odometry; auto-aim/navigation still do. Automatic on-Hub logs are documented in [log collection](SHOOTER_LOG_COLLECTION.md). Distance-mode descriptions below explain retained code and do not describe active RPM selection.

Current local integration: one active TeleOp, **Biobuzz-Quantum Storm Tele-Op**; FTC Dashboard is disabled and saved calibration files are not loaded. TeleOp INIT uses **(-59, 21, -90°)**. Team 1/Team 2 autonomous entries remain. See [local integration and controls](LOCAL_INTEGRATION.md).

Select **Biobuzz-Quantum Storm Tele-Op**. This entry consolidates automatic distance targeting, FTCLib PIDF RPM feedback, battery compensation, relative driver trim and Y rear-hive aiming. It sends `setPower()` in `RUN_WITHOUT_ENCODER` while still reading the encoder. See [PIDF and aiming details](SHOOTER_PIDF_TEST.md).

The unregistered legacy implementation retains the previous table/SDK `setVelocity()` behavior. The separate **Auto-Shooter-Power** entry has been removed. Autonomous also uses the shared distance target and PIDF/battery power control, using the same editable table; see [autonomous shooter control](AUTONOMOUS_SHOOTER_CONTROL.md).

## Field coordinates and initialization

Coordinates are robot-center positions in inches, with `(0, 0)` at field center and bounds `[-72, 72]` on each axis. This mode does not inherit a previous autonomous pose.

| Robot quadrant | Closest hive back center |
| --- | --- |
| X < 0, Y < 0 | (-12.75, -6) |
| X >= 0, Y < 0 | (12.75, -6) |
| X < 0, Y >= 0 | (-12.75, 6) |
| X >= 0, Y >= 0 | (12.75, 6) |

The hive shares the robot center's quadrant; axis ties select the positive side. This is the nearest of the four symmetric hive centers measured from the robot center. Selection is updated each loop. The code assumes the selected hive is tilted up and ready; it does not detect tilt.

1. Place the robot at the selected parking reference. Default is **(-59, 21, -90 degrees)**, following PR #53.
2. Press INIT. Gamepad 1 D-pad LEFT/RIGHT chooses the X sign; DOWN/UP chooses the Y sign. Parking reference magnitudes are 59/21 inches and heading stays -90 degrees.
3. Keep still while Pinpoint calibrates, then START. Shooter/feed stay OFF during INIT.
4. Gamepad 1 Y resets X/Y at the known corner `(±59, ±63)` for the selected quadrant and preserves measured heading. It is a physical-reference reset, not automatic localization.

INIT assigns a known field pose; it cannot discover an arbitrary start or inherit the autonomous pose automatically. Reinitialize only at the selected reference.

## Distance, table and default calibration

The measured ball exit is 3.4 inches inside the rear edge of the 17.5-inch robot, giving a **5.35-inch rear offset**. For robot center `(x, y)`, front heading `h` (radians, counterclockwise from +X), and hive `(hx, hy)`:

```
shooterX = x - 5.35 * cos(h)
shooterY = y - 5.35 * sin(h)
distance = hypot(hx - shooterX, hy - shooterY)
```

At the original wall-shot reference `(-12.75, -63.25, -90 degrees)`, the exit is `(-12.75, -57.90)` and the horizontal distance to `(-12.75, -6)` is **51.90 inches**. Its mirrored wall-shot references have that distance. At the current TeleOp parking start `(-59, 21, -90 degrees)`, distance is **50.53 inches**; both it and the original wall shot fall in the 50–55-inch 0.495 plateau. Pinpoint headings are converted from degrees to radians before this calculation. Distance uses the actual rear exit while turning; when aimed it simplifies to robot-center distance minus 5.35 inches.

The latest TeleOp and autonomous share the compiled table in `Dashboard/ShooterRpmTable.java`: eleven RPM multiplier entries from **30 through 80 inches in 5-inch steps**. FTCLib cubic interpolation passes through every entered point and provides a continuous slope between points. Distances outside the range clamp to the nearest endpoint; no extrapolation is used.

```
baseMultiplier = cubicTable(distance)
finalMultiplier = clamp(baseMultiplier + driverTrim, 0, 1)
targetRPM = 6000 * finalMultiplier
```

The table is authoritative: there is no hidden reference bias or autonomous RPM offset. Initial 50/55-inch entries are both **0.495**, so the initial TeleOp 51.90-inch and autonomous 51.55-inch starts request 2970 RPM. Changing those source values and rebuilding changes the starting target too. The remaining defaults are sampled from the previous calibrated curve, not newly measured shots. Our fixed hood remains approximately 70 degrees; physical calibration is still required.

The unregistered legacy implementation retains the legacy 24/30/40/47/50/60/70/80-inch RPM table and 24.1–79.9-inch clamps. That table originated in Stealth Robotics' [ShotCalculator.java at commit 7259c01](https://github.com/Stealth-Robotics/AutonomousPrime2026/blob/7259c012a7725d9c79e0abc5648350a549c068e2/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/ShotCalculator.java), with subsequent team changes. The root `LICENSE` retains its FIRST notice.

## Controls and compensation

Gamepad 2 **A** starts the shooter; **B** stops it and cancels aiming. **Y** turns the rear shooter toward the selected hive without starting the shooter. A/Y held across INIT/START must be released before a new request.

Hold **Back**, then tap **LB** to add **+0.005 / +30 RPM** of trim or **LT** past halfway to add **-0.005 / -30 RPM**. For example, at the default pose: zero trim gives 0.495; one LB gives 0.500; two give 0.505. Moving preserves the trim on top of the newly calculated distance target. B/A stops/restarts and fault recovery preserve it; a new INIT resets it. Trim storage is bounded to +/-1.0; the final target is clamped to 0–6000 RPM.

Shoulders act once per fresh press, including after being held through START. Back must be held when the shoulder is pressed; pressing Back after an already-held shoulder does not step. Simultaneous LB/LT cancels, and START suppresses adjustments. Trim never starts a stopped shooter.

The final requested RPM enters the same feedback loop:

```
currentRPM = motor.getVelocity(DEGREES) / 6
power = PIDF.calculate(currentRPM, targetRPM)
power *= 12 / batteryVoltage
motor.setPower(clamp(power, 0, 1))
```

Trim changes the RPM setpoint, not motor output after regulation. Bounded integral correction remains enabled. Battery voltage changes the power needed to reach the requested RPM, not the desired RPM itself.

Invalid Pinpoint samples and nonfinite/out-of-field poses hold the last accepted shooter distance, without a timeout, while RPM feedback, battery compensation and driver trim continue. Fresh valid odometry automatically resumes live distance updates. Before the first valid pose, shooting is blocked; INIT clears the held pose. Auto-aim still cancels on invalid odometry. PIDF/RPM/voltage faults stop shooter/feed and require a fresh A after recovery. Existing drive, intake, flower, pulsed feed and D-pad release guards remain. Feed requires shooter ON at a nonzero target and a valid solution/controller, and pauses during aiming. There is no measured-RPM-at-speed feeding interlock.

Telemetry shows pose, selected hive, actual/lookup distance, base RPM/multiplier, driver trim, final trimmed target, measured RPM, battery voltage and PIDF/applied power. STOP and exceptions in the control loop zero motor power and stop the other mechanisms.

## Verification

`AutoShooterTargetChecks` covers default calibration, mirrored starts and A/B/C, continuous table targeting, trim persistence/bounds/reset and invalid poses. `ShooterTeleOpTargetChecks` covers actual gamepad/target/output hooks, PIDF/battery wiring and menu names. `TableShooterCalibrationChecks` covers the current team table, cubic interpolation, endpoint clamps, headings, quadrants and field sweep. The Android build and PIDF, aiming, spindexer and SDK velocity checks validate the combined implementation. Physical landing accuracy and gain tuning still require robot testing.
