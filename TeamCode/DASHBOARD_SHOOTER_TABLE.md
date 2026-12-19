# Shooter table: Dashboard disabled in the local integration

**Current behavior:** FTC Dashboard and distance compensation are disabled. TeleOp and autonomous use a fixed **0.495 / 2970 RPM** default, with manual ±0.005 TeleOp adjustment. The compiled table is retained for future use but does not select RPM. Saved calibration files are neither loaded nor written, and there is no Dashboard server. Encoder PIDF and battery compensation remain active.

The instructions below describe the earlier PR #50 implementation and are retained as reference only; they do not apply to this local build. See [current controls and integration](LOCAL_INTEGRATION.md).

The latest TeleOp (**Biobuzz-Quantum Storm Auto Power Control-latest 11/25**) and autonomous use one editable distance table. **Tele-Op-old** keeps its legacy table/SDK velocity behavior. FTC Dashboard 0.6.0 supplies the browser interface; FTCLib 2.1.1 supplies interpolation and PIDF.

## Editing on the robot

1. Build/install the Robot Controller app, connect the laptop to Control Hub Wi-Fi, then open **http://192.168.43.1:8080/dash**.
2. Select the latest TeleOp or autonomous and press INIT. This loads the saved table. Motor commands stay off during INIT; follow the existing known-pose initialization instructions.
3. Expand **ShooterRpmTable** in Dashboard's Configuration panel. Enter a ratio in `RATIO_30_IN`, `RATIO_35_IN`, …, `RATIO_80_IN`, and apply the edits with Dashboard's Save control.
4. Changes take effect on the next OpMode poll, during INIT or running. For shooting trials in TeleOp, START and press gamepad 2 A as usual. Watch the actual/target RPM, shooter-to-hive distance, battery voltage and applied power in telemetry.
5. Wait for **Dashboard shooter table: SAVED** before powering off. After valid edits stop arriving for 750 ms, a background thread saves them on the Control Hub. No disk writes block the motor-control loop.

The OpMode must be initialized/running to poll and persist edits. Open/INIT it before editing. Browser edits while no supported OpMode runs are not guaranteed to be saved. Editing does not start a stopped shooter. Changes while it is running immediately change its target.

Ratios must be finite numbers from 0 to 1. **0.495 means 2970 RPM**, not 49.5% motor power. Zero requests a stopped shooter at that lookup point. Each control loop compares encoder RPM with the target through PIDF, multiplies the calculated motor power by `12 / batteryVoltage`, and clamps the final `setPower` output. There is no hidden start-position bias or autonomous RPM subtraction.

Back+LB/LT still adds/subtracts 0.005 of temporary driver trim on top of the lookup ratio; it does not edit the table and resets on INIT. Autonomous has no driver trim.

After the first valid pose, odometry loss holds the last accepted shooter distance indefinitely. RPM feedback and voltage compensation continue; driver trim and Dashboard edits still apply at that held distance. Fresh odometry resumes live targeting automatically. TeleOp reports `Shooter distance source: HOLDING LAST DISTANCE`; auto-aim still cancels without a valid pose. INIT clears the saved pose, and RPM/battery faults still stop output. This assumes the robot has not changed distance during the outage; it does not repair the I2C connection.

## Interpolation and initial entries

FTCLib's piecewise cubic interpolation passes through every entered point, with continuous slope between segments. This is not a polynomial regression: a regression generally minimizes overall fitting error and need not pass through individual measurements. Below 30 inches/above 80 inches, the endpoint value is held. No extrapolation is applied.

Distance is measured in inches from the rotated rear shooter exit (5.35 inches behind robot center) to the back-center hive at `(±12.75, ±6)` in the robot's quadrant. Heading, coordinate conventions and hive selection are unchanged.

| Distance (in) | Initial multiplier |
| ---: | ---: |
| 30 | 0.511137989 |
| 35 | 0.521913257 |
| 40 | 0.527804656 |
| 45 | 0.532018530 |
| 50 | 0.495 |
| 55 | 0.495 |
| 60 | 0.500304656 |
| 65 | 0.526659257 |
| 70 | 0.561137989 |
| 75 | 0.572231739 |
| 80 | 0.577640176 |

These are seeds sampled from the previous calibrated curve, not eleven new experimental measurements. The 50/55 plateau deliberately preserves 0.495 at both the 51.90-inch TeleOp start and 51.55-inch autonomous shot. Saved edits replace these seeds and can change the starting target. The curve can be nonmonotonic; calibrate it for our fixed hood and balls.

## Persistence and copying into constants

The Control Hub file is **`/sdcard/FIRST/settings/shooter-rpm-table.json`**. It contains the schema version, fixed distances, full-precision ratios and a `javaDefaults` export. The application loads it once after a Robot Controller process restart when a supported OpMode initializes. Valid saved values override compiled defaults; restarting an OpMode does not discard current edits.

```sh
adb pull /sdcard/FIRST/settings/shooter-rpm-table.json
python3 -c 'import json; print(json.load(open("shooter-rpm-table.json"))["javaDefaults"])'
```

Copy the printed declarations into `quantumstorm/Dashboard/ShooterRpmTable.java` to make them repository defaults, then commit/build normally. Dashboard saves to the robot, not automatically to Git or Android Studio. To use new compiled defaults on a robot that already has a saved file, first back up and remove that file and restart the Robot Controller app.

Invalid input retains the whole last valid curve and reports the offending field. A malformed saved file is reported and left intact; compiled defaults remain active until corrected valid edits are made. Failed saves are reported instead of claiming SAVED. A later valid change retries saving. Writes use a synced temporary file and same-directory replacement so a failed write does not first delete the previous good calibration.

## Validation

Android `:TeamCode:assembleDebug` and 19 targeted desktop checks pass. Desktop checks cover exact cubic knots/endpoints, continuous slopes, live targets in TeleOp/autonomous, additive trim, legacy isolation, invalid input, restart/roundtrip/export, rapid edit ordering and failed-write preservation. PIDF/RPM/voltage, aiming, feed readiness/launch detection and recent Team One route regressions are also exercised.

Seven unrelated checks fail identically on unchanged master `a37c918`: `FeedCadenceChecks`, `TeamOnePollenChecks`, `MirroredRolesChecks`, `ShotAndIntakeChecks`, `AutoDebugChecks`, `GardenAndWaitChecks`, and `TeamTwoHiveChecks`. The feed-gate fixture also had a six-second expectation tied to the new eight-second constant; it now explicitly tests both durations. No deployment or physical motor/shot validation was performed.
