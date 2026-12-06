# Integration of PRs #50 and #53

Working branch: `integration/pr50-pr53-local`. PRs #50 and #53 share this combined integration, including master’s Shooter package refactor and conflict resolutions. Both PR branches carry the same integrated commits; merging either brings in the combined result. This update does not merge either PR into GitHub master.

## Driver Station entries

The single active TeleOp is **Biobuzz-Quantum Storm Tele-Op**, running fixed-target PIDF control with manual adjustment. The legacy base is unregistered; Starter Bot Field-Centric is disabled; Auto-Shooter-Power and New Shooter Power Control are not separate registered choices.

Autonomous entries remain **Biobuzz-Team 1 Auto**, **Biobuzz-Team 2 Auto**, **Biobuzz-Team 1 Backup Auto**, and **Biobuzz-Team 2 Upper Park Only**. The existing motion diagnostic autonomous is retained. Match autonomous entries preselect the single TeleOp name.

## Shooter behavior

- Distance adjustment is disabled (`SHOOTER_DISTANCE_ADJUSTMENT_ENABLED = false`). TeleOp and autonomous use **0.495 / 2970 RPM** by default everywhere. The retained distance table is not used to select RPM.
- TeleOp Back + LB/LT adds/subtracts **0.005 / 30 RPM** per fresh press. Integer steps avoid drift. Trim persists across movement, heading changes, shooter OFF/ON and corner resets; a new INIT clears it.
- Encoder-RPM PIDF and **12/V** battery compensation still adjust motor power to reach the selected RPM. A multiplier is a fraction of 6000 RPM, not direct motor power. Autonomous retains its normal start/stop, spin-up and feeding gates.
- Shooter target readiness does not depend on a valid odometry sample. RPM/battery faults still stop output; auto-aim and navigation still require valid positioning.
- FTC Dashboard is disabled: its dependency/config annotation are removed, telemetry goes only to Driver Station, and calibration files are neither loaded nor saved. Compiled ratios are in `quantumstorm/Dashboard/ShooterRpmTable.java`. Persistence helper sources remain dormant for future use.
- Normal Team One enables motor BRAKE behavior. The shared PIDF controller continues using `RUN_WITHOUT_ENCODER` and `setPower(0)` when stopping; no Hub velocity regulator is reintroduced.

## Initialization and controls

TeleOp INIT assumes **(-59, 21 inches, heading -90 degrees)**, the PR #53 parking reference. INIT D-pad left/right selects X sign; down/up selects Y sign. Position magnitudes stay 59/21 and heading stays -90 degrees. Place the robot at the displayed reference before INIT.

| Control | Action |
| --- | --- |
| Gamepad 2 A / B | Shooter ON / OFF |
| Gamepad 2 Y | Aim rear shooter at closest quadrant hive |
| Back + gamepad 2 LB / LT | Add/subtract 0.005 of target-RPM trim |
| Gamepad 1 Y | Reset X/Y at known selected parking corner `(±59, ±63)`; preserve heading |
| Hold gamepad 1 left-stick button | Capture and hold current pose; release to return manual drive |

The corner reset clears position lock without changing the selected shooter RPM or driver trim. Both TeleOp implementations use their own active odometry for these controls; the latest mode does not run a second aiming controller. Position hold sends zero correction during invalid odometry and resumes toward the stored reference on recovery. Its derivative term opposes rotational motion. Gamepad 1 Y held through START does not trigger a reset until released and pressed again.

PR #53’s autonomous updates are retained: Garden intake starts on arrival, Team Two performs three Flower pickup passes, Team Two parking overrides at 26 seconds with heading alignment, and the adjusted Team One clearance/depth and forced-feed windows are preserved. The 30-second hard stop remains.

## Validation

Android `:TeamCode:assembleDebug` succeeds. Runtime dependencies contain no FTC Dashboard. Twenty-two targeted desktop checks pass, covering shared fixed RPM/voltage feedback, braking, retained interpolation helpers, shooter independence from odometry, controls/menu names, position hold, both-alliance Flower/parking timing, Team One route checks and feeding/launch detection.

Seven pre-existing checks still fail with the same assertions as the PR #50/base comparison: FeedCadenceChecks, TeamOnePollenChecks, MirroredRolesChecks, ShotAndIntakeChecks, AutoDebugChecks, GardenAndWaitChecks, and TeamTwoHiveChecks. They are not claimed as passing. No robot deployment, physical shot calibration, or route testing was performed.

## Automatic saved diagnostics

TeleOp and autonomous save 5 Hz diagnostic sessions on the Hub, plus state changes. App-lifetime logcat capture starts at the first supported INIT. Limits are 100 MiB of structured records and 100 MiB of available system logs, rotating oldest files. The collector downloads these after a test without needing to run during it. See [SHOOTER_LOG_COLLECTION.md](SHOOTER_LOG_COLLECTION.md). Stopped-shooter diagnostic sampling reads fresh RPM/voltage without commanding motors.
