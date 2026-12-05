# Local integration of PRs #50 and #53

Branch: `integration/pr50-pr53-local`. Both PRs are combined locally with master’s Shooter package refactor. This branch is not pushed or merged into GitHub master.

## Driver Station entries

The single active TeleOp is **Biobuzz-Quantum Storm Tele-Op**, running the PIDF/distance control implementation. The legacy base is unregistered; Starter Bot Field-Centric is disabled; Auto-Shooter-Power and New Shooter Power Control are not separate registered choices.

Autonomous entries remain **Biobuzz-Team 1 Auto**, **Biobuzz-Team 2 Auto**, **Biobuzz-Team 1 Backup Auto**, and **Biobuzz-Team 2 Upper Park Only**. The existing motion diagnostic autonomous is retained. Match autonomous entries preselect the single TeleOp name.

## Shooter behavior

- TeleOp and autonomous share the compiled 30–80-inch table, FTCLib cubic interpolation, encoder-RPM PIDF, and 12/V battery compensation. A multiplier is a fraction of 6000 RPM, not direct motor power.
- Original wall-shot references remain **0.495 / 2970 RPM**: 51.90 inches for the old TeleOp wall reference and 51.55 inches for autonomous. Current TeleOp parking INIT is about 50.53 inches and also lands in the 50/55-inch 0.495 plateau.
- PR #53’s autonomous-only -35 RPM offset is intentionally omitted so the entered table ratios remain authoritative and identical for both modes.
- Odometry loss holds the previous valid shooter distance. RPM feedback, voltage compensation and ±0.005 driver trim continue. Fresh odometry resumes distance updates. RPM/battery faults still stop output; aiming requires a fresh valid pose.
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

The corner reset clears obsolete held shooting geometry and position lock, without erasing driver RPM trim. Both TeleOp implementations use their own active odometry for these controls; the latest mode does not run a second aiming controller. Position hold sends zero correction during invalid odometry and resumes toward the stored reference on recovery. Its derivative term opposes rotational motion. Gamepad 1 Y held through START does not trigger a reset until released and pressed again.

PR #53’s autonomous updates are retained: Garden intake starts on arrival, Team Two performs three Flower pickup passes, Team Two parking overrides at 26 seconds with heading alignment, and the adjusted Team One clearance/depth and forced-feed windows are preserved. The 30-second hard stop remains.

## Validation

Android `:TeamCode:assembleDebug` succeeds. Runtime dependencies contain no FTC Dashboard. Twenty-one targeted desktop checks pass, covering shared default RPM/voltage feedback, braking, interpolation, odometry hold/recovery, controls/menu names, position hold, both-alliance Flower/parking timing, Team One route checks and feeding/launch detection.

Seven pre-existing checks still fail with the same assertions as the PR #50/base comparison: FeedCadenceChecks, TeamOnePollenChecks, MirroredRolesChecks, ShotAndIntakeChecks, AutoDebugChecks, GardenAndWaitChecks, and TeamTwoHiveChecks. They are not claimed as passing. No robot deployment, physical shot calibration, or route testing was performed.
