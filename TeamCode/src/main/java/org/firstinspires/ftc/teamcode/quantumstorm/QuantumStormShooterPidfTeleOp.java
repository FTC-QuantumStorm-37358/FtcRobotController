package org.firstinspires.ftc.teamcode.quantumstorm;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterDashboard;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics.*;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.quantumstorm.DriveChain.MecanumDrive;
import org.firstinspires.ftc.teamcode.quantumstorm.DriveChain.RearHiveAim;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.AutoShooterTarget;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.DistanceShooterCalibration;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.DistanceShooterCalibration.Quadrant;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.ShooterPidfControl;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.TableShooterCalibration;
import org.firstinspires.ftc.teamcode.quantumstorm.Sensors.PinpointOdometry;

/** Fixed default plus driver trim, external PIDF/battery control, and gamepad 2 Y rear aiming. */
@TeleOp(name = Constants.TELEOP_NAME, group = "Quantum Storm")
public class QuantumStormShooterPidfTeleOp extends QuantumStormTeleOp {
    private ShooterPidfControl shooterPidf;
    private PinpointOdometry odometry;
    private Quadrant start = Quadrant.NORTHWEST;
    private final RearHiveAim aim = new RearHiveAim();
    private final AutoShooterTarget shooterTarget = new AutoShooterTarget();
    // A Y held through INIT/START must be released before it can start aiming.
    private boolean previousGamepad2Y;
    private boolean manualDriveOverride;
    // Preserve the failure sample even if Pinpoint recovers before telemetry is transmitted.
    private String aimFaultPinpointStatus;
    private double aimFaultX, aimFaultY, aimFaultHeading;
    private boolean aimFaultPoseValid;
    private DiagnosticRecorder diagnostics;
    private long previousLoopNs;
    private double maxLoopMs;

    @Override public void runOpMode() {
        diagnostics = FtcDiagnostics.open("TeleOp");
        try {
            super.runOpMode();
        } catch (RuntimeException failure) {
            diagnostics.record("RobotDiag", "event=EXIT_EXCEPTION error=" + failure);
            throw failure;
        } finally {
            // super.runOpMode stops actuators first, even when the run fails.
            try { logShooterDiagnostics(true); } finally { diagnostics.close(); }
        }
    }

    @Override protected void initializeShooterTarget() {
        telemetry=ShooterDashboard.initialize(telemetry);
        shooterTarget.reset();
        odometry = new PinpointOdometry(hardwareMap, startPose());
    }

    private Pose2D startPose() {
        return autonomousParkingPose(start);
    }

    @Override protected void waitForDriverStart() {
        while (!isStarted() && !isStopRequested()) {
            double x = start.startX, y = start.startY;
            if (gamepad1.dpad_left != gamepad1.dpad_right) x = gamepad1.dpad_left ? -12.75 : 12.75;
            if (gamepad1.dpad_down != gamepad1.dpad_up) y = gamepad1.dpad_down ? -DistanceShooterCalibration.START_Y_INCHES
                    : DistanceShooterCalibration.START_Y_INCHES;
            Quadrant selected = Quadrant.at(x, y);
            if (selected != start) {
                start = selected;
                shooterTarget.reset();
                odometry.setPose(startPose());
            }
            updateOdometryAndTarget();
            logShooterDiagnostics(false);
            telemetry.addLine("INIT: gamepad 1 D-pad LEFT/RIGHT = X sign; DOWN/UP = Y sign");
            Pose2D reference=startPose();
            telemetry.addData("Place robot at parking reference (in / deg)", "%.2f, %.2f / %.0f",
                    reference.getX(DistanceUnit.INCH), reference.getY(DistanceUnit.INCH),
                    reference.getHeading(AngleUnit.DEGREES));
            telemetry.addLine("Keep still for Pinpoint; parking reference, front heading -90 degrees");
            addShooterTargetTelemetry();
            telemetry.update();
            previousGamepad2Y = gamepad2.y;
            idle();
        }
        previousGamepad2Y = gamepad2.y;
    }

    @Override protected void updateDriverAssistance(boolean freshShooterA) {
        updateOdometryAndTarget();
        boolean freshY = gamepad2.y && !previousGamepad2Y;
        previousGamepad2Y = gamepad2.y;
        if (freshY) aimFaultPinpointStatus = null;
        manualDriveOverride = Math.max(Math.abs(gamepad1.left_stick_y),
                Math.max(Math.abs(gamepad1.left_stick_x), Math.abs(gamepad1.right_stick_x)))
                > RearHiveAim.MANUAL_OVERRIDE_DEADBAND;
        aim.update(odometry.getX(), odometry.getY(), odometry.getHeading(), odometry.isValid(),
                System.nanoTime() / 1e9, freshY,
                manualDriveOverride || gamepad1.left_stick_button || gamepad1.y || gamepad2.b || gamepad2.start);
        if (aim.getState() == RearHiveAim.State.INVALID_POSE && aimFaultPinpointStatus == null) {
            aimFaultPinpointStatus = String.valueOf(odometry.getStatus());
            aimFaultPoseValid = odometry.isValid();
            aimFaultX = odometry.getX();
            aimFaultY = odometry.getY();
            aimFaultHeading = odometry.getHeading();
        }
    }

    @Override protected PinpointOdometry driverOdometry() { return odometry; }
    @Override protected Quadrant driverStartQuadrant() { return start; }
    @Override protected boolean useBaseRearHiveAim() { return false; }
    @Override protected void onDriverPoseReset() {
        shooterTarget.clearPose();
        if (diagnostics != null) diagnostics.record("RobotDiag", "event=XY_RESET");
        aim.update(0,0,0,false,System.nanoTime()/1e9,false,true);
    }

    @Override protected void driveRobot(MecanumDrive drive) {
        if (!manualDriveOverride && !gamepad1.left_stick_button && aim.controlsDriveThisLoop()) {
            drive.drive(0, 0, aim.getTurnPower());
        } else {
            super.driveRobot(drive);
        }
    }

    @Override protected boolean feedingAllowed() { return !aim.controlsDriveThisLoop(); }

    private void updateOdometryAndTarget() {
        odometry.update();
        shooterTarget.updatePose(odometry.isValid(),
                odometry.getX(), odometry.getY(), odometry.getHeading());
    }

    // Use this entry's own pose and readiness, not the old TeleOp's separate odometry.
    // updateDriverAssistance (or the INIT loop) already sampled Pinpoint once this loop.
    @Override protected double updateShooterTarget(double currentSetting) {
        return shooterTarget.getMultiplier();
    }
    @Override protected boolean manualShooterAdjustment() { return true; }
    @Override protected boolean shooterTargetReady() { return shooterTarget.ready(); }

    @Override protected String shooterAdjustmentInstructions() {
        return "Hold BACK + tap LB/LT = target adjustment +0.005/-0.005 (+30/-30 RPM)";
    }

    @Override protected double adjustShooterSetting(double currentSetting, int direction) {
        shooterTarget.adjustTrim(direction);
        if (diagnostics != null) diagnostics.record("RobotDiag", "event=TRIM direction="+direction+" trim="+shooterTarget.getTrimMultiplier());
        return shooterTarget.getMultiplier();
    }

    @Override protected double initialShooterSetting() {
        return Constants.SHOOTER_AUTO_START_MULTIPLIER;
    }

    @Override protected String shooterControlLabel() { return "RPM target + manual trim / FTCLib PIDF / battery compensation"; }

    @Override protected void configureShooterMotor(DcMotorEx motor) {
        shooterPidf = new ShooterPidfControl(motor, hardwareMap.voltageSensor);
    }

    @Override protected boolean applyShooterOutput(DcMotorEx motor, double multiplier) {
        return shooterPidf.update(multiplier);
    }

    @Override protected void logControlLoop() {
        long now=System.nanoTime();
        if(previousLoopNs!=0)maxLoopMs=Math.max(maxLoopMs,(now-previousLoopNs)/1e6);
        previousLoopNs=now;
        logShooterDiagnostics(false);
    }

    /** Periodic/end-of-loop samples plus discrete changes; hardware reads only for stopped RPM/voltage. */
    private void logShooterDiagnostics(boolean force) {
        if (diagnostics == null || odometry == null || shooterPidf == null) return;
        String phase=isStopRequested()?"STOP":isStarted()?"RUN":"INIT";
        String state=phase+":"+shooterPidf.getStatus()+":"+aim.getState()+":"+odometry.isValid()
                +":"+odometry.getStatus()+":"+shooterTarget.isHoldingDistance()+":"+shooterTarget.getTrimMultiplier()
                +":"+GamepadDiagnostics.buttons(gamepad1)+":"+GamepadDiagnostics.buttons(gamepad2)
                +":"+mechanismDiagnosticState();
        if (!force && !diagnostics.due(state)) return;
        TableShooterCalibration.Solution shot = shooterTarget.getSolution();
        String fields=String.format(Locale.US,
                "schema=2 mode=teleop phase=%s source=%s poseValid=%s pinpoint=%s x=%.3f y=%.3f heading=%.3f "
                + "holding=%s hive=%s shooterX=%.3f shooterY=%.3f distance=%.3f lookup=%.3f "
                + "base=%.6f trim=%+.6f multiplier=%.6f aim=%s aimTarget=%.3f aimError=%.3f aimPower=%.3f maxLoopMs=%.1f ",
                phase, Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED ? "compiled" : "fixed",
                odometry.isValid(), odometry.getStatus(), odometry.getX(), odometry.getY(), odometry.getHeading(),
                shooterTarget.isHoldingDistance(), shot == null ? "NONE" : shot.quadrant,
                shot == null ? Double.NaN : shot.shooterX, shot == null ? Double.NaN : shot.shooterY,
                shot == null ? Double.NaN : shot.distanceInches, shot == null ? Double.NaN : shot.lookupDistanceInches,
                shooterTarget.getBaseMultiplier(), shooterTarget.getTrimMultiplier(), shooterTarget.getMultiplier(),
                aim.getState(),aim.getTargetHeading(),aim.getHeadingError(),aim.getTurnPower(),maxLoopMs)
                +shooterPidf.diagnosticFields()+" "+mechanismDiagnosticFields()+" "
                +GamepadDiagnostics.fields("g1",gamepad1)+" "+GamepadDiagnostics.fields("g2",gamepad2);
        maxLoopMs=0;
        diagnostics.record("ShooterDiag", fields);
        RobotLog.ii("ShooterDiag", fields);
    }

    @Override protected boolean feederRequiresShooterRunning() { return true; }

    @Override protected void addShooterTargetTelemetry() {
        ShooterDashboard.addTelemetry(telemetry);
        if (diagnostics != null) telemetry.addData("Saved diagnostics", diagnostics.status());
        telemetry.addData("Saved system logs", SystemLogCapture.status());
        telemetry.addLine("A starts shooter; tap Y aims rear at quadrant hive; B stops/cancels");
        telemetry.addLine("Drive sticks cancel aim; BACK + LB/LT adjusts target by 30 RPM");
        telemetry.addData("Rear hive aim", aim.getState());
        if (aim.getState() == RearHiveAim.State.INVALID_POSE) {
            telemetry.addData("Aim blocked reason", aim.getInvalidPoseReason());
            telemetry.addData("Pinpoint at aim fault", "%s; sample valid: %s",
                    aimFaultPinpointStatus, aimFaultPoseValid);
            telemetry.addData("Pose at aim fault (in / deg)", "%.2f, %.2f / %.1f",
                    aimFaultX, aimFaultY, aimFaultHeading);
            telemetry.addLine("If sample invalid, pose above is LAST KNOWN; correct fault then tap Y again");
        }
        if (aim.getQuadrant() != null) {
            telemetry.addData("Aim hive (in)", "%.2f, %.2f",
                    aim.getQuadrant().hiveX, aim.getQuadrant().hiveY);
            telemetry.addData("Front heading target / error (deg)", "%.1f / %.1f",
                    aim.getTargetHeading(), aim.getHeadingError());
        }
        telemetry.addData("Aim clockwise turn power", "%.3f", aim.getTurnPower());
        TableShooterCalibration.Solution shot = shooterTarget.getSolution();
        telemetry.addData("Start reference", start);
        if (Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED) {
            telemetry.addData("Shot solution", shot == null ? "NO VALID ODOMETRY" : shot.status);
            telemetry.addData("Shooter distance source", shooterTarget.isHoldingDistance()
                    ? "HOLDING LAST DISTANCE" : shot == null ? "WAITING FOR VALID POSE" : "LIVE ODOMETRY");
            if (shot != null && shot.ready()) {
                telemetry.addData("Shooter-to-hive / lookup distance (in)", "%.2f / %.2f",
                        shot.distanceInches, shot.lookupDistanceInches);
            }
        }
        telemetry.addData("Base RPM / multiplier", "%.0f / %.3f",
                shooterTarget.getBaseMultiplier() * Constants.SHOOTER_BASE_RPM,
                shooterTarget.getBaseMultiplier());
        telemetry.addData("Selected RPM / multiplier (when ON)", "%.0f / %.3f",
                shooterTarget.getMultiplier() * Constants.SHOOTER_BASE_RPM,
                shooterTarget.getMultiplier());
        telemetry.addData("Driver trim multiplier / RPM", "%+.3f / %+.0f",
                shooterTarget.getTrimMultiplier(), shooterTarget.getTrimMultiplier() * Constants.SHOOTER_BASE_RPM);
        if (odometry != null) odometry.addTelemetry(telemetry);
        telemetry.addLine("PIDF: bounded I corrects persistent RPM error near target; D is zero");
        telemetry.addData("Shooter PIDF state", shooterPidf.getStatus());
        telemetry.addData("Shooter actual RPM", shooterPidf.getCurrentRpm());
        telemetry.addData("Shooter target RPM", shooterPidf.getTargetRpm());
        telemetry.addData("Shooter battery volts", shooterPidf.getBatteryVolts());
        telemetry.addData("Shooter applied power", shooterPidf.getAppliedPower());
        telemetry.addData("PIDF sampled / target RPM", "%.0f / %.0f",
                shooterPidf.getCurrentRpm(), shooterPidf.getTargetRpm());
        telemetry.addData("Battery voltage during control (V)", "%.2f", shooterPidf.getBatteryVolts());
        telemetry.addData("PIDF / compensated / applied power", "%.3f / %.3f / %.3f",
                shooterPidf.getRawPower(), shooterPidf.getCompensatedPower(), shooterPidf.getAppliedPower());
        telemetry.addData("PIDF integral power / limit", "%.3f / %.2f",
                shooterPidf.getIntegralPower(), Constants.SHOOTER_PIDF_MAX_INTEGRAL_POWER);
        telemetry.addData("PIDF P / I / D / F", "%.6f / %.6f / %.6f / %.6f",
                Constants.SHOOTER_PIDF_P, Constants.SHOOTER_PIDF_I,
                Constants.SHOOTER_PIDF_D, Constants.SHOOTER_PIDF_F);
        telemetry.addLine(Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED
                ? "Odometry loss holds distance; RPM/battery faults stop shooter and require a fresh A"
                : "Position does not affect shooter RPM; RPM/battery faults stop shooter and require a fresh A");
    }
}
