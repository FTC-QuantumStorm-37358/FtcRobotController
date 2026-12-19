package org.firstinspires.ftc.teamcode.quantumstorm.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.quantumstorm.Constants;
import org.firstinspires.ftc.teamcode.quantumstorm.DriveChain.MecanumDrive;

/**
 * Team Two parking-only option. Start in the corner nearest the alliance
 * parking area, facing the parking area. The robot drives a short distance
 * forward into the upper parking half, then stops to leave room for its ally.
 */
@Autonomous(name = "Biobuzz-Team 2 Upper Park Only", group = "Quantum Storm", preselectTeleOp = Constants.TELEOP_NAME)
public final class TeamTwoParkingOnlyAutonomous extends LinearOpMode {
    private static final double PARK_FORWARD_POWER = .18;
    private static final long PARK_FORWARD_MILLIS = 2100;

    @Override public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        telemetry.addLine("Team 2 Park Only: start at the parking-side corner, front facing the upper parking half.");
        telemetry.addLine("After START: short forward drive only; shooter and intake remain OFF.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        try {
            drive.drive(PARK_FORWARD_POWER * Constants.AUTO_FORWARD_POWER_SIGN, 0, 0);
            sleep(PARK_FORWARD_MILLIS);
        } finally {
            drive.stop();
        }
    }
}
