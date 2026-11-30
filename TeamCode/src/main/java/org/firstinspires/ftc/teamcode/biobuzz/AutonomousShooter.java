package org.firstinspires.ftc.teamcode.biobuzz;

import org.firstinspires.ftc.teamcode.quantumstorm.Constants;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.AutoShooterTarget;
import org.firstinspires.ftc.teamcode.biobuzz.RobotIO.Pose;

/**
 * Autonomous adapter for the same live distance curve as the latest TeleOp.
 *
 * <p>The table receives the Pinpoint field pose in inches and returns the
 * shooter RPM needed for that distance.  If a pose is not yet available, an
 * autonomous keeps its configured tested multiplier instead of cancelling a
 * timed shot.</p>
 */
final class AutonomousShooter {
    private final AutoShooterTarget calibration;
    private double targetRpm=Double.NaN;

    AutonomousShooter(Pose reference){
        calibration=new AutoShooterTarget(reference.x,reference.y,Math.toDegrees(reference.heading));
    }

    double command(Pose pose,double fallbackMultiplier){
        double fallback=Double.isFinite(fallbackMultiplier)
                ?Math.max(0,Math.min(1,fallbackMultiplier)):0;
        if(fallback==0){
            targetRpm=fallback*Constants.SHOOTER_BASE_RPM;
            return fallback;
        }
        if(pose==null)calibration.updatePose(false,0,0,0);
        else calibration.updatePose(pose.finite(),pose.x,pose.y,Math.toDegrees(pose.heading));
        if(!calibration.ready()){
            targetRpm=fallback*Constants.SHOOTER_BASE_RPM;
            return fallback;
        }
        // Reuse the last distance on dropout; fallback applies only before any usable pose.
        double multiplier=calibration.getMultiplier();
        targetRpm=multiplier*Constants.SHOOTER_BASE_RPM;
        return multiplier;
    }

    double targetRpm(){return targetRpm;}
}
