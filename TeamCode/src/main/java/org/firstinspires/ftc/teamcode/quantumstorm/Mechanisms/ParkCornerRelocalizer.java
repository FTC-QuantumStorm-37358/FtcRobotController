package org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.quantumstorm.Sensors.PinpointOdometry;

/** Driver-confirmed Pinpoint reset at the selected start-side parking corner. */
public final class ParkCornerRelocalizer {
    public enum Result { NONE, CORNER_RESET }
    private boolean yWasDown;
    private int resetCount;
    private double previousCorrectionX=Double.NaN,previousCorrectionY=Double.NaN;
    private String status="Not armed";

    public void prime(Gamepad gamepad) { yWasDown=gamepad.y; }

    /** Press Y while stopped at the known parking corner. */
    public Result update(Gamepad gamepad,PinpointOdometry odometry,Pose2D parkingCorner){
        boolean freshY=gamepad.y&&!yWasDown;
        Result result=Result.NONE;
        if(freshY&&odometry!=null&&parkingCorner!=null){
            // Re-localization must work before autonomous or after a temporary
            // bad Pinpoint sample. Preserve the last known heading when it is
            // available; otherwise use the known corner heading. setPose()
            // stores this pose locally as well as sending it to Pinpoint.
            Pose2D previous=odometry.getPose();
            double currentX=previous==null?Double.NaN:previous.getX(DistanceUnit.INCH);
            double currentY=previous==null?Double.NaN:previous.getY(DistanceUnit.INCH);
            double heading=previous==null?parkingCorner.getHeading(AngleUnit.DEGREES)
                    :previous.getHeading(AngleUnit.DEGREES);
            Pose2D target=new Pose2D(DistanceUnit.INCH,
                    parkingCorner.getX(DistanceUnit.INCH),parkingCorner.getY(DistanceUnit.INCH),
                    AngleUnit.DEGREES,heading);
            double dx=target.getX(DistanceUnit.INCH)-currentX;
            double dy=target.getY(DistanceUnit.INCH)-currentY;
            resetCount++;
            boolean consistent=Double.isFinite(previousCorrectionX)
                    &&Math.signum(dx)==Math.signum(previousCorrectionX)
                    &&Math.signum(dy)==Math.signum(previousCorrectionY)
                    &&Math.hypot(dx,dy)>2&&Math.hypot(previousCorrectionX,previousCorrectionY)>2;
            previousCorrectionX=dx;previousCorrectionY=dy;
            odometry.setPose(target);
            status=String.format(java.util.Locale.US,"Reset %d to X %.1f, Y %.1f in%s",resetCount,
                    target.getX(DistanceUnit.INCH),target.getY(DistanceUnit.INCH),consistent?" (consistent drift)":"");
            result=Result.CORNER_RESET;
        }
        yWasDown=gamepad.y;
        return result;
    }
    public String status(){return status;}
}
