package org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.quantumstorm.Sensors.PinpointOdometry;

/** Two-step, driver-confirmed Pinpoint reset at the selected start-side parking corner. */
public final class ParkCornerRelocalizer {
    public enum Result { NONE, ARMED, CORNER_RESET }
    private boolean startWasDown,xWasDown,bWasDown,armed;
    private int resetCount;
    private double previousCorrectionX=Double.NaN,previousCorrectionY=Double.NaN;
    private String status="Not armed";

    /**
     * Press and release START, then press X or B while stopped at the known
     * parking corner.  The caller supplies the matching field corner from the
     * selected start reference, so drivers never need to choose an alliance.
     */
    public Result update(Gamepad gamepad,PinpointOdometry odometry,Pose2D parkingCorner){
        boolean freshStart=gamepad.start&&!startWasDown;
        boolean freshX=gamepad.x&&!xWasDown;
        boolean freshB=gamepad.b&&!bWasDown;
        boolean wasArmed=armed;
        Result result=Result.NONE;
        if(wasArmed&&(freshX||freshB)&&odometry.isValid()&&parkingCorner!=null){
            // This reset deliberately preserves the IMU heading. The driver
            // establishes only the known X/Y corner; falsely forcing a field
            // heading while the robot is parked at another angle would make
            // the rear-shooter distance calculation less accurate.
            Pose2D target=new Pose2D(DistanceUnit.INCH,
                    parkingCorner.getX(DistanceUnit.INCH),parkingCorner.getY(DistanceUnit.INCH),
                    AngleUnit.DEGREES,odometry.getHeading());
            double dx=target.getX(DistanceUnit.INCH)-odometry.getX();
            double dy=target.getY(DistanceUnit.INCH)-odometry.getY();
            resetCount++;
            boolean consistent=Double.isFinite(previousCorrectionX)
                    &&Math.signum(dx)==Math.signum(previousCorrectionX)
                    &&Math.signum(dy)==Math.signum(previousCorrectionY)
                    &&Math.hypot(dx,dy)>2&&Math.hypot(previousCorrectionX,previousCorrectionY)>2;
            previousCorrectionX=dx;previousCorrectionY=dy;
            odometry.setPose(target);armed=false;
            status=String.format(java.util.Locale.US,"Reset %d: dX %.1f, dY %.1f in%s",resetCount,dx,dy,consistent?" (consistent drift)":"");
            result=Result.CORNER_RESET;
        }else if(freshStart){
            armed=true;status="Armed: press X or B at the selected parking corner";result=Result.ARMED;
        }
        startWasDown=gamepad.start;xWasDown=gamepad.x;bWasDown=gamepad.b;
        return result;
    }
    public boolean isArmed(){return armed;}
    public String status(){return status;}
}
