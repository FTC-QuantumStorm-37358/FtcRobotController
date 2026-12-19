package org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms;

/**
 * Robot-relative PD position hold for driver assistance.  It captures the
 * current Pinpoint pose when enabled and drives back to that pose if pushed.
 * Integral gain is intentionally zero: wheel slip should not build up a large
 * stored command after the robot is released.
 */
public final class LockedPositionController {
    public static final class Command {
        public final double forward, strafeRight, turnClockwise;
        Command(double forward,double strafeRight,double turnClockwise){
            this.forward=forward;this.strafeRight=strafeRight;this.turnClockwise=turnClockwise;
        }
    }
    private boolean locked;
    private double targetX,targetY,targetHeading,lastX,lastY,lastHeading,lastAt;

    public boolean isLocked(){return locked;}
    public void clear(){locked=false;}

    public Command update(boolean request,boolean validPose,double x,double y,double heading,double now){
        if(!request){locked=false;return null;}
        // Keep the hold reference, but never steer from a stale/corrupt pose.
        if(!validPose||!Double.isFinite(x)||!Double.isFinite(y)||!Double.isFinite(heading)||!Double.isFinite(now))
            return new Command(0,0,0);
        if(!request){locked=false;return null;}
        if(!locked||!Double.isFinite(lastAt)){
            locked=true;targetX=lastX=x;targetY=lastY=y;targetHeading=lastHeading=heading;lastAt=now;
            return new Command(0,0,0);
        }
        double dt=Math.max(.01,Math.min(.10,now-lastAt));
        double dx=targetX-x,dy=targetY-y;
        double c=Math.cos(heading),s=Math.sin(heading);
        double forwardError=dx*c+dy*s;
        double strafeError=dx*s-dy*c;
        double forwardVelocity=((x-lastX)*c+(y-lastY)*s)/dt;
        double strafeVelocity=((x-lastX)*s-(y-lastY)*c)/dt;
        double headingError=angle(targetHeading-heading);
        double turnVelocity=angle(heading-lastHeading)/dt;
        lastX=x;lastY=y;lastHeading=heading;lastAt=now;
        return new Command(
                clip(forwardError*.060-forwardVelocity*.010,.45),
                clip(strafeError*.060-strafeVelocity*.010,.45),
                clip(-headingError*.90+turnVelocity*.045,.30));
    }
    private static double angle(double radians){return Math.atan2(Math.sin(radians),Math.cos(radians));}
    private static double clip(double value,double limit){return Math.max(-limit,Math.min(limit,value));}
}
