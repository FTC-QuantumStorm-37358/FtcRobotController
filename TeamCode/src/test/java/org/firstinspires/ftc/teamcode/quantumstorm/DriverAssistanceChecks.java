package org.firstinspires.ftc.teamcode.quantumstorm;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.LockedPositionController;
import org.firstinspires.ftc.teamcode.quantumstorm.DriveChain.FieldCentricTeleOp;
import org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterDashboard;

/** Integrated menu, disabled Dashboard and fresh-pose-only position hold. */
public final class DriverAssistanceChecks {
    private static void check(boolean ok,String why){if(!ok)throw new AssertionError(why);}
    private static void zero(LockedPositionController.Command c,String why){
        check(c!=null&&c.forward==0&&c.strafeRight==0&&c.turnClockwise==0,why);
    }
    public static void main(String[] args){
        check(QuantumStormTeleOp.class.getAnnotation(TeleOp.class)==null,"Legacy base is not registered");
        check(QuantumStormShooterPidfTeleOp.class.getAnnotation(TeleOp.class).name().equals("Biobuzz-Quantum Storm Tele-Op"),"Only requested match entry");
        check(FieldCentricTeleOp.class.isAnnotationPresent(Disabled.class),"Starter entry disabled");
        check(ShooterDashboard.initialize(null)==null,"Disabled Dashboard does not initialize Android/network services");
        LockedPositionController hold=new LockedPositionController();
        zero(hold.update(true,false,10,20,0,0),"No valid pose means no movement");
        check(!hold.isLocked(),"Invalid sample cannot capture a pose");
        zero(hold.update(true,true,10,20,0,.1),"Capture current pose without movement");
        LockedPositionController.Command moved=hold.update(true,true,12,20,0,.2);
        check(moved.forward<0&&Math.abs(moved.forward)<=.45,"Pushed robot corrects toward captured pose");
        zero(hold.update(true,false,99,99,2,.3),"Odometry dropout never drives from stale pose");
        check(hold.isLocked(),"Dropout preserves held reference");
        check(hold.update(true,true,12,20,0,.4).forward<0,"Fresh pose resumes correction to original target");
        check(hold.update(false,false,0,0,0,.5)==null&&!hold.isLocked(),"Release clears hold immediately");
        hold.update(true,true,0,0,0,1);
        check(hold.update(true,true,0,0,.2,1.1).turnClockwise>0,"CCW push requests clockwise correction");
        hold.update(true,true,0,0,.2,1.2);
        check(hold.update(true,true,0,0,0,1.3).turnClockwise<0,"Derivative damps returning clockwise motion");
        System.out.println("Single TeleOp menu, disabled Dashboard and position-hold dropout/damping checks passed.");
    }
}
