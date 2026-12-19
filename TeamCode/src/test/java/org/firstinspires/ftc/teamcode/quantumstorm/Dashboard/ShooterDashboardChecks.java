package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.charset.StandardCharsets;
import java.io.IOException;
import java.util.Arrays;
import java.util.concurrent.TimeUnit;
import com.arcrobotics.ftclib.util.InterpLUT;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.AutoShooterTarget;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.TableShooterCalibration;

/** Retained cubic/persistence helpers and fixed-target isolation, without motors or Android. */
public final class ShooterDashboardChecks {
    private static void check(boolean ok, String why) { if (!ok) throw new AssertionError(why); }
    private static void near(double actual, double expected, String why) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-9,
                why + ": expected " + expected + ", got " + actual);
    }
    public static void main(String[] args) throws Exception {
        double[] values = {.4,.42,.46,.45,.5,.5,.52,.55,.56,.59,.6};
        ShooterTableCurve curve = new ShooterTableCurve(values);
        InterpLUT reference = new InterpLUT();
        for (int i=0;i<11;i++) reference.add(30+5*i,values[i]);
        reference.createLUT();
        for (int i=0;i<11;i++) near(curve.atDistance(30+5*i),values[i],"Exact entered point");
        for (double d=30.1;d<80;d+=.1) near(curve.atDistance(d),reference.get(d),"Same FTCLib cubic");
        for (double d=35;d<80;d+=5) {
            double e=1e-4;
            double left=(curve.atDistance(d)-curve.atDistance(d-e))/e;
            double right=(curve.atDistance(d+e)-curve.atDistance(d))/e;
            check(Math.abs(left-right)<1e-5,"Continuous slope at knot");
        }
        near(curve.atDistance(0),.4,"Near clamp");
        near(curve.atDistance(150),.6,"Far clamp");
        near(curve.atDistance(Double.NaN),0,"Invalid distance");
        values[0]=.9;
        near(curve.atDistance(30),.4,"Snapshot owns input");
        curve.values()[0]=.9;
        near(curve.atDistance(30),.4,"Snapshot does not expose internal array");

        double old50=ShooterRpmTable.RATIO_50_IN;
        try {
            // Dashboard can edit fields before the first supported OpMode initializes the service.
            ShooterRpmTable.RATIO_50_IN=Double.NaN;
            AutoShooterTarget target=new AutoShooterTarget();
            target.updatePose(true,-12.75,-61.35,-90);
            near(target.getMultiplier(),old50,"Invalid pre-INIT input cannot crash initialization");
            ShooterRpmTable.RATIO_50_IN=.61;
            target.updatePose(true,-12.75,-61.35,-90);
            near(target.getMultiplier(),.495,"Disabled distance table cannot change active target");
            near(TableShooterCalibration.live().atPose(-12.75,-61.35,-90).rpm,3660,
                    "Retained table helper converts RPM without driving shooter");
            target.adjustTrim(1);
            near(target.getMultiplier(),.500,"Driver trim stays additive to fixed default");
            near(new TableShooterCalibration().rpmForDistance(50),2910,"Legacy table unchanged");
            ShooterRpmTable.RATIO_50_IN=Double.NaN;
            target.updatePose(true,-12.75,-61.35,-90);
            near(target.getMultiplier(),.500,"Invalid table edit cannot affect fixed target");
            near(TableShooterCalibration.live().atPose(-12.75,-61.35,-90).rpm,3660,
                    "Retained helper still rejects invalid edits");
        } finally { ShooterRpmTable.RATIO_50_IN=old50; ShooterDashboard.snapshot(); }

        Path dir=Files.createTempDirectory("shooter-table-checks");
        Path file=dir.resolve("table.json");
        ShooterTableStore store=new ShooterTableStore(file.toFile());
        try (LiveShooterTable live=new LiveShooterTable(curve,store)) {
            live.flush().get(5,TimeUnit.SECONDS);
            check(live.status().equals("SAVED"),"Initial default persisted");
            for (double bad:new double[]{Double.NaN,Double.POSITIVE_INFINITY,-.01,1.01}) {
                double[] edited=curve.values(); edited[2]=bad; live.accept(edited);
                check(live.curve()==curve,"Invalid edits retain whole snapshot");
                check(live.status().contains("last valid table"),"Validation visible");
            }
            live.accept(new double[2]);
            check(live.curve()==curve,"Wrong size rejected");
            for (int i=0;i<100;i++) {
                double[] edited=curve.values(); edited[2]=i/100.0; live.accept(edited);
            }
            live.flush().get(5,TimeUnit.SECONDS);
            near(store.load().atDistance(40),.99,"Latest edit wins on disk");
            check(live.status().equals("SAVED"),"Saved revision matches live revision");
            check(new String(Files.readAllBytes(file),StandardCharsets.UTF_8).contains("javaDefaults"),"Java export stored");
            check(store.load().javaDefaults().contains("RATIO_40_IN = 0.99;"),"Export has exact saved ratio");
        }
        try (LiveShooterTable restarted=new LiveShooterTable(curve,store)) {
            near(restarted.curve().atDistance(40),.99,"Restart restores persisted values");
            check(restarted.status().equals("SAVED"),"Restart already saved");
        }
        // A failed replacement must leave the previous valid file intact.
        Path temp=dir.resolve("table.json.tmp");
        Files.createDirectory(temp); Files.write(temp.resolve("block"),new byte[]{1});
        try { store.save(curve); throw new AssertionError("Expected failed save"); }
        catch(IOException expected) { near(store.load().atDistance(40),.99,"Failed write preserves good file"); }
        Files.delete(temp.resolve("block")); Files.delete(temp);
        String good=new String(Files.readAllBytes(file),StandardCharsets.UTF_8);
        for(String invalid:new String[]{"broken json", good.replace("\"version\": 1","\"version\": 2"),
                good.replace("\"version\": 1,",""),good.replace("30,","31,")}) {
            Files.write(file,invalid.getBytes(StandardCharsets.UTF_8));
            try(LiveShooterTable corrupt=new LiveShooterTable(curve,store)) {
                check(corrupt.curve()==curve,"Bad saved schema retains defaults");
                check(corrupt.status().contains("Invalid saved"),"Load error visible");
            }
            check(Arrays.equals(Files.readAllBytes(file),invalid.getBytes(StandardCharsets.UTF_8)),"Bad file preserved for diagnosis");
        }
        Path blocker=dir.resolve("not-directory"); Files.write(blocker,new byte[]{1});
        try(LiveShooterTable failed=new LiveShooterTable(curve,new ShooterTableStore(blocker.resolve("table.json").toFile()))) {
            failed.flush().get(5,TimeUnit.SECONDS);
            check(failed.status().contains("SAVE FAILED"),"Save failure visible");
            check(!failed.status().startsWith("SAVED"),"Failed save never reported saved");
        }
        Files.delete(blocker); Files.delete(file); Files.delete(dir);
        System.out.println("Retained cubic/persistence helpers, fixed-target isolation, validation and failed-write checks passed.");
    }
}
