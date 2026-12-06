package org.firstinspires.ftc.teamcode.quantumstorm.Shooter;

import org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterRpmTable;

/** Fixed target must survive the bad poses and held-distance transitions seen on the robot. */
public final class AutoShooterTargetChecks {
    private static void check(boolean value, String why) { if (!value) throw new AssertionError(why); }
    private static void near(double actual, double expected, String why) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-9,
                why + ": expected " + expected + ", got " + actual);
    }
    public static void main(String[] args) {
        AutoShooterTarget target = new AutoShooterTarget();
        check(target.ready(), "Fixed target needs no initial pose");
        near(target.getMultiplier(), .495, "Default is 2970 RPM before any odometry");
        target.adjustTrim(-1);
        near(target.getMultiplier(), .490, "One decrement selects 2940 RPM");
        double[][] poses = {{-59,21,-90}, {-12.75,-63.25,-90}, {79.767,-122.109,-102.238},
                {51.088,-71.583,83.776}, {58.419,-31.265,79.311}, {0,0,0},
                {Double.NaN,Double.POSITIVE_INFINITY,Double.NaN}};
        for (double[] pose : poses) for (boolean valid : new boolean[]{true,false}) {
            target.updatePose(valid,pose[0],pose[1],pose[2]);
            check(target.ready(), "Missing, out-of-field and malformed poses do not block shooter");
            near(target.getMultiplier(), .490, "Movement, heading and recovery cannot change selected RPM");
            check(target.getSolution()==null && !target.isHoldingDistance(), "Distance lookup is disabled");
        }
        target.clearPose();
        near(target.getMultiplier(), .490, "Corner reset preserves selected RPM");
        double old50=ShooterRpmTable.RATIO_50_IN;
        try {
            ShooterRpmTable.RATIO_50_IN=.58;
            target.updatePose(true,-12.75,-61.35,-90);
            near(target.getMultiplier(), .490, "Distance table edits cannot change fixed target");
        } finally { ShooterRpmTable.RATIO_50_IN=old50; }
        for (int i=0;i<1000;i++) { target.adjustTrim(1); target.adjustTrim(-1); }
        near(target.getMultiplier(), .490, "Repeated opposite presses do not drift");
        target.reset();
        near(target.getMultiplier(), .495, "Re-INIT clears previous trim");
        check(target.ready(), "Re-INIT remains independent of odometry");
        for (int i=0;i<1000;i++) target.adjustTrim(1);
        near(target.getMultiplier(), 1, "Upper output bound");
        for (int i=0;i<2000;i++) target.adjustTrim(-1);
        near(target.getMultiplier(), 0, "Lower output bound never reverses shooter");
        target.reset();
        near(target.getMultiplier(), .495, "Reset restores default after limits");
        System.out.println("Fixed target, logged bad-pose replay, manual steps, table isolation and reset checks passed.");
    }
}
