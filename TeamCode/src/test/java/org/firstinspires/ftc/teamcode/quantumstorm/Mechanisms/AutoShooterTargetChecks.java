package org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms;

import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.DistanceShooterCalibration.Quadrant;

/** Distance geometry, reference calibration and persistent relative trim with real FTCLib interpolation. */
public final class AutoShooterTargetChecks {
    private static void check(boolean value, String why) { if (!value) throw new AssertionError(why); }
    private static void near(double actual, double expected, String why) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-9,
                why + ": expected " + expected + ", got " + actual);
    }
    public static void main(String[] args) {
        AutoShooterTarget target = new AutoShooterTarget();
        TableShooterCalibration table = TableShooterCalibration.live();
        check(!target.ready(), "Starts without a valid sample");
        for (Quadrant q : Quadrant.values()) {
            target.updatePose(true, q.startX, q.startY, q.startHeadingDegrees);
            near(target.getSolution().distanceInches, 51.9, "Default shooter distance in every quadrant");
            near(target.getBaseMultiplier(), .495, "Default base multiplier in every quadrant");
            near(target.getMultiplier() * 6000, 2970, "Default RPM in every quadrant");
            check(target.getSolution().quadrant == q, "Correct closest hive");
        }
        // A, B, C in all quadrants, with rear pointing toward the selected hive.
        for (int xs : new int[]{-1, 1}) for (int ys : new int[]{-1, 1}) {
            for (double[] point : new double[][]{{12.75, 63.25}, {12.75, 57}, {36, 62.9}}) {
                double x = xs * point[0], y = ys * point[1];
                double heading = Math.toDegrees(Math.atan2(ys * 6 - y, xs * 12.75 - x)) + 180;
                target.updatePose(true, x, y, heading);
                double distance = Math.hypot(x - xs * 12.75, y - ys * 6) - 5.35;
                near(target.getSolution().distanceInches, distance, "A/B/C geometry");
                near(target.getBaseMultiplier() * 6000,
                        table.rpmForDistance(distance),
                        "Live table is the direct target, without a reference bias");
            }
        }
        target.adjustTrim(1);
        target.adjustTrim(1);
        near(target.getTrimMultiplier(), .010, "Two presses add 60 RPM");
        for (int x = -72; x <= 72; x += 6) for (int y = -72; y <= 72; y += 6) {
            for (int heading = -180; heading < 180; heading += 45) {
                target.updatePose(true, x, y, heading);
                check(target.ready(), "Finite field pose produces a target");
                near(target.getMultiplier() - target.getBaseMultiplier(), .010,
                        "Same relative trim at every pose and heading");
                check(target.getMultiplier() > 0 && target.getMultiplier() < 1, "Field target bounds");
            }
        }
        target.updatePose(true, -12.75, -63.25, -90);
        for (int i = 0; i < 1000; i++) target.adjustTrim(1);
        near(target.getMultiplier(), 1, "Upper clipping after trim");
        near(target.getTrimMultiplier(), 1, "Trim storage bounded");
        for (int i = 0; i < 2000; i++) target.adjustTrim(-1);
        near(target.getMultiplier(), 0, "Lower clipping never reverses shooter");
        near(target.getTrimMultiplier(), -1, "Negative trim storage bounded");
        target.reset();
        check(!target.ready(), "Re-INIT clears readiness");
        near(target.getTrimMultiplier(), 0, "Re-INIT clears trim");
        target.adjustTrim(1);
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -72.1, 72.1}) {
            target.updatePose(true, bad, -63.25, -90);
            check(!target.ready(), "Invalid pose blocks readiness");
            near(target.getMultiplier(), 0, "Positive trim cannot override invalid pose");
        }
        target.updatePose(false, -12.75, -63.25, -90);
        near(target.getMultiplier(), 0, "No accepted pose means dropout cannot fabricate a distance");
        target.updatePose(true, -12.75, -63.25, -90);
        near(target.getMultiplier(), .500, "Recovery restores distance target plus existing trim");
        target.adjustTrim(-1);
        near(target.getMultiplier(), .495, "One negative press exactly cancels positive trim");
        double heldDistance = target.getSolution().distanceInches;
        for (int i = 0; i < 5000; i++) {
            // Even plausible but untrusted coordinates must not move the held distance/hive.
            target.updatePose(false, 36, 60, 90);
            check(target.ready() && target.isHoldingDistance(), "Dropout retains shooter readiness indefinitely");
            near(target.getSolution().distanceInches, heldDistance, "Dropout freezes geometry");
            near(target.getMultiplier(), .495, "No target drift during dropout");
        }
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -72.1, 72.1}) {
            target.updatePose(true, bad, 0, 0);
            check(target.isHoldingDistance(), "Malformed/out-of-field pose also holds last distance");
            near(target.getMultiplier(), .495, "Bad sample never replaces previous good solution");
        }
        target.adjustTrim(-1);
        near(target.getMultiplier(), .490, "Driver can still trim held target by .005");
        target.updatePose(true, -36, -62.9, -90);
        check(!target.isHoldingDistance(), "Fresh pose resumes live targeting automatically");
        near(target.getMultiplier(), table.atPose(-36, -62.9, -90).rpm / 6000 - .005,
                "Recovery uses new distance and preserves driver trim");
        target.updatePose(true, -12.75, -61.35, -90); // Exact 50-inch distance.
        double old50 = org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterRpmTable.RATIO_50_IN;
        try {
            org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterRpmTable.RATIO_50_IN = .57;
            target.updatePose(false, 0, 0, 0);
            near(target.getSolution().distanceInches, 50, "Dashboard edit keeps held distance");
            near(target.getMultiplier(), .565, "Dashboard edit applies at held distance, with existing trim");
        } finally {
            org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterRpmTable.RATIO_50_IN = old50;
            org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterDashboard.snapshot();
        }
        target.reset();
        target.updatePose(false, -12.75, -63.25, -90);
        check(!target.ready() && !target.isHoldingDistance(), "New INIT discards old held pose");
        near(target.getMultiplier(), 0, "No previous-run target leaks into new INIT");
        System.out.println("Default RPM, geometry, trim, dropout hold/recovery, live edits, limits and reset checks passed.");
    }
}
