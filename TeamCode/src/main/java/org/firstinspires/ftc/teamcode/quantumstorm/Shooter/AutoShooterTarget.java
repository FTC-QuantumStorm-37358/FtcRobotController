package org.firstinspires.ftc.teamcode.quantumstorm.Shooter;

import org.firstinspires.ftc.teamcode.quantumstorm.Constants;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.DistanceShooterCalibration.Quadrant;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.TableShooterCalibration.Solution;

/** Shared fixed RPM target plus TeleOp trim; distance targeting can be enabled in Constants. */
public final class AutoShooterTarget {
    private final TableShooterCalibration table = TableShooterCalibration.live();
    private Solution solution;
    private double lastX, lastY, lastHeading;
    private boolean holdingDistance;
    // Integer button steps avoid drift. Bound trim to +/- one full RPM multiplier.
    private int trimSteps;
    private static final int MAX_TRIM_STEPS = (int) Math.round(1 / Constants.SHOOTER_AUTO_TRIM_INCREMENT);

    public AutoShooterTarget() {
        this(Quadrant.SOUTHWEST.startX, Quadrant.SOUTHWEST.startY,
                Quadrant.SOUTHWEST.startHeadingDegrees);
    }

    /** Validate the caller’s start pose without changing navigation coordinates or shifting the curve. */
    public AutoShooterTarget(double startX, double startY, double startHeadingDegrees) {
        if (!Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED) return;
        Solution reference = table.atPose(startX, startY, startHeadingDegrees);
        if (!reference.ready()) throw new IllegalArgumentException("Invalid shooter reference pose");
        // The editable table is authoritative: do not shift it to a fixed reference RPM.
    }

    public void reset() {
        clearPose();
        trimSteps = 0;
    }

    /** Explicit coordinate reset invalidates old geometry without discarding driver trim. */
    public void clearPose() {
        solution = null;
        holdingDistance = false;
    }

    /** Hold the last usable shooter distance through bad reads; never invent an initial pose. */
    public void updatePose(boolean valid, double x, double y, double headingDegrees) {
        if (!Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED) return;
        Solution sample = valid ? table.atPose(x, y, headingDegrees) : null;
        if (sample != null && sample.ready()) {
            solution = sample;
            lastX = x;
            lastY = y;
            lastHeading = headingDegrees;
            holdingDistance = false;
        } else {
            holdingDistance = solution != null;
            if (holdingDistance) {
                // Keep geometry fixed, while still honoring live Dashboard edits at that distance.
                solution = table.atPose(lastX, lastY, lastHeading);
            }
        }
    }

    public boolean ready() {
        return !Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED || (solution != null && solution.ready());
    }
    public boolean isHoldingDistance() { return holdingDistance; }
    public Solution getSolution() { return solution; }

    /** Entered multipliers are absolute RPM fractions; no hidden reference-position bias. */
    public double getBaseMultiplier() {
        if (!Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED) return Constants.SHOOTER_AUTO_START_MULTIPLIER;
        return ready() ? solution.rpm / Constants.SHOOTER_BASE_RPM : 0;
    }

    public void adjustTrim(int direction) {
        trimSteps = Math.max(-MAX_TRIM_STEPS,
                Math.min(MAX_TRIM_STEPS, trimSteps + Integer.signum(direction)));
    }

    public double getTrimMultiplier() { return trimSteps * Constants.SHOOTER_AUTO_TRIM_INCREMENT; }

    /** Trim changes the requested RPM, never the final motor-power output. */
    public double getMultiplier() {
        return ready() ? Math.max(0, Math.min(1, getBaseMultiplier() + getTrimMultiplier())) : 0;
    }
}
