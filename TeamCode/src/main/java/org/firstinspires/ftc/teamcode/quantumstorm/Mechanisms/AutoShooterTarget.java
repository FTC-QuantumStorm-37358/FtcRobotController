package org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms;

import org.firstinspires.ftc.teamcode.quantumstorm.Constants;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.DistanceShooterCalibration.Quadrant;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.TableShooterCalibration.Solution;

/** Shared live distance target; optional trim is used only by TeleOp. */
public final class AutoShooterTarget {
    private final TableShooterCalibration table = TableShooterCalibration.live();
    private Solution solution;
    // Integer button steps avoid drift. Bound trim to +/- one full RPM multiplier.
    private int trimSteps;
    private static final int MAX_TRIM_STEPS = (int) Math.round(1 / Constants.SHOOTER_AUTO_TRIM_INCREMENT);

    public AutoShooterTarget() {
        this(Quadrant.SOUTHWEST.startX, Quadrant.SOUTHWEST.startY,
                Quadrant.SOUTHWEST.startHeadingDegrees);
    }

    /** Validate the caller’s start pose without changing navigation coordinates or shifting the curve. */
    public AutoShooterTarget(double startX, double startY, double startHeadingDegrees) {
        Solution reference = table.atPose(startX, startY, startHeadingDegrees);
        if (!reference.ready()) throw new IllegalArgumentException("Invalid shooter reference pose");
        // The editable table is authoritative: do not shift it to a fixed reference RPM.
    }

    public void reset() {
        solution = null;
        trimSteps = 0;
    }

    /** Consume the same fresh Pinpoint sample used for aiming; invalid samples erase readiness. */
    public void updatePose(boolean valid, double x, double y, double headingDegrees) {
        solution = valid ? table.atPose(x, y, headingDegrees) : null;
    }

    public boolean ready() { return solution != null && solution.ready(); }
    public Solution getSolution() { return solution; }

    /** Entered multipliers are absolute RPM fractions; no hidden reference-position bias. */
    public double getBaseMultiplier() {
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
