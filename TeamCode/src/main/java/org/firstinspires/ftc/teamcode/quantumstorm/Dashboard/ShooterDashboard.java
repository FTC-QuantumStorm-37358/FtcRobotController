package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Shared compiled calibration. Dashboard networking and saved-file overrides are disabled. */
public final class ShooterDashboard {
    private static ShooterTableCurve table = new ShooterTableCurve(ShooterRpmTable.defaults());
    private static String validationError = "";

    private ShooterDashboard() { }

    /** Retain Driver Station telemetry; do not load saved calibration or start Dashboard. */
    public static Telemetry initialize(Telemetry telemetry) { return telemetry; }

    public static synchronized ShooterTableCurve snapshot() {
        double[] values = ShooterRpmTable.read();
        if (!table.matches(values)) {
            try {
                table = new ShooterTableCurve(values);
                validationError = "";
            } catch (IllegalArgumentException invalid) {
                validationError = invalid.getMessage() + "; using last valid table";
            }
        } else validationError = "";
        return table;
    }

    public static synchronized void addTelemetry(Telemetry telemetry) {
        if (!org.firstinspires.ftc.teamcode.quantumstorm.Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED) {
            telemetry.addData("Shooter target mode", "Fixed default + manual trim; distance adjustment OFF");
            return;
        }
        snapshot();
        telemetry.addData("Shooter table source", "Compiled constants; FTC Dashboard disabled");
        if (!validationError.isEmpty()) telemetry.addData("Shooter table error", validationError);
    }
}
