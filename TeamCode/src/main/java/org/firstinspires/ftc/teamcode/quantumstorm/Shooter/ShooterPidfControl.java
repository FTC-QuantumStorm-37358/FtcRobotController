package org.firstinspires.ftc.teamcode.quantumstorm.Shooter;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.quantumstorm.Constants;

/** Shared TeleOp/autonomous RPM feedback; the Hub supplies raw motor power. */
public final class ShooterPidfControl {
    public enum Status { STOPPED, RUNNING, INVALID_TARGET, INVALID_RPM, INVALID_VOLTAGE, INVALID_OUTPUT }

    private final DcMotorEx motor;
    private final Iterable<VoltageSensor> voltageSensors;
    private final PIDFController controller;
    private Status status = Status.STOPPED;
    private double currentRpm = Double.NaN, targetRpm, batteryVolts = Double.NaN;
    private double rawPower, compensatedPower, appliedPower, integralPower;
    private long sampledAtNs;

    public ShooterPidfControl(DcMotorEx motor, Iterable<VoltageSensor> voltageSensors) {
        this(motor, voltageSensors, new PIDFController(Constants.SHOOTER_PIDF_P,
                Constants.SHOOTER_PIDF_I, Constants.SHOOTER_PIDF_D,
                Constants.SHOOTER_PIDF_F));
    }

    ShooterPidfControl(DcMotorEx motor, Iterable<VoltageSensor> voltageSensors, PIDFController controller) {
        this.motor = motor;
        this.voltageSensors = voltageSensors;
        this.controller = controller;
        ShooterMotorConfiguration.apply(motor);
        // Encoder readings remain available; disable the Hub's competing velocity feedback loop.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stop();
    }

    /** Call once each active control loop. Returns false on a fault so the caller also stops feeding. */
    public boolean update(double multiplier) {
        if (!Double.isFinite(multiplier) || multiplier < 0 || multiplier > 1) {
            return fault(Status.INVALID_TARGET);
        }
        if (multiplier == 0) {
            stop();
            return true;
        }
        targetRpm = Constants.SHOOTER_BASE_RPM * multiplier;
        currentRpm = motor.getVelocity(AngleUnit.DEGREES) / 6.0;
        if (!Double.isFinite(currentRpm)) return fault(Status.INVALID_RPM);
        batteryVolts = readBatteryVoltage();
        sampledAtNs = System.nanoTime();
        if (!Double.isFinite(batteryVolts)) return fault(Status.INVALID_VOLTAGE);

        // FTCLib's default +/-1 accumulated-error bound is in RPM-seconds, not motor power.
        // Limit I's contribution explicitly and suppress accumulation during spin-up/large steps.
        double integralLimit = controller.getI() > 0
                && Math.abs(targetRpm - currentRpm) <= Constants.SHOOTER_PIDF_INTEGRAL_ZONE_RPM
                ? Constants.SHOOTER_PIDF_MAX_INTEGRAL_POWER / controller.getI() : 0;
        controller.setIntegrationBounds(-integralLimit, integralLimit);
        rawPower = controller.calculate(currentRpm, targetRpm);
        integralPower = rawPower - controller.getP() * controller.getPositionError()
                - controller.getD() * controller.getVelocityError() - controller.getF() * targetRpm;
        compensatedPower = rawPower * Constants.SHOOTER_PIDF_REFERENCE_VOLTS / batteryVolts;
        if (!Double.isFinite(compensatedPower)) return fault(Status.INVALID_OUTPUT);
        // This entry shoots forward only. Excess speed reduces power to zero rather than reversing.
        appliedPower = Math.max(0, Math.min(1, compensatedPower));
        if (compensatedPower <= 0 || compensatedPower >= 1) controller.clearTotalError();
        motor.setPower(appliedPower);
        status = Status.RUNNING;
        return true;
    }

    private double readBatteryVoltage() {
        double minimum = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double value = sensor.getVoltage();
            // Both REV Hubs share the battery. Ignore absent/broken readings, including implausibly low ones.
            if (Double.isFinite(value) && value >= 6 && value <= 16.8) minimum = Math.min(minimum, value);
        }
        return minimum;
    }

    private boolean fault(Status failure) {
        stop();
        status = failure;
        return false;
    }

    /** STOP never reads sensors or calculates PID error; no reverse/braking pulse is generated. */
    public void stop() {
        motor.setPower(0);
        controller.reset();
        targetRpm = rawPower = compensatedPower = appliedPower = integralPower = 0;
        if (status == Status.RUNNING) status = Status.STOPPED;
        // Retain a fault message while stopped; a successful fresh start clears it.
    }

    public Status getStatus() { return status; }
    public double getCurrentRpm() { return currentRpm; }
    public double getTargetRpm() { return targetRpm; }
    public double getBatteryVolts() { return batteryVolts; }
    public double getRawPower() { return rawPower; }
    public double getCompensatedPower() { return compensatedPower; }
    public double getAppliedPower() { return appliedPower; }
    /** I contribution in the last calculated command, before voltage compensation. */
    public double getIntegralPower() { return integralPower; }

    /** Called by the 5 Hz logger, never by the PIDF loop. Stopped samples do not run PID or command motors. */
    public String diagnosticFields() {
        double rpm = currentRpm, volts = batteryVolts;
        long sampled = sampledAtNs;
        String readError = "NONE";
        if (status != Status.RUNNING && !Thread.currentThread().isInterrupted()) {
            try {
                rpm = motor.getVelocity(AngleUnit.DEGREES) / 6.0;
                volts = readBatteryVoltage();
                sampled = System.nanoTime();
            } catch (RuntimeException failure) {
                rpm = volts = Double.NaN;
                sampled = 0;
                readError = failure.getClass().getSimpleName();
            }
        }
        return String.format(java.util.Locale.US,
                "targetRpm=%.1f actualRpm=%.1f rpmError=%.1f volts=%.3f rawPower=%.6f "
                + "compensatedPower=%.6f appliedPower=%.6f integralPower=%.6f pidf=%s sensorAgeMs=%.1f sensorError=%s",
                targetRpm, rpm, targetRpm-rpm, volts, rawPower, compensatedPower, appliedPower,
                integralPower, status, sampled == 0 ? Double.NaN : (System.nanoTime()-sampled)/1e6, readError);
    }
}
