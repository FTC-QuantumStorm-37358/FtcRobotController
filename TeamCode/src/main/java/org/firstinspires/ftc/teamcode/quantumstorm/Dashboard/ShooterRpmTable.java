package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import com.acmerobotics.dashboard.config.Config;

/** Dashboard ratios are target RPM / 6000, not motor power. Saved edits survive app restarts. */
@Config
public final class ShooterRpmTable {
    // Seeded from the previous curve, not new measurements. The 50/55 plateau keeps the .495 start.
    public static volatile double RATIO_30_IN = 0.511137989;
    public static volatile double RATIO_35_IN = 0.521913257;
    public static volatile double RATIO_40_IN = 0.527804656;
    public static volatile double RATIO_45_IN = 0.532018530;
    public static volatile double RATIO_50_IN = 0.495;
    public static volatile double RATIO_55_IN = 0.495;
    public static volatile double RATIO_60_IN = 0.500304656;
    public static volatile double RATIO_65_IN = 0.526659257;
    public static volatile double RATIO_70_IN = 0.561137989;
    public static volatile double RATIO_75_IN = 0.572231739;
    public static volatile double RATIO_80_IN = 0.577640176;

    // Capture code defaults before Dashboard can edit fields, including invalid pre-INIT edits.
    private static final double[] INITIAL_VALUES = read();
    static double[] defaults() { return INITIAL_VALUES.clone(); }

    private ShooterRpmTable() { }
    static double[] read() {
        return new double[]{RATIO_30_IN,RATIO_35_IN,RATIO_40_IN,RATIO_45_IN,RATIO_50_IN,
                RATIO_55_IN,RATIO_60_IN,RATIO_65_IN,RATIO_70_IN,RATIO_75_IN,RATIO_80_IN};
    }
    static void restore(double[] v) {
        RATIO_30_IN=v[0]; RATIO_35_IN=v[1]; RATIO_40_IN=v[2]; RATIO_45_IN=v[3];
        RATIO_50_IN=v[4]; RATIO_55_IN=v[5]; RATIO_60_IN=v[6]; RATIO_65_IN=v[7];
        RATIO_70_IN=v[8]; RATIO_75_IN=v[9]; RATIO_80_IN=v[10];
    }
}
