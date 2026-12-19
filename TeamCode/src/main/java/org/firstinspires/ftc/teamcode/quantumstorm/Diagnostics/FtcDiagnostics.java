package org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics;

import android.content.Context;
import android.content.pm.PackageInfo;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.quantumstorm.Constants;

/** Android setup stays separate from the testable background recorder. */
public final class FtcDiagnostics {
    private FtcDiagnostics() { }
    public static DiagnosticRecorder open(String mode) {
        SystemLogCapture.start();
        DiagnosticRecorder log = new DiagnosticRecorder(mode);
        log.record("RobotDiag", "event=CONFIG distanceEnabled="+Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED
                +" defaultMultiplier="+Constants.SHOOTER_AUTO_START_MULTIPLIER+" trimStep="+Constants.SHOOTER_AUTO_TRIM_INCREMENT
                +" baseRpm="+Constants.SHOOTER_BASE_RPM+" p="+Constants.SHOOTER_PIDF_P+" i="+Constants.SHOOTER_PIDF_I
                +" d="+Constants.SHOOTER_PIDF_D+" f="+Constants.SHOOTER_PIDF_F);
        try {
            Context context = AppUtil.getDefContext();
            PackageInfo info = context.getPackageManager().getPackageInfo(context.getPackageName(),0);
            log.record("RobotDiag","event=APP package="+context.getPackageName()+" version="+info.versionName
                    +" lastUpdateMs="+info.lastUpdateTime+" model="+android.os.Build.MODEL.replace(' ','_'));
        } catch (Exception failure) { log.record("RobotDiag","event=APP_METADATA_ERROR error="+failure); }
        return log;
    }
}
