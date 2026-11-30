package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import java.io.File;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** App-wide live table, shared by latest TeleOp and autonomous; load once before editing. */
public final class ShooterDashboard {
    private static volatile LiveShooterTable table=new LiveShooterTable(new ShooterTableCurve(ShooterRpmTable.defaults()),null);
    private static boolean initialized;
    private static String savedPath="Not initialized";
    private ShooterDashboard(){ }
    public static synchronized Telemetry initialize(Telemetry telemetry){
        if(!initialized){
            File file=new File(AppUtil.ROBOT_SETTINGS,"shooter-rpm-table.json");
            LiveShooterTable loaded=new LiveShooterTable(snapshot(),new ShooterTableStore(file));
            ShooterRpmTable.restore(loaded.curve().values());
            table.close();table=loaded;savedPath=file.getAbsolutePath();initialized=true;
        }
        return new MultipleTelemetry(telemetry,FtcDashboard.getInstance().getTelemetry());
    }
    public static ShooterTableCurve snapshot(){table.accept(ShooterRpmTable.read());return table.curve();}
    public static void addTelemetry(Telemetry telemetry){
        snapshot();
        telemetry.addData("Dashboard shooter table",table.status());
        telemetry.addData("Saved shooter table",savedPath);
        telemetry.addLine("Dashboard: ShooterRpmTable; ratios are target RPM / 6000; valid edits auto-save");
    }
}
