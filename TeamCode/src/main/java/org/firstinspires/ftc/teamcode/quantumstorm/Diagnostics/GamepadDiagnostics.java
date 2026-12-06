package org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics;

import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.Locale;

public final class GamepadDiagnostics {
    private GamepadDiagnostics() { }
    /** Bits: A B X Y Back Start LB RB D-up D-down D-left D-right L-stick R-stick LT>0.5 RT>0.5. */
    public static int buttons(Gamepad g) {
        if (g == null) return 0;
        boolean[] flags={g.a,g.b,g.x,g.y,g.back,g.start,g.left_bumper,g.right_bumper,
                g.dpad_up,g.dpad_down,g.dpad_left,g.dpad_right,g.left_stick_button,g.right_stick_button,
                g.left_trigger>.5,g.right_trigger>.5};
        int mask=0;for(int i=0;i<flags.length;i++)if(flags[i])mask|=1<<i;
        return mask;
    }
    public static String fields(String name, Gamepad g) {
        if (g == null) return name+"=NONE";
        return String.format(Locale.US,"%sButtons=%04x %sLX=%.3f %sLY=%.3f %sRX=%.3f %sRY=%.3f %sLT=%.3f %sRT=%.3f",
                name,buttons(g),name,g.left_stick_x,name,g.left_stick_y,name,g.right_stick_x,name,g.right_stick_y,
                name,g.left_trigger,name,g.right_trigger);
    }
}
