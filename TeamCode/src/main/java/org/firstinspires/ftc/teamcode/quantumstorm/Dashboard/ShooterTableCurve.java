package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import com.arcrobotics.ftclib.util.InterpLUT;
import java.util.Arrays;

/** Immutable validated cubic interpolation snapshot, safe to share between control and save threads. */
public final class ShooterTableCurve {
    public static final int COUNT=11, MIN_DISTANCE=30, MAX_DISTANCE=80;
    private final double[] ratios;
    private final InterpLUT curve=new InterpLUT();

    public ShooterTableCurve(double[] values) {
        if(values==null||values.length!=COUNT)throw new IllegalArgumentException("Need 11 ratios: 30 through 80 inches");
        ratios=values.clone();
        for(int i=0;i<COUNT;i++){
            if(!Double.isFinite(ratios[i])||ratios[i]<0||ratios[i]>1)
                throw new IllegalArgumentException("RATIO_"+distance(i)+"_IN must be finite and between 0 and 1");
            curve.add(distance(i),ratios[i]);
        }
        curve.createLUT();
    }
    public static int distance(int i){return MIN_DISTANCE+5*i;}
    public double[] values(){return ratios.clone();}
    public boolean matches(double[] values){return Arrays.equals(ratios,values);}
    public double atDistance(double inches){
        if(!Double.isFinite(inches)||inches<0)return 0;
        // FTCLib excludes exact endpoints. Return entered endpoint values directly, without extrapolation.
        if(inches<=MIN_DISTANCE)return ratios[0];
        if(inches>=MAX_DISTANCE)return ratios[COUNT-1];
        return Math.max(0,Math.min(1,curve.get(inches)));
    }
    public String javaDefaults(){
        StringBuilder result=new StringBuilder();
        for(int i=0;i<COUNT;i++)result.append("public static volatile double RATIO_")
                .append(distance(i)).append("_IN = ").append(Double.toString(ratios[i])).append(";\n");
        return result.toString();
    }
}
