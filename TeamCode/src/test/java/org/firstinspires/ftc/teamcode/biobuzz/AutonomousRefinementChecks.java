package org.firstinspires.ftc.teamcode.biobuzz;

import java.lang.reflect.Method;
import org.firstinspires.ftc.teamcode.biobuzz.RobotIO.*;

/** PR53 Flower sequence/parking and Team One intake timing retained with shared shooter control. */
public final class AutonomousRefinementChecks {
    private static void check(boolean ok,String why){if(!ok)throw new AssertionError(why);}
    private static final class IO implements RobotIO {
        double now; Pose pose; Outputs out=new Outputs();
        public double nowSeconds(){return now;}
        public boolean stopRequested(){return false;}
        public Sensors readSensors(){return new Sensors(pose,now,true,true,-1,Vision.empty(1,now));}
        public void apply(Outputs o){out=o.copy();}
    }
    private static void enter(Object auto,Enum<?> state)throws Exception{
        Method method=auto.getClass().getDeclaredMethod("enter",state.getDeclaringClass());
        method.setAccessible(true);method.invoke(auto,state);
    }
    public static void main(String[] args)throws Exception{
        FieldLayout field=new FieldLayout();
        for(int alliance=0;alliance<2;alliance++){
            IO io=new IO();io.pose=field.teamTwoFlowerPickup[alliance];
            TeamTwoHiveAuto auto=new TeamTwoHiveAuto(io,field);auto.start(alliance,.495);
            io.now=10;enter(auto,TeamTwoHiveAuto.State.PRESS_FLOWER);
            double[] ages={.1,1.55,1.8,2.9,3.2};
            int[] signs={1,-1,1,-1,1};
            for(int i=0;i<ages.length;i++){
                io.now=10+ages[i];auto.tick();
                check(Math.signum(io.out.forward)==signs[i],"Three forward Flower passes with two reverse strokes");
                check(io.out.intakePower>0&&io.out.shooterPower==0&&io.out.feederPower==0,"Flower collects with shooter/feed OFF");
            }
            io.now=14.21;auto.tick();
            check(auto.getState()==TeamTwoHiveAuto.State.BACK_AWAY_FROM_FLOWER,"Three passes finish before return");
            io.now=26;auto.tick();
            check(auto.getState()==TeamTwoHiveAuto.State.PARK_TURN||auto.getState()==TeamTwoHiveAuto.State.PARK,"26-second parking overrides collection");
            check(io.out.shooterPower==0&&io.out.feederPower==0,"Parking stops shooter/feed");
            io.now=30;auto.tick();
            check(!auto.isRunning()&&io.out.forward==0&&io.out.strafeRight==0,"30-second hard stop");
            IO oneIo=new IO();oneIo.pose=field.garden[alliance];
            TeamOnePollenAuto one=new TeamOnePollenAuto(oneIo,field);one.start(alliance,.495);
            enter(one,TeamOnePollenAuto.State.TO_GARDEN);
            java.lang.reflect.Field collecting=TeamOnePollenAuto.class.getDeclaredField("collecting");collecting.setAccessible(true);
            check(!(boolean)collecting.get(one),"Team One intake OFF during Garden transit");
            enter(one,TeamOnePollenAuto.State.INTAKE_GARDEN);
            check((boolean)collecting.get(one),"Team One intake ON upon Garden arrival");
            one.stop();check(oneIo.out.shooterPower==0&&oneIo.out.intakePower==0,"STOP clears outputs");
        }
        System.out.println("Both alliances: three Flower passes, 26-second park, 30-second stop and Garden intake timing passed.");
    }
}
