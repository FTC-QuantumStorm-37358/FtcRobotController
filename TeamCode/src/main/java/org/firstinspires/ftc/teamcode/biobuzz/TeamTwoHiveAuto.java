package org.firstinspires.ftc.teamcode.biobuzz;

import java.util.List;
import java.util.ArrayList;
import org.firstinspires.ftc.teamcode.biobuzz.RobotIO.*;

/** Hardware Team Two: opposite-wall shots, independently verified own far Cell, Flower, park. */
public final class TeamTwoHiveAuto implements RobotController {
    public enum State { TO_HIVE, RETURN_STRAFE_TO_HIVE, RETURN_FORWARD_TO_HIVE, VERIFY_HIVE, SHOOTING, RETREAT_FROM_HIVE, ALIGN_FLOWER, TO_FLOWER, LOWER_FLOWER_ARM, PRESS_FLOWER, BACK_AWAY_FROM_FLOWER, RAISE_FLOWER_ARM, CLEAR_FLOWER, TO_OUTLET_LANE, TO_PICKUP, INTAKE, SETTLING, WAITING, PARK_TURN, PARK, PARK_CLEAR_BACK, PARK_CLEAR_SIDE, STOPPED, ERROR }
    private final RobotIO io;
    private final FieldLayout field;
    private final Navigator nav;
    private final AutonomousShooter shooter;
    private final FeedBatchEnd batchEnd=new FeedBatchEnd();
    private final ShootingAim.Alignment shootingAlignment=new ShootingAim.Alignment();
    private HiveVision hive,shotGate;
    private HiveShotGate centeredShotGate;
    private State state=State.STOPPED;
    private Pose current,destination,progressPose,parkVia;
    private boolean running,lastFeeding,batchFed,practiceTagLatched,flowerSequenceActive;
    private boolean collecting;
    private int alliance,batches;
    private double startAt,lastNow,stateAt,power,spinAt,feedTime,lastCommandAt,progressAt;
    private String message="",error="";
    public double spinUpSeconds=1,feedSeconds=3,parkingToleranceInches=2;
    /** First (preload) batch: final seconds that feed without waiting for flywheel speed (0 = off). */
    public double forceFeedLastSeconds=0;
    /** Bounded Flower collection before returning to the rear-facing wall shot. */
    public double flowerIntakeSeconds=4.0,latestReturnShotSeconds=17.0;
    /** Short mechanical-only waits; keep the Flower route fluent between drive legs. */
    // The lower dwell is intentionally longer than the raise dwell: the arm
    // must be fully down before the robot makes contact with the Flower.
    public double flowerArmLowerSeconds=.50,flowerArmRaiseSeconds=.35;
    /** Practice only: a fresh AprilTag admits a timed first batch without official Hive or inventory gating. */
    public boolean allowAnyFreshAprilTag=false;
    public boolean aimForShooting=false;
    public boolean colorPickupEnabled=false,collectBlue=true,collectRed=false;
    private int measuredBalls=-1,measuredPollen=-1;
    public TeamTwoHiveAuto(RobotIO io,FieldLayout field){this.io=io;this.field=field;shooter=new AutonomousShooter(field.hive[0]);nav=new Navigator(field,io::stopRequested);}
    public void start(int alliance,double power){
        if(alliance<0||alliance>1||!Double.isFinite(power)||power<0||power>1
                ||!Double.isFinite(spinUpSeconds)||spinUpSeconds<0||!Double.isFinite(feedSeconds)||feedSeconds<=0
                ||!Double.isFinite(parkingToleranceInches)||parkingToleranceInches<=0||parkingToleranceInches>3
                ||!Double.isFinite(forceFeedLastSeconds)||forceFeedLastSeconds<0||forceFeedLastSeconds>feedSeconds
                ||!Double.isFinite(flowerIntakeSeconds)||flowerIntakeSeconds<=0||flowerIntakeSeconds>8
                ||!Double.isFinite(flowerArmLowerSeconds)||flowerArmLowerSeconds<.15||flowerArmLowerSeconds>2
                ||!Double.isFinite(flowerArmRaiseSeconds)||flowerArmRaiseSeconds<.15||flowerArmRaiseSeconds>2
                ||!Double.isFinite(latestReturnShotSeconds)||latestReturnShotSeconds<8||latestReturnShotSeconds>=26)
            throw new IllegalArgumentException("Invalid Team Two configuration");
        this.alliance=alliance;this.power=power;startAt=lastNow=lastCommandAt=io.nowSeconds();running=true;
        shootingAlignment.reset();
        batches=0;collecting=false;lastFeeding=batchFed=practiceTagLatched=flowerSequenceActive=false;feedTime=0;spinAt=Double.NaN;current=progressPose=parkVia=null;error=message="";
        hive=new HiveVision(field,alliance);shotGate=new HiveVision(field,alliance);centeredShotGate=new HiveShotGate(field,alliance,true);nav.useScriptedRoute(true,alliance);
        // Team Two is placed directly at this wall shooting pose after Team One's
        // opening tilt. Begin verification immediately; do not route or idle first.
        enter(State.VERIFY_HIVE);
        message="At wall shooting start; await AprilTag then spin up";
        io.apply(new Outputs());
    }
    private void enter(State next){
        state=next;stateAt=io.nowSeconds();nav.reset();progressPose=current;progressAt=stateAt;
        // The flywheel may run only while the feeder is in an active shot.
        // Clear its spin timer as soon as the routine transitions to travel,
        // Flower handling, intake, waiting, or parking.
        if(next!=State.SHOOTING)spinAt=Double.NaN;
        // Each distinct wall-shot attempt begins with one fresh AprilTag
        // authorization; after that the timed feed stays latched.
        if(next==State.VERIFY_HIVE)shootingAlignment.reset();
        // The first wall batch holds the four preloads; the second load is unknown.
        if(next==State.SHOOTING)batchEnd.begin(io,batches==0);
        if(next==State.RETREAT_FROM_HIVE||next==State.ALIGN_FLOWER||next==State.TO_FLOWER
                ||next==State.LOWER_FLOWER_ARM||next==State.PRESS_FLOWER||next==State.BACK_AWAY_FROM_FLOWER
                ||next==State.RAISE_FLOWER_ARM||next==State.CLEAR_FLOWER||next==State.TO_OUTLET_LANE
                ||next==State.TO_PICKUP||next==State.INTAKE){flowerSequenceActive=true;}
        // After the first wall shot, keep the intake running through the
        // complete Flower route and return corridor.  It stops only once the
        // robot reaches the wall-shot location again (or parks/stops).
        if(next==State.RETREAT_FROM_HIVE||next==State.PRESS_FLOWER){collecting=true;}
        if(next==State.PARK||next==State.PARK_CLEAR_BACK||next==State.PARK_CLEAR_SIDE||next==State.TO_HIVE||next==State.ERROR||next==State.STOPPED){collecting=false;flowerSequenceActive=false;}
    }
    private void move(State next,Pose target){destination=target;enter(next);}
    public void stop(){running=false;state=State.STOPPED;lastFeeding=false;io.apply(new Outputs());}
    public boolean isRunning(){return running;}
    public State getState(){return state;}
    public boolean colorPickupActive(){
        // Team Two uses a fixed, taped Flower route. Camera steering can add
        // a corrective turn when it sees a pollen off-center, which is not
        // acceptable for this all-translation routine.
        return false;
    }
    public String lastError(){return error;}
    public double shooterTargetRpm(){return shooter.targetRpm();}
    public String status(){return state+String.format(java.util.Locale.ROOT," · %.1f / 30 s · ",io.nowSeconds()-startAt)+message
            +" · measured "+measuredPollen+" pollen / "+measuredBalls+" total · feed attempts "+batches+" / 2 · require FOUR pollen and own far Cell UP · start parking at 26 s; stop at 30 s";}
    public Pose destination(){return running&&(state==State.TO_HIVE||state==State.RETURN_STRAFE_TO_HIVE||state==State.RETURN_FORWARD_TO_HIVE||state==State.RETREAT_FROM_HIVE||state==State.ALIGN_FLOWER||state==State.TO_FLOWER||state==State.CLEAR_FLOWER||state==State.TO_OUTLET_LANE||state==State.TO_PICKUP||state==State.PARK)?destination:null;}
    public List<Pose> route(){return nav.route();}
    private void park(){
        lastFeeding=false;spinAt=Double.NaN;
        // Stay on the wall side of the Hive supports before heading up the alliance lane.
        // The long diagonal can graze a frame corner between navigation samples.
        parkVia=(alliance==0?current.y:-current.y)<-32
                ?new Pose(alliance==0?-56:56,alliance==0?-40:40,current.heading):null;
        Pose slot=field.teamTwoGardenSidePark[alliance];
        destination=new Pose(slot.x,slot.y,-Math.PI/2);
        enter(State.PARK_TURN);
        message="Parking: follow original route while turning toward -90 degrees";
    }
    private boolean parking(){
        return state==State.PARK_TURN||state==State.PARK||state==State.PARK_CLEAR_BACK||state==State.PARK_CLEAR_SIDE;
    }
    private boolean fullPollenLoad(Sensors s){return s.ballCount==4&&s.pollenCount==4;}
    private Pose flowerApproach(){return field.teamTwoFlowerTouch[alliance];}
    private int pipeline(){return state==State.RETREAT_FROM_HIVE||state==State.ALIGN_FLOWER||state==State.TO_FLOWER||state==State.LOWER_FLOWER_ARM||state==State.PRESS_FLOWER||state==State.BACK_AWAY_FROM_FLOWER||state==State.RAISE_FLOWER_ARM||state==State.CLEAR_FLOWER||state==State.TO_OUTLET_LANE||state==State.TO_PICKUP||state==State.INTAKE?1:0;}
    private Target flowerPollen(Vision vision,double now){
        if(!vision.fresh(now,1))return null;
        Target best=null;
        for(Target t:vision.targets)if(t.id<0&&"yellow".equals(t.color)&&Double.isFinite(t.tx)&&Double.isFinite(t.areaPercent)&&t.areaPercent>0
                &&(best==null||t.areaPercent>best.areaPercent))best=t;
        return best;
    }
    private void fail(String why){error=message=why;running=false;lastFeeding=false;state=State.ERROR;}
    /** Never abandon the routine for a transient fault; retry this same state. */
    private void recoverUntilPark(String why){
        error="";
        lastFeeding=false;
        message=why+"; retrying current Team Two state";
    }
    private boolean farCellReady(Sensors s,double now){
        // The robot is physically taped at the Team Two wall pose.  At that
        // position, accept any current official Hive ID group visible there;
        // do not require a particular far/near tag family diagnostic.
        Pose shot=field.teamTwoWallHive[alliance];
        if(current.distance(shot)>2.0||Math.abs(Pose.angle(current.heading-shot.heading))>Math.toRadians(4)
                ||!s.cameraConnected||!s.vision.fresh(now,0))return false;
        for(int[] group:field.nearTags)for(int id:group)for(Target target:s.vision.targets)if(target.id==id)return true;
        for(int[] group:field.farTags)for(int id:group)for(Target target:s.vision.targets)if(target.id==id)return true;
        return false;
    }
    private boolean freshPracticeTag(Sensors s,double now){return s.cameraConnected&&s.vision.fresh(now,0)&&s.vision.targets.length>0;}
    /** Only unique raised far-cluster observations can build shooting permission. */
    private Vision farTags(Vision vision){
        List<Target> selected=new ArrayList<Target>();
        for(int id:field.farTags[alliance])for(Target target:vision.targets)if(target.id==id){selected.add(target);break;}
        return new Vision(vision.valid&&!selected.isEmpty(),vision.pipeline,vision.capturedAt,selected.toArray(new Target[0]));
    }
    private void finishFeed(){
        batches++;lastFeeding=false;spinAt=Double.NaN;feedTime=0;
        if(batches==1){
            // Use three fixed, no-turn legs from the known wall-shot pose:
            // back away from the wall, strafe into the Flower lane, then
            // drive forward to the same front-facing intake standoff.
            move(State.RETREAT_FROM_HIVE,field.teamTwoHiveRetreat[alliance]);
            message="First load complete; back straight away from wall before Flower alignment";
        }
        else{enter(State.SETTLING);message="Second feed attempt complete; allow flight/settling, then wait for parking";}
    }
    private Outputs guardMove(Outputs out){
        if(out.forward==0&&out.strafeRight==0&&out.turnClockwise==0)return out;
        double dt=.06,h=Pose.angle(current.heading-out.turnClockwise*1.65*dt);
        Pose next=new Pose(current.x+(out.forward*Math.cos(h)+out.strafeRight*Math.sin(h))*25*dt,
                current.y+(out.forward*Math.sin(h)-out.strafeRight*Math.cos(h))*25*dt,h);
        if(!field.canRotate(current,h)||!field.clear(current,next,h)){
            // Slow near a wall/waypoint rather than rejecting a full-speed lookahead
            // beyond the target. Every reduced command still passes collision checks.
            for(double scale:new double[]{.5,.25,.125}){
                double sh=Pose.angle(current.heading-out.turnClockwise*scale*1.65*dt);
                Pose q=new Pose(current.x+(out.forward*Math.cos(sh)+out.strafeRight*Math.sin(sh))*scale*25*dt,
                        current.y+(out.forward*Math.sin(sh)-out.strafeRight*Math.cos(sh))*scale*25*dt,sh);
                if(field.canRotate(current,sh)&&field.clear(current,q,sh)){
                    out.forward*=scale;out.strafeRight*=scale;out.turnClockwise*=scale;return out;
                }
            }
            message="Route constrained; retrying current Team Two route";
            return new Outputs();
        }
        return out;
    }
    /** Controlled vector parking: no route planner can block the required 26-second park. */
    private Outputs directParkMove(Pose target){
        double dx=target.x-current.x,dy=target.y-current.y;
        double c=Math.cos(current.heading),s=Math.sin(current.heading);
        Outputs out=new Outputs();
        out.forward=FieldLayout.clip((dx*c+dy*s)*.11,.85);
        out.strafeRight=FieldLayout.clip((dx*s-dy*c)*.11,.85);
        double magnitude=Math.hypot(out.forward,out.strafeRight);
        if(magnitude>.85){out.forward*=.85/magnitude;out.strafeRight*=.85/magnitude;}
        return out;
    }
    /** Direct return to the known wall-shot pose after Flower collection. */
    private Outputs directHiveShotMove(Pose target){
        double dx=target.x-current.x,dy=target.y-current.y;
        double c=Math.cos(current.heading),s=Math.sin(current.heading);
        Outputs out=new Outputs();
        out.forward=FieldLayout.clip((dx*c+dy*s)*.11,.85);
        out.strafeRight=FieldLayout.clip((dx*s-dy*c)*.11,.85);
        double magnitude=Math.hypot(out.forward,out.strafeRight);
        if(magnitude>.85){out.forward*=.85/magnitude;out.strafeRight*=.85/magnitude;}
        // Team Two's taped path is translation-only. Do not rotate to correct
        // an odometry heading error during a return to the wall shot.
        out.turnClockwise=0;
        return out;
    }
    /**
     * Translate along the field X axis only.  This is the Flower-return
     * sideways leg: it intentionally holds the Y value captured after backing
     * away from the Flower and never commands a turn.  Transforming the
     * field-straight request into robot-relative drive commands prevents a
     * slightly imperfect heading from turning this into a diagonal move.
     */
    private Outputs strafeToWallShotLane(Pose target){
        double c=Math.cos(current.heading),s=Math.sin(current.heading);
        double xError=target.x-current.x;
        Outputs out=new Outputs();
        double fieldXPower=FieldLayout.clip(xError*.15,.85);
        // For a desired field displacement (x, 0):
        // forward=x*cos(heading), strafeRight=x*sin(heading).
        out.forward=fieldXPower*c;
        out.strafeRight=fieldXPower*s;
        out.turnClockwise=0;
        return out;
    }
    /** Translate forward only after the chassis is in the wall-shot lane. */
    private Outputs driveForwardToWallShot(Pose target){
        double c=Math.cos(current.heading),s=Math.sin(current.heading);
        double forward=(target.x-current.x)*c+(target.y-current.y)*s;
        Outputs out=new Outputs();
        out.forward=FieldLayout.clip(forward*.15,.95);
        return out;
    }
    public void tick(){
        Outputs out=new Outputs();
        if(!running){io.apply(out);return;}
        if(io.stopRequested()){stop();return;}
        try{
            double now=io.nowSeconds();
            if(!Double.isFinite(now)||now<lastNow){fail("Clock invalid");io.apply(out);return;}
            if(now-startAt>=30){running=false;message="30-second hard stop";io.apply(out);return;}
            Sensors s=io.readSensors();now=io.nowSeconds();
            if(io.stopRequested()){stop();return;}
            if(!Double.isFinite(now)||now<lastNow){fail("Clock invalid");io.apply(out);return;}lastNow=now;
            if(now-startAt>=30){running=false;message="30-second hard stop";io.apply(out);return;}
            boolean usablePose=s.pose!=null&&s.pose.finite()&&now-s.sampledAt>=0&&now-s.sampledAt<=.25;
            if(usablePose)current=s.pose;
            measuredBalls=s.ballCount;measuredPollen=s.pollenCount;double elapsed=now-startAt;
            // The scheduled park takes priority over a later bad sample. It uses the last
            // good pose, so a transient stale frame cannot prevent the 26-second fallback.
            if(elapsed>=26&&!parking()){
                if(current==null){message="Odometry unavailable; holding until a valid pose is received for parking";out.pipeline=pipeline();io.apply(out);return;}
                park();
            }
            if(current==null){message="Odometry unavailable; holding until a valid pose is received";out.pipeline=pipeline();io.apply(out);return;}
            if(!s.odometryValid||!usablePose){
                // The robot is stationary at the taped wall shot. Keep the
                // last good pose so a live AprilTag can start the shot instead
                // of pausing the autonomous for one stale Pinpoint read.
                boolean fixedShotState=state==State.VERIFY_HIVE||state==State.SHOOTING;
                boolean timedFlowerState=state==State.LOWER_FLOWER_ARM||state==State.PRESS_FLOWER
                        ||state==State.BACK_AWAY_FROM_FLOWER||state==State.RAISE_FLOWER_ARM
                        ||state==State.RETURN_STRAFE_TO_HIVE||state==State.RETURN_FORWARD_TO_HIVE
                        ||state==State.RETREAT_FROM_HIVE||state==State.ALIGN_FLOWER||state==State.TO_FLOWER;
                if(!fixedShotState&&!timedFlowerState){
                    message="Odometry stale; holding safely and retrying current Team 2 state";
                    out.pipeline=pipeline();io.apply(out);return;
                }
            }
            if(s.ballCount>=4)collecting=false;
            hive.update(s.vision,now);
            shotGate.update(farTags(s.vision),now);
            State before=state;double age=now-stateAt;
            switch(state){
                case TO_HIVE:
                    // This return leg has a fixed known destination. Use a
                    // direct controller rather than the route planner so it
                    // cannot report movement stalled or continue forward once
                    // the wall-shot pose is reached.
                    if(current.distance(destination)<=1.5
                            &&Math.abs(Pose.angle(current.heading-destination.heading))<=Math.toRadians(3)){
                        feedTime=0;spinAt=Double.NaN;lastFeeding=batchFed=false;
                        hive=new HiveVision(field,alliance);shotGate=new HiveVision(field,alliance);centeredShotGate=new HiveShotGate(field,alliance,true);
                        if(batches>0){
                            // The opening shot was already authorized by a live
                            // raised-Hive tag. Returning from the Flower does
                            // not need to rediscover that unchanged tilt.
                            // Start the flywheel in this same return cycle.
                            // The feeder still respects spinUpSeconds, but the
                            // robot no longer idles one loop at the shot pose.
                            practiceTagLatched=true;spinAt=now;enter(State.SHOOTING);
                            message="Back at wall shot after Flower; prior Hive authorization latched, spin up for return feed";
                        }else{enter(State.VERIFY_HIVE);message="Back at wall shooting pose; verify a current AprilTag";}
                    }else{
                        out=directHiveShotMove(destination);
                        message="Return directly to wall shooting pose";
                    }
                    break;
                case RETURN_STRAFE_TO_HIVE:
                    // After backing clear of the Flower, cross into the Hive's
                    // lane with zero forward or turn command. This cannot clip
                    // the Flower or steer the chassis into it.
                    if(Math.abs(destination.x-current.x)<=1.2||age>=2.5){
                        // Keep the arm down while backing and strafing so any
                        // loose pollen can still enter. Lift only here, just
                        // before the final straight drive to the wall shot.
                        enter(State.RAISE_FLOWER_ARM);
                        message=age>=2.5?"Flower return strafe timed out; raise intake, then drive straight to wall shot"
                                :"Wall-shot lane reached; raise intake immediately before final forward return";
                    }else{
                        out=strafeToWallShotLane(destination);
                        message="Return from Flower: strafe only into wall-shot lane";
                    }
                    break;
                case RETURN_FORWARD_TO_HIVE:
                    // The final leg is straight forward only, at the same fixed
                    // heading used for Flower intake and rear-facing shooting.
                    if(current.distance(destination)<=1.5||age>=2.5){
                        collecting=false;
                        feedTime=0;spinAt=now;lastFeeding=batchFed=false;
                        hive=new HiveVision(field,alliance);shotGate=new HiveVision(field,alliance);centeredShotGate=new HiveShotGate(field,alliance,true);
                        // This return follows a completed, tag-authorized first
                        // feed. Keep that authorization through the Flower loop
                        // so a momentary camera view cannot block the second feed.
                        practiceTagLatched=true;enter(State.SHOOTING);
                        message=age>=2.5?"Timed wall-shot return complete; prior Hive authorization latched for return feed"
                                :"Back at wall shot after Flower; prior Hive authorization latched for return feed";
                    }else{
                        out=driveForwardToWallShot(destination);
                        message="Return from Flower: drive straight forward to wall shooting pose";
                    }
                    break;
                case RETREAT_FROM_HIVE:
                    // Fixed wall-shot exit: no route search or heading turn can
                    // trap the robot in RETREAT_FROM_HIVE after the first feed.
                    if(current.distance(destination)<=1.5||age>=2.5){
                        move(State.ALIGN_FLOWER,field.teamTwoFlowerAlign[alliance]);
                        message="Hive retreat complete; strafe straight into the Flower lane";
                    }else{
                        out=directParkMove(destination);
                        message="After shooting: reverse/translate clear of Hive toward Flower lane";
                    }
                    break;
                case ALIGN_FLOWER:
                    if(current.distance(destination)<=1.5||age>=2.5){
                        enter(State.LOWER_FLOWER_ARM);
                        message="Flower lane reached; lower intake arm before approach";
                    }else{
                        // Match the return leg exactly: a pure field-X strafe
                        // with zero field-Y change and no turn command.
                        out=strafeToWallShotLane(destination);
                        message="After shooting: strafe straight into Flower lane";
                    }
                    break;
                case TO_FLOWER:
                    if(current.distance(destination)<=1.5||age>=2.5){
                        enter(State.PRESS_FLOWER);
                        message="At Flower with intake arm down; start timed intake contact";
                    }else{
                        // The Flower lane is already aligned. Use forward-only
                        // drive rather than a vector correction so an X error
                        // cannot become a small strafe/arc near the Flower.
                        out=driveForwardToWallShot(destination);
                        out.turnClockwise=0;
                        message="Flower approach: forward only, no turn or strafe";
                    }
                    break;
                case CLEAR_FLOWER:
                case TO_OUTLET_LANE:
                case TO_PICKUP:
                    out=nav.move(current,destination);
                    if(out==null){
                        out=new Outputs();
                        if(state==State.CLEAR_FLOWER){move(State.TO_OUTLET_LANE,field.teamTwoFlowerLane[alliance]);message="Back into the outlet lane without crossing released pollen";}
                        else if(state==State.TO_OUTLET_LANE){move(State.TO_PICKUP,field.teamTwoFlowerPickup[alliance]);message="Face incoming Flower pollen from the open lane";}
                        else{enter(State.INTAKE);message="Find yellow Flower pollen with Limelight; require four measured pollen";}
                    }else{
                        // If odometry is slightly off at the Flower, stop the
                        // route there after a bounded approach rather than
                        // backing up or hunting for an exact target pose.
                        if(state==State.TO_FLOWER&&age>=3.0){enter(State.PRESS_FLOWER);message="Flower approach complete; hold heading and drive forward intake";break;}
                        if(progressPose==null||current.distance(progressPose)>.25||Math.abs(Pose.angle(current.heading-progressPose.heading))>Math.toRadians(3)){
                            progressPose=current;progressAt=now;
                        }
                        if(now-progressAt>3)recoverUntilPark("Movement stalled");
                    }
                    break;
                case VERIFY_HIVE:
                    // Team Two is taped at this shot pose. It may wait for a
                    // tag, but must not drive or turn while the target is
                    // inaccurate. Five-plus visible tags authorizes the same
                    // shot through ShootingAim's both-Hives override.
                    if(aimForShooting&&!shootingAlignment.align(s,now,out,8.0,false)){
                        spinAt=Double.NaN;message="Aligning wall shot: need a fresh centered Hive AprilTag";break;
                    }
                    // At the taped wall shot, a current correct far-Hive ID is
                    // the firing permission. Do not make the preload shot
                    // depend on an optional inventory sensor reading.
                    if(allowAnyFreshAprilTag&&freshPracticeTag(s,now)){
                        practiceTagLatched=true;spinAt=now;enter(State.SHOOTING);
                        message="Practice tag detected; spin up and feed timed batch";
                    }else if(farCellReady(s,now)){
                        // Latch this verified current tag at shot start. The
                        // fixed timed feed then fires the four loaded pollen
                        // even if the intake inventory sensor is unavailable.
                        practiceTagLatched=true;spinAt=now;enter(State.SHOOTING);
                        message="Correct Hive AprilTag confirmed at wall shot; spin up and feed timed batch";
                    }else{
                        message="Waiting at wall shot: need a current correct Hive AprilTag";
                    }
                    break;
                case SHOOTING:
                    if(aimForShooting&&!shootingAlignment.align(s,now,out,8.0,false)){
                        spinAt=Double.NaN;lastFeeding=false;message="Feed paused: waiting for AprilTag aim to return";break;
                    }
                    // Admit a complete batch once. Counts naturally drop after each real shot;
                    // do not demand four remaining balls after the first ball has fired.
                    if(!practiceTagLatched&&!batchFed&&!fullPollenLoad(s)){spinAt=Double.NaN;enter(State.VERIFY_HIVE);message="Full load changed before feed; reverify four pollen";break;}
                    // The second wall shot is the final scoring opportunity.
                    // Once it has begun, keep it running for the complete timed
                    // window unless the 26-second parking override takes over.
                    // Inventory/RPM launch estimates can be early while pollen
                    // is still entering the feeder, so they must not end batch 2.
                    if(batches==0&&batchFed&&s.ballCount==0&&s.pollenCount==0){finishFeed();break;}
                    if(batches==0&&batchFed&&batchEnd.complete(io)){
                        finishFeed();message="Flywheel confirmed the opening batch launched; feed complete";break;
                    }
                    if(!practiceTagLatched&&(s.ballCount<0||s.pollenCount<0||s.ballCount!=s.pollenCount)){spinAt=Double.NaN;lastFeeding=false;message="Unknown/mixed inventory: shooter and feeder OFF";break;}
                    // Do not end the second timed batch just because the Hive
                    // changes state; this sequence is deliberately allowed to
                    // use its full time unless parking begins.
                    if(!practiceTagLatched&&!farCellReady(s,now)){
                        spinAt=Double.NaN;lastFeeding=false;message="Tag lost / stale / wrong Cell: shooter and feeder OFF";break;
                    }
                    if(lastFeeding)feedTime+=Math.min(.10,Math.max(0,now-lastCommandAt));
                    if(feedTime>=feedSeconds){
                        if(practiceTagLatched){finishFeed();message="Practice feed time complete";}
                        else recoverUntilPark("Feed timeout with pollen still measured; no assumed empty load");
                        break;
                    }
                    if(Double.isNaN(spinAt))spinAt=now;
                    out.shooterPower=shooter.command(current,power);
                    if(now-spinAt>=spinUpSeconds)out.feederPower=1;
                    // Final stretch of the preload window with a preload still inside: feed it anyway.
                    out.forceFeed=out.feederPower>0&&batchEnd.forceRemaining(io,feedTime,feedSeconds,forceFeedLastSeconds);
                    message="Fresh own far Cell UP; "+(out.feederPower>0?"timed feeding":"spinning up");
                    break;
                case PRESS_FLOWER:
                    // Keep the arm down and drive straight through three pickup passes.
                    double repeatStart = 1.50;
                    double reverseSeconds = .15;
                    double repeatForwardSeconds = 1.20;
                    double repeatCycle = reverseSeconds + repeatForwardSeconds;
                    if (age >= repeatStart + 2 * repeatCycle) {
                        enter(State.BACK_AWAY_FROM_FLOWER);
                        message = "Three Flower intake passes complete; back away";
                    } else {
                        out.intakePower = 1;
                        boolean reversing = age >= repeatStart
                                && (age - repeatStart) % repeatCycle < reverseSeconds;
                        out.forward = reversing ? -.16 : .40;
                        message = reversing ? "Flower intake: short reverse" : "Flower intake: forward pickup";
                    }
                    break;
                case LOWER_FLOWER_ARM:
                    // Motors remain stopped here at the alignment point, well
                    // away from the Flower. Lower before the final approach.
                    if(age>=flowerArmLowerSeconds){move(State.TO_FLOWER,flowerApproach());message="Flower arm down; drive straight forward toward Flower";}
                    break;
                case BACK_AWAY_FROM_FLOWER:
                    // Reverse farther while the Flower arm is still down. This
                    // sweeps loose pollen toward the intake before the return
                    // strafe and final wall-shot approach.
                    if(age>=1.00){
                        Pose wall=field.teamTwoWallHive[alliance];
                        move(State.RETURN_STRAFE_TO_HIVE,new Pose(wall.x,current.y,current.heading));
                        message="Clear of Flower; keep intake down while strafing into wall-shot lane";
                    }
                    else out.forward=-.25;
                    break;
                case RAISE_FLOWER_ARM:
                    // Raise only after the return strafe is complete, directly
                    // before the final forward leg to the wall-shot pose.
                    if(age>=flowerArmRaiseSeconds){
                        Pose wall=field.teamTwoWallHive[alliance];
                        move(State.RETURN_FORWARD_TO_HIVE,wall);
                        message="Flower arm raised; final straight drive to wall-shot pose";
                    }
                    break;
                case INTAKE:
                    if(fullPollenLoad(s)){move(State.TO_HIVE,field.teamTwoWallHive[alliance]);message="FOUR Flower pollen measured; return to wall and recheck tags";break;}
                    if(s.ballCount>=4){recoverUntilPark("Full inventory is not four pollen; cannot shoot mixed/unknown load");break;}
                    // Do not wander indefinitely around the Flower. Return for
                    // the second rear-facing shot while there is enough time;
                    // otherwise the normal parking deadline wins.
                    if(elapsed>=latestReturnShotSeconds){park();break;}
                    if(age>=flowerIntakeSeconds){move(State.TO_HIVE,field.teamTwoWallHive[alliance]);message="Flower intake window complete; return to rear-facing wall shot";break;}
                    if(!s.cameraConnected){message="Flower camera disconnected; drive/intake OFF";break;}
                    Target target=flowerPollen(s.vision,now);
                    if(target==null){
                        out.forward=.18;out.strafeRight=0;out.turnClockwise=0;
                        message="Flower intake: no camera target; continue slow straight sweep";
                    }else{
                        message="Flower intake: forward/lateral alignment only; no camera hunting turns";out.intakePower=1;
                        out.forward=target.areaPercent<2?.4:.22;
                        out.strafeRight=Math.abs(target.tx)>6?FieldLayout.clip(target.tx*.012,.15):0;
                        out.turnClockwise=0;
                        if(Math.abs(target.tx)>20)out.forward=0;
                    }
                    if(current.distance(field.teamTwoFlowerPickup[alliance])>30){
                        out.forward=.12;out.strafeRight=out.turnClockwise=0;
                        message="Flower intake sweep beyond nominal pickup point; continue straight until park";
                    }
                    break;
                case SETTLING:
                    if(age>=3.5){enter(State.WAITING);message="Scoring attempts complete; wait for parking";}
                    break;
                case WAITING:break;
                case PARK_TURN:
                    double headingError=Pose.angle(destination.heading-current.heading);
                    if(Math.abs(headingError)<=Math.toRadians(3)||age>=2.0){
                        enter(State.PARK);
                        message="Parking turn complete or timed out; drive to parking";
                    }else{
                        // Follow the original field-space parking route during
                        // the turn. The live heading converts its direction
                        // back to robot-relative motor commands.
                        Pose turnTarget=parkVia==null?destination:parkVia;
                        if(parkVia!=null&&current.distance(parkVia)<=parkingToleranceInches){
                            parkVia=null;
                            turnTarget=destination;
                        }
                        if(current.distance(turnTarget)>parkingToleranceInches)
                            out=directParkMove(turnTarget);
                        out.turnClockwise=-FieldLayout.clip(Math.toDegrees(headingError)*.035,.80);
                    }
                    break;
                case PARK:
                    Pose parkTarget=parkVia==null?destination:parkVia;
                    if(current.distance(parkTarget)<=parkingToleranceInches){
                        if(parkVia!=null){parkVia=null;message="Parking bypass reached; continue directly to parking";}
                        else{enter(State.PARK_CLEAR_BACK);message="Parking location reached; make tiny wall-clearance reverse";}
                    }else{out=directParkMove(parkTarget);message="26-second park: direct controlled drive to parking";}
                    break;
                case PARK_CLEAR_BACK:
                    // A deliberately tiny reverse after reaching the target
                    // keeps the chassis from resting against the wall.
                    if(age>=.28){enter(State.PARK_CLEAR_SIDE);message="Parking wall-clearance reverse complete; make tiny sideways clearance";}
                    else out.forward=-.12*Math.signum(Math.cos(current.heading-field.teamTwoWallHive[alliance].heading));
                    break;
                case PARK_CLEAR_SIDE:
                    // Keep the robot inside its parking half while releasing
                    // any wall contact. Alliance mirroring keeps the nudge
                    // directed inward on either side of the field.
                    if(age>=.12){running=false;message="Parked clear of wall: all outputs OFF";}
                    else out.strafeRight=(alliance==0?.10:-.10)*Math.signum(Math.cos(current.heading-field.teamTwoWallHive[alliance].heading));
                    break;
                default:break;
            }
            if(state!=before||!running){
                out=new Outputs();
                // Do not spend a control-loop cycle stationary at the wall
                // before the wheel begins accelerating for a return shot.
                // Feeding remains blocked by spinUpSeconds in SHOOTING.
                if(running&&state==State.SHOOTING&&current!=null)
                    out.shooterPower=shooter.command(current,power);
            }
            // Team 2 always begins from a taped, known wall-shot pose and
            // follows fixed legs. Do not suppress a commanded leg because the
            // generic collision look-ahead calls it constrained; retry/park
            // timing still protects the overall routine.
            out.pipeline=pipeline();
            // Do not carry flywheel/feed output into travel, Flower intake, or
            // parking. A new SHOOTING state must explicitly spin it up again.
            if(state!=State.SHOOTING){
                out.shooterPower=0;
                out.feederPower=0;
                out.forceFeed=false;
            }
            // Keep the intake active for the whole Team Two routine. It only
            // stops when parking (or STOP/error) disables all mechanism output.
            out.intakePower=running&&!parking()?1:0;
            if(state==before&&colorPickupActive()){
                ColorPickup.steer(s,now,out,collectBlue,collectRed);
                out=guardMove(out);
            }
            if(state!=State.PARK_TURN)out.turnClockwise=0;
            lastFeeding=out.feederPower>0;batchFed|=lastFeeding;lastCommandAt=now;
            if(io.stopRequested()){stop();return;}
            io.apply(out);
        }catch(java.util.concurrent.CancellationException e){stop();}
        catch(RuntimeException e){
            // A transient navigation/camera read fault must not terminate Team
            // Two before its scheduled park. Keep the state, retry on the next
            // loop, and let the 26-second park override remain in charge.
            error="";lastFeeding=false;
            message=state==State.PARK?"Parking transient fault; retrying direct parking drive"
                    :"Transient autonomous fault; retrying current Team Two state";
            io.apply(new Outputs());
        }
    }
}
