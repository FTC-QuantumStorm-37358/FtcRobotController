package org.firstinspires.ftc.teamcode.quantumstorm.Auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.biobuzz.AutoDebugSnapshot;
import org.firstinspires.ftc.teamcode.biobuzz.FieldLayout;
import org.firstinspires.ftc.teamcode.biobuzz.RobotIO;
import org.firstinspires.ftc.teamcode.biobuzz.RobotController;
import org.firstinspires.ftc.teamcode.biobuzz.ShootingAim;
import org.firstinspires.ftc.teamcode.biobuzz.TeamOnePollenAuto;
import org.firstinspires.ftc.teamcode.biobuzz.TeamTwoHiveAuto;
import org.firstinspires.ftc.teamcode.quantumstorm.Vision.TeamOneLimelight;
import org.firstinspires.ftc.teamcode.biobuzz.RobotIO.*;
import org.firstinspires.ftc.teamcode.biobuzz.AutoStateMachine.Routine;
import org.firstinspires.ftc.teamcode.biobuzz.ftc.SafeShutdown;
import org.firstinspires.ftc.teamcode.quantumstorm.Constants;
import org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics.*;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.quantumstorm.Dashboard.ShooterDashboard;
import org.firstinspires.ftc.teamcode.quantumstorm.DriveChain.MecanumDrive;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.FlowerIntake;
import org.firstinspires.ftc.teamcode.quantumstorm.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.quantumstorm.Shooter.TableShooterCalibration;
import org.firstinspires.ftc.teamcode.quantumstorm.Sensors.PinpointOdometry;
import org.firstinspires.ftc.teamcode.quantumstorm.Sensors.PollenInventory;

/** Team One recovers pollen; Team Two gates opposite-wall shots on live own-Hive tags.
 * Calibrate start, Pinpoint offsets/directions, waypoints and shooter RPM.
 * Unknown inventory uses bounded attempts, never invented ball counts.
 */

public final class AutoStateMachine implements AutoCloseable {
    private final LinearOpMode opMode;
    private final AutoStartPosition position;
    private final MecanumDrive drive;
    private final PinpointOdometry odometry;
    private final Shooter shooter;
    private final TableShooterCalibration shotGeometry=TableShooterCalibration.live();
    private final Intake intake;
    private final FlowerIntake flowerIntake;
    private final ElapsedTime clock=new ElapsedTime();
    private final RobotController routine;
    private final TeamOneLimelight camera;
    private final PollenInventory inventory;
    private final RobotIO robotIO;
    private Sensors debugSensors;
    private Outputs debugOutputs=new Outputs();
    private String debugReadError="";
    /** Last four real spindexer pulses: command multiplier, target RPM, actual RPM. */
    /** Last eight real spindexer pulses: multiplier, target RPM, actual RPM, timeout flag, match time. */
    private final double[][] lastShotLog=new double[8][5];
    private int lastShotCount;
    private boolean feederPulseWasActive;
    /** Feed batches by match time: first and last feed request, detected launches at the start. */
    private final double[][] feedBatches=new double[4][3];
    private int feedBatchCount;
    private double lastFeedRequestAt=Double.NEGATIVE_INFINITY;
    private boolean closed;
    private DiagnosticRecorder diagnostics;
    private long previousDiagnosticLoopNs;
    private double maxDiagnosticLoopMs;
    private final boolean robotRelative;
    private final boolean teamOneBackup;
    private final org.firstinspires.ftc.teamcode.biobuzz.MirroredHiveTags mirroredTags;

    /** Canonical frame is re-anchored at the same physical role start on either alliance. */
    public AutoStateMachine(LinearOpMode opMode,boolean teamTwo){
        this(opMode,teamTwo,false);
    }
    /** Team One contingency: two Garden strokes, teammate's wall shot, then park. */
    public AutoStateMachine(LinearOpMode opMode,boolean teamTwo,boolean teamOneBackup){
        this(opMode,teamTwo?AutoStartPosition.RED_2:AutoStartPosition.RED_1,teamTwo?Routine.TEAM_TWO:Routine.TEAM_ONE,true,teamOneBackup);
    }
    private String label(){return robotRelative?(teamOneBackup?"Team 1 Backup Auto":position==AutoStartPosition.RED_2?"Team 2 Auto":"Team 1 Auto")+" (robot-relative)":position.label;}

    public AutoStateMachine(LinearOpMode opMode,AutoStartPosition position) {
        this(opMode,position,position==AutoStartPosition.RED_2||position==AutoStartPosition.BLUE_2?Routine.TEAM_TWO:Routine.TEAM_ONE);
    }
    public AutoStateMachine(LinearOpMode opMode,AutoStartPosition position,Routine selectedRoutine) {
        this(opMode,position,selectedRoutine,false,false);
    }
    private AutoStateMachine(LinearOpMode opMode,AutoStartPosition position,Routine selectedRoutine,boolean robotRelative,boolean teamOneBackup) {
        SystemLogCapture.start();
        opMode.telemetry=ShooterDashboard.initialize(opMode.telemetry);
        this.opMode=opMode;this.position=position;this.robotRelative=robotRelative;this.teamOneBackup=teamOneBackup;
        int alliance=position==AutoStartPosition.RED_1||position==AutoStartPosition.RED_2?0:1;
        FieldLayout field=new FieldLayout();Pose start=field.roleStart(alliance,selectedRoutine==Routine.TEAM_TWO);
        mirroredTags=robotRelative&&selectedRoutine!=Routine.FULL?new org.firstinspires.ftc.teamcode.biobuzz.MirroredHiveTags(field,selectedRoutine==Routine.TEAM_TWO):null;
        initStage("Initializing drive motors");
        drive=new MecanumDrive(opMode.hardwareMap);
        initStage("Initializing odometry_1: verify Pinpoint wiring/configuration");
        odometry=new PinpointOdometry(opMode.hardwareMap,new Pose2D(DistanceUnit.INCH,start.x,start.y,AngleUnit.RADIANS,start.heading));
        initStage("Initializing shooter and intake; OFF until START");
        shooter=new Shooter(opMode.hardwareMap);intake=new Intake(opMode.hardwareMap);
        if (selectedRoutine == Routine.TEAM_ONE && !teamOneBackup) shooter.enableBrakeOnStop();
        initStage("Initializing flower_servo: arm LIFTS now");
        flowerIntake=new FlowerIntake(opMode.hardwareMap);flowerIntake.lift();
        field.upperTagHeight=selectedRoutine==Routine.TEAM_TWO?Constants.TEAM_TWO_UPPER_TAG_HEIGHT_IN:Constants.TEAM_ONE_UPPER_TAG_HEIGHT_IN;
        field.lowerTagHeight=selectedRoutine==Routine.TEAM_TWO?Constants.TEAM_TWO_LOWER_TAG_HEIGHT_IN:Constants.TEAM_ONE_LOWER_TAG_HEIGHT_IN;
        camera=selectedRoutine==Routine.FULL?null:new TeamOneLimelight(opMode.hardwareMap,clock::seconds,selectedRoutine==Routine.TEAM_TWO);
        inventory=selectedRoutine==Routine.FULL?null:new PollenInventory(opMode.hardwareMap);
        robotIO=new RobotIO(){
            private boolean stopped;
            public boolean stopRequested(){return opMode.isStopRequested()||Thread.currentThread().isInterrupted();}
            public double nowSeconds(){return clock.seconds();}
            // Flywheel launch detection lets a feed batch end once its balls are gone.
            public int detectedShots(){return Constants.AUTO_END_FEED_ON_DETECTED_SHOTS?shooter.getDetectedShots():-1;}
            public int emptyFeedPulses(){return Constants.AUTO_END_FEED_ON_DETECTED_SHOTS?shooter.getEmptyPulseStreak():-1;}
            public Sensors readSensors(){
                odometry.update();double now=clock.seconds();
                Pose pose=new Pose(odometry.getX(),odometry.getY(),odometry.getPose().getHeading(AngleUnit.RADIANS));
                Vision vision=camera==null?Vision.empty(0,now):camera.read(now);
                if(mirroredTags!=null){
                    Pose shot=selectedRoutine==Routine.TEAM_TWO?field.teamTwoWallHive[0]:field.hive[0];
                    boolean atShot=pose.distance(shot)<=1&&Math.abs(Pose.angle(pose.heading-shot.heading))<=Math.toRadians(2);
                    Vision normalized=mirroredTags.normalize(vision,now,atShot);
                    // Practice still feeds from any fresh tag, but keep the strict
                    // detector alive for telemetry so Red/Blue family diagnosis is
                    // possible before the match switch is turned off.
                    // The backup routine deliberately uses the Team Two wall
                    // pose after a Team One start.  Its follow-up shot needs a
                    // simple live-tag confirmation there, not the Team One
                    // start-pose family filter.
                    // Team Two and the backup use their own direct far-Hive ID
                    // check at the Team Two wall pose. Do not discard those raw
                    // IDs merely because the optional family diagnostic is not
                    // yet locked.
                    // Normal Team 1's post-shot branch intentionally decides
                    // from any live centered tag (or five-plus tags), not a
                    // family-filtered replacement. Keep the raw camera frame
                    // there so its tx/ty and tag count remain usable.
                    boolean normalTeamOnePostShot=routine instanceof TeamOnePollenAuto
                            &&((TeamOnePollenAuto)routine).getState()==TeamOnePollenAuto.State.POST_SHOT_TAG_WAIT;
                    if(!Constants.PRACTICE_ALLOW_ANY_FRESH_APRILTAG&&!teamOneBackup
                            &&selectedRoutine!=Routine.TEAM_TWO&&!normalTeamOnePostShot)vision=normalized;
                }
                if(shootingAlignmentActive()){
                    boolean farCell=routine instanceof TeamTwoHiveAuto
                            ||((TeamOnePollenAuto)routine).getState()!=TeamOnePollenAuto.State.SHOOTING;
                    vision=ShootingAim.centerOnHive(vision,farCell?field.farTags:field.nearTags,robotRelative?-1:alliance);
                }
                PollenInventory.Sample count=inventory==null?null:inventory.read();
                debugSensors=new Sensors(pose,now,odometry.isValid(),camera!=null&&camera.connected(),count==null?-1:count.total,count==null?-1:count.pollen,vision);
                debugReadError="";return debugSensors;
            }
            public void apply(Outputs o){
                // The routine selects target RPM. Update motor feedback
                // every loop; battery compensation changes output power, not target RPM.
                double shooterMultiplier=o.shooterPower;
                debugOutputs=o.copy();
                debugOutputs.shooterPower=shooterMultiplier;
                if(stopRequested()||o.forward==0&&o.strafeRight==0&&o.turnClockwise==0&&o.shooterPower==0&&o.feederPower==0&&o.intakePower==0){
                    if(!stopped){stopped=true;SafeShutdown.run(drive::stop,shooter::stop,intake::stop);}
                    // Stop actuators BEFORE any camera SDK call, including a pipeline transition.
                    if(camera!=null&&!stopRequested())selectCamera(o);
                    return;
                }
                stopped=false;
                drive.drive(o.forward*Constants.AUTO_FORWARD_POWER_SIGN,o.strafeRight,o.turnClockwise);
                double matchTime=clock.seconds();
                if(shooterMultiplier==0)shooter.stop();
                else if(!shooter.apply(shooterMultiplier,o.feederPower,matchTime<Constants.AUTO_LAST_FEED_START_SEC,o.forceFeed)){
                    debugOutputs.shooterPower=debugOutputs.feederPower=0;
                }
                if(o.feederPower>0){
                    // A feed request after a 1.5 s gap begins a new batch (spin-up alone is 1 s).
                    if(matchTime-lastFeedRequestAt>1.5&&feedBatchCount<feedBatches.length){
                        feedBatches[feedBatchCount][0]=matchTime;
                        feedBatches[feedBatchCount][2]=shooter.getDetectedShots();
                        feedBatchCount++;
                    }
                    lastFeedRequestAt=matchTime;
                    if(feedBatchCount>0)feedBatches[feedBatchCount-1][1]=matchTime;
                }
                boolean feederPulse=shooter.isFeederPulseActive();
                if(feederPulse&&!feederPulseWasActive){
                    int slot=lastShotCount%lastShotLog.length;
                    lastShotLog[slot][0]=shooterMultiplier;
                    lastShotLog[slot][1]=shooter.getTargetRpm();
                    lastShotLog[slot][2]=shooter.getMeasuredRpm();
                    lastShotLog[slot][3]=shooter.wasLastPulseForced()?1:0;
                    lastShotLog[slot][4]=matchTime;
                    lastShotCount++;
                }
                feederPulseWasActive=feederPulse;
                intake.setPower(o.intakePower*Constants.INTAKE_POWER);
                if(camera!=null&&!stopRequested())selectCamera(o);
            }
        };
        RobotIO io=robotIO;
        opMode.telemetry.setMsTransmissionInterval(100);
        if(selectedRoutine==Routine.TEAM_ONE){
            TeamOnePollenAuto one=new TeamOnePollenAuto(io,field);
            one.spinUpSeconds=Constants.AUTO_SHOOTER_SPINUP_SEC;one.feedSeconds=Constants.AUTO_TEAM_ONE_FEED_TIME_SEC;
            one.observationHeadingOffsetRadians=Math.toRadians(Constants.TEAM_ONE_TAG_VIEW_TURN_DEG);
            one.surveyBeforePickup=false;
            one.gardenAdvanceInches=Constants.AUTO_GARDEN_ADVANCE_IN;
            one.gardenAdvanceSeconds=Constants.AUTO_GARDEN_ADVANCE_SEC;
            one.gardenAdvancePower=.60;
            one.gardenFirstPassSeconds=Constants.AUTO_GARDEN_FIRST_PASS_SEC;
            // Both normal Team 1 post-shot branches need enough reserve to
            // reach the final parking target after Garden work.
            // Keep the initial reverse short so the following strafe begins
            // clear of the Flower; higher transit power preserves time for
            // the return shot.
            one.gardenStagingOffsetInches=8.0;
            one.gardenTransitPower=.80;
            one.gardenRetryTransitPower=Constants.AUTO_GARDEN_RETRY_TRANSIT_POWER;
            one.parkStopEarlierInches=Constants.AUTO_PARK_STOP_EARLIER_IN;
            one.forceFeedLastSeconds=Constants.AUTO_FORCE_FEED_LAST_SEC;
            one.retryForceFeedLastSeconds=Constants.AUTO_TEAM_ONE_RETRY_FORCE_FEED_LAST_SEC;
            one.gardenRepositionPower=.60;
            one.gardenIntakeHeadingRadians=Math.toRadians(Constants.TEAM_ONE_GARDEN_INTAKE_HEADING_DEG);
            one.allowAnyFreshAprilTag=Constants.PRACTICE_ALLOW_ANY_FRESH_APRILTAG;
            // Team 1 begins at a taped, fixed preload-shot pose. A missing tx
            // must not prevent its opening four-pollen feed. The backup still
            // uses AprilTag aim at the second, Team Two wall-shot position.
            one.aimForShooting=false;
            one.colorPickupEnabled=true;
            // Keep the incoming Limelight options available, but disabled for
            // the established taped autonomous route until they are tuned.
            one.gardenYellowWindowEnabled=false;
            one.translationPowerMultiplier=1;
            one.useTeamTwoFollowUpShot=false;
            one.backupFallbackToTeamTwoShot=teamOneBackup;
            one.gardenPassLimit=teamOneBackup?2:0;
            routine=one;
        }else if(selectedRoutine==Routine.TEAM_TWO){
            TeamTwoHiveAuto two=new TeamTwoHiveAuto(io,field);
            two.spinUpSeconds=Constants.AUTO_SHOOTER_SPINUP_SEC;two.feedSeconds=Constants.AUTO_TEAM_TWO_FEED_TIME_SEC;
            two.forceFeedLastSeconds=Constants.AUTO_FORCE_FEED_LAST_SEC;
            two.allowAnyFreshAprilTag=Constants.PRACTICE_ALLOW_ANY_FRESH_APRILTAG;
            // Team 2 is taped at its wall-shot pose. While waiting for the
            // Hive to be tilted, it must remain completely still; the live
            // AprilTag check below authorizes shooting without auto-turning.
            two.aimForShooting=true;
            two.colorPickupEnabled=true;
            routine=two;
        }else{
            org.firstinspires.ftc.teamcode.biobuzz.AutoStateMachine two=new org.firstinspires.ftc.teamcode.biobuzz.AutoStateMachine(io,field,false,selectedRoutine,false,false);
            two.parkingToleranceInches=2.0;two.waitUntilParkTime=true;routine=two;
        }
        opMode.telemetry.addData("Autonomous",label());
        if(robotRelative)opMode.telemetry.addLine("No alliance selection: place at the matching Team 1/2 start on either side. Coordinates use a local route reference, not absolute field color.");
        opMode.telemetry.addData(robotRelative?"Local route reference":"Required start","X %.3f, Y %.3f in, heading %.1f deg",start.x,start.y,Math.toDegrees(start.heading));
        opMode.telemetry.addData("Autonomous role",selectedRoutine);
        opMode.telemetry.addData("Drive forward power sign",Constants.AUTO_FORWARD_POWER_SIGN);
        opMode.telemetry.addLine("Start FRONT toward wall, rear shooter toward Hive. Retreat BACKWARD into the field after shooting.");
        opMode.telemetry.addLine(selectedRoutine==Routine.TEAM_TWO?"Team 2: START at opposite-wall shot beside Flower, FRONT to wall / REAR to Hive. Shoot -> Flower -> pickup -> second shot -> park.":teamOneBackup?"Team 1 backup: preloads -> two Garden intake passes -> Team 2 wall shot -> park by 26 s.":"Team 1: preloads -> Garden pollen intake -> start-side-half park by 26 s.");
        opMode.telemetry.addLine("LIVE shooter/feed/intake after START. Load four pollen; clear the robot and firing path.");
        opMode.telemetry.addLine(inventory==null?"Inventory unknown: timed attempts do not invent ball counts.":inventory.status());
        opMode.telemetry.addLine("Intake ON from pickup departure until four measured pieces or parking. Unknown counts are not assumed full.");
        opMode.telemetry.addLine("Garden: bounded slow forward intake stroke, then stationary wait for parking.");
        if(selectedRoutine==Routine.TEAM_TWO){Pose park=field.teamTwoGardenSidePark[alliance];opMode.telemetry.addData("Team Two shooting-side-half park","X %.1f, Y %.1f in",park.x,park.y);}
        if(selectedRoutine==Routine.TEAM_ONE){Pose park=field.teamOneStartSidePark[alliance];opMode.telemetry.addData("Team One start-side-half park","X %.1f, Y %.1f in; nearest starting wall",park.x,park.y);}
        if(selectedRoutine==Routine.TEAM_TWO){Pose shot=field.teamTwoWallHive[alliance];opMode.telemetry.addData("Team Two wall shot","X %.2f, Y %.2f in, heading %.1f deg",shot.x,shot.y,Math.toDegrees(shot.heading));}
        opMode.telemetry.addLine("Parking: within 2 inches -> all outputs OFF; no final heading correction.");
        opMode.telemetry.addLine("Calibrate start, odometry and drive speed; physical arrival times may differ.");
        diagnostics=FtcDiagnostics.open(label());
        diagnostics.record("RobotDiag",String.format(Locale.US,"event=START_REFERENCE x=%.3f y=%.3f heading=%.3f robotRelative=%s",
                start.x,start.y,Math.toDegrees(start.heading),robotRelative));
        opMode.telemetry.update();
    }

    private void initStage(String message){
        if(opMode.isStopRequested()||Thread.currentThread().isInterrupted())throw new java.util.concurrent.CancellationException("INIT cancelled");
        opMode.telemetry.addData("Startup",message);opMode.telemetry.update();
        com.qualcomm.robotcore.util.RobotLog.ii("BioBuzzInit",message);
    }

    private String lastError(){
        if(routine instanceof TeamOnePollenAuto)return ((TeamOnePollenAuto)routine).lastError();
        if(routine instanceof TeamTwoHiveAuto)return ((TeamTwoHiveAuto)routine).lastError();
        return ((org.firstinspires.ftc.teamcode.biobuzz.AutoStateMachine)routine).lastError();
    }

    /** Keep the Flower slider down from the post-shot retreat through pollen intake. */
    private void updateFlowerIntakeArm(){
        if(!(routine instanceof TeamTwoHiveAuto)){flowerIntake.lift();return;}
        TeamTwoHiveAuto.State state=(TeamTwoHiveAuto.State)routine.getState();
        switch(state){
            case LOWER_FLOWER_ARM:
            case TO_FLOWER:
            case PRESS_FLOWER:
            case BACK_AWAY_FROM_FLOWER:
            case RETURN_STRAFE_TO_HIVE:
                flowerIntake.drop();
                break;
            default:
                flowerIntake.lift();
                break;
        }
    }

    /** Samples sensors during INIT without ticking autonomous or commanding motors. */
    public void updateInitTelemetry(){
        if(opMode.isStopRequested()||Thread.currentThread().isInterrupted())return;
        try{robotIO.readSensors();}
        catch(java.util.concurrent.CancellationException e){throw e;}
        catch(RuntimeException e){debugSensors=null;debugReadError=e.getMessage()==null?e.getClass().getSimpleName():e.getMessage();}
        opMode.telemetry.addData("Autonomous",label());
        opMode.telemetry.addData("State","INIT - keep robot still for odometry calibration");
        addDebugTelemetry();opMode.telemetry.update();
    }
    private void addDebugTelemetry(){
        logDiagnostics(false);
        if(diagnostics!=null)opMode.telemetry.addData("Saved diagnostics",diagnostics.status());
        opMode.telemetry.addData("Saved system logs",SystemLogCapture.status());
        ShooterDashboard.addTelemetry(opMode.telemetry);
        double now=clock.seconds();
        if(camera!=null)camera.addTelemetry(opMode.telemetry,now,debugOutputs.shooterPower>0||debugOutputs.feederPower>0,
                debugSensors==null?Vision.empty(0,now):debugSensors.vision);
        opMode.telemetry.addData("Current location",AutoDebugSnapshot.pose(debugSensors));
        opMode.telemetry.addData("Coordinate frame",robotRelative?"LOCAL role reference; inches; heading CCW from +X. Not absolute alliance coordinates.":"Field X/Y inches; heading CCW from +X");
        opMode.telemetry.addData("Odometry sample",debugSensors!=null&&debugSensors.odometryValid?"VALID":"INVALID / UNAVAILABLE - do not trust last known pose");
        Pose target=routine.destination();
        opMode.telemetry.addData("Destination",target==null?"None - stationary state":String.format(java.util.Locale.US,"X %.1f, Y %.1f in, heading %.1f deg",target.x,target.y,Math.toDegrees(target.heading)));
        if(target!=null&&debugSensors!=null)opMode.telemetry.addData("Distance to target (in)","%.1f",debugSensors.pose.distance(target));
        opMode.telemetry.addData("Drive request F / right / CW","%.2f / %.2f / %.2f",debugOutputs.forward,debugOutputs.strafeRight,debugOutputs.turnClockwise);
        opMode.telemetry.addData("Shooter RPM multiplier / spindexer / intake","%.3f / %.2f / %.2f",debugOutputs.shooterPower,debugOutputs.feederPower,debugOutputs.intakePower);
        opMode.telemetry.addData("Shooter RPM actual / target","%.0f / %.0f",shooter.getMeasuredRpm(),shooter.getTargetRpm());
        shooter.addTelemetry(opMode.telemetry);
        if(Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED&&debugSensors!=null&&debugSensors.odometryValid&&debugSensors.pose!=null){
            Pose pose=debugSensors.pose;
            TableShooterCalibration.Solution shot=shotGeometry.atPose(pose.x,pose.y,Math.toDegrees(pose.heading));
            if(shot.ready())opMode.telemetry.addData("Shooter-to-hive distance (in)","%.2f",shot.distanceInches);
        }
        opMode.telemetry.addData("Shooter at speed (feed gate)",shooter.describeReadiness());
        opMode.telemetry.addData("Launch detection",shooter.describeLaunches());
        opMode.telemetry.addData("Match time (s)","%.1f",clock.seconds());
        for(int i=0;i<feedBatchCount;i++){
            int launchesAfter=i+1<feedBatchCount?(int)feedBatches[i+1][2]:shooter.getDetectedShots();
            opMode.telemetry.addData("Feed batch "+(i+1),"%.1f-%.1f s, %d launches detected",
                    feedBatches[i][0],feedBatches[i][1],launchesAfter-(int)feedBatches[i][2]);
        }
        opMode.telemetry.addData("Auto shot command","%.2f multiplier / %.0f RPM",debugOutputs.shooterPower,debugOutputs.shooterPower*Constants.SHOOTER_BASE_RPM);
        for(int i=0;i<Math.min(lastShotCount,lastShotLog.length);i++){
            int slot=(lastShotCount-Math.min(lastShotCount,lastShotLog.length)+i)%lastShotLog.length;
            double[] shot=lastShotLog[slot];
            opMode.telemetry.addData("Pulse "+(i+1)+" at "+String.format(java.util.Locale.US,"%.1f s",shot[4])+" target / actual",
                    "%.0f / %.0f RPM%s",shot[1],shot[2],shot[3]>0?" (timeout)":"");
        }
        opMode.telemetry.addData("Flower intake","%s %.0f deg",flowerIntake.isDown()?"DOWN":"UP",flowerIntake.getAngle());
        opMode.telemetry.addData("Measured pieces",debugSensors==null||debugSensors.ballCount<0?"UNKNOWN":debugSensors.ballCount+" / 4");
        opMode.telemetry.addData("Measured pollen",debugSensors==null||debugSensors.pollenCount<0?"UNKNOWN":debugSensors.pollenCount+" / 4");
        if(camera!=null)opMode.telemetry.addData("Camera status",camera.cachedStatus());
        if(!debugReadError.isEmpty())opMode.telemetry.addData("Sensor read error",debugReadError);
        odometry.addTelemetry(opMode.telemetry);
    }

    private void logDiagnostics(boolean force) {
        if(diagnostics==null)return;
        long tick=System.nanoTime();
        if(previousDiagnosticLoopNs!=0)maxDiagnosticLoopMs=Math.max(maxDiagnosticLoopMs,(tick-previousDiagnosticLoopNs)/1e6);
        previousDiagnosticLoopNs=tick;
        String phase=closed?"STOP":opMode.isStarted()?"RUN":"INIT";
        String state=phase+":"+routine.getState()+":"+shooter.isFeederPulseActive()+":"+shooter.getTargetRpm()
                +":"+odometry.isValid()+":"+odometry.getStatus()+":"+lastError()+":"+debugReadError;
        if(!force&&!diagnostics.due(state))return;
        Pose destination=routine.destination();
        Vision vision=debugSensors==null?null:debugSensors.vision;
        StringBuilder tags=new StringBuilder();
        if(vision!=null)for(Target tag:vision.targets){
            if(tags.length()>0)tags.append(';');
            tags.append(String.format(Locale.US,"%d:%.2f:%.2f:%.2f",tag.id,tag.tx,tag.ty,tag.heightInches));
        }
        String fields=String.format(Locale.US,
                "schema=2 mode=auto phase=%s state=%s source=%s matchSec=%.3f robotRelative=%s "
                +"poseValid=%s pinpoint=%s x=%.3f y=%.3f heading=%.3f multiplier=%.6f "
                +"destinationX=%.3f destinationY=%.3f destinationHeading=%.3f "
                +"driveForward=%.3f driveRight=%.3f driveCW=%.3f feedRequest=%.3f forceFeed=%s intakeRequest=%.3f flowerDeg=%.1f "
                +"cameraConnected=%s cameraValid=%s frameAvailable=%s cameraAgeSec=%.3f pipeline=%d cameraTx=%.3f tags=%s "
                +"ballCount=%d pollenCount=%d sensorAgeSec=%.3f maxLoopMs=%.1f lastError=\"%s\" sensorReadError=\"%s\" ",
                phase,routine.getState(),Constants.SHOOTER_DISTANCE_ADJUSTMENT_ENABLED?"compiled":"fixed",clock.seconds(),robotRelative,
                odometry.isValid(),odometry.getStatus(),odometry.getX(),odometry.getY(),odometry.getHeading(),debugOutputs.shooterPower,
                destination==null?Double.NaN:destination.x,destination==null?Double.NaN:destination.y,
                destination==null?Double.NaN:Math.toDegrees(destination.heading),
                debugOutputs.forward,debugOutputs.strafeRight,debugOutputs.turnClockwise,debugOutputs.feederPower,
                debugOutputs.forceFeed,debugOutputs.intakePower,flowerIntake.getAngle(),
                debugSensors!=null&&debugSensors.cameraConnected,vision!=null&&vision.valid,vision!=null&&vision.frameAvailable,
                vision==null?Double.NaN:clock.seconds()-vision.capturedAt,vision==null?-1:vision.pipeline,
                vision==null?Double.NaN:vision.tx,tags.length()==0?"NONE":tags,
                debugSensors==null?-1:debugSensors.ballCount,debugSensors==null?-1:debugSensors.pollenCount,
                debugSensors==null?Double.NaN:clock.seconds()-debugSensors.sampledAt,maxDiagnosticLoopMs,lastError(),debugReadError)
                +shooter.diagnosticFields()+" "+drive.diagnosticFields();
        maxDiagnosticLoopMs=0;
        diagnostics.record("ShooterDiag",fields);
        com.qualcomm.robotcore.util.RobotLog.ii("ShooterDiag",fields);
    }

    private boolean shootingAlignmentActive(){
        if(routine instanceof TeamOnePollenAuto){
            TeamOnePollenAuto.State state=((TeamOnePollenAuto)routine).getState();
            return state==TeamOnePollenAuto.State.SHOOTING||state==TeamOnePollenAuto.State.WAIT_FOR_TEAM_TWO_TAG
                    ||state==TeamOnePollenAuto.State.FOLLOW_UP_SHOOTING;
        }
        if(routine instanceof TeamTwoHiveAuto){
            TeamTwoHiveAuto.State state=((TeamTwoHiveAuto)routine).getState();
            return state==TeamTwoHiveAuto.State.VERIFY_HIVE||state==TeamTwoHiveAuto.State.SHOOTING;
        }
        return false;
    }

    private boolean idleCameraScan(){
        if(routine instanceof TeamOnePollenAuto)return ((TeamOnePollenAuto)routine).getState()==TeamOnePollenAuto.State.WAITING;
        if(routine instanceof TeamTwoHiveAuto){
            TeamTwoHiveAuto.State state=((TeamTwoHiveAuto)routine).getState();
            return state==TeamTwoHiveAuto.State.WAITING||state==TeamTwoHiveAuto.State.SETTLING;
        }

        return false;
    }

    private void selectCamera(Outputs outputs){
        if(routine instanceof TeamOnePollenAuto){
            TeamOnePollenAuto one=(TeamOnePollenAuto)routine;
            if(one.getState()==TeamOnePollenAuto.State.PARK){camera.select(1);return;}
            camera.select(outputs.pipeline,idleCameraScan(),one.colorPickupActive());
        }else if(routine instanceof TeamTwoHiveAuto){
            TeamTwoHiveAuto two=(TeamTwoHiveAuto)routine;
            if(two.getState()==TeamTwoHiveAuto.State.PARK){camera.select(1);return;}
            camera.select(outputs.pipeline,idleCameraScan(),two.colorPickupActive());
        }else camera.select(outputs.pipeline,false);
    }

    public void run(){
        int alliance=position==AutoStartPosition.RED_1||position==AutoStartPosition.RED_2?0:1;
        if(opMode.isStopRequested())return;
        clock.reset();
        if(diagnostics!=null)diagnostics.record("RobotDiag","event=START");
        debugSensors=null;debugOutputs=new Outputs();debugReadError="";
        try {
            if(camera!=null)camera.reset();
            if(mirroredTags!=null)mirroredTags.reset();
            routine.start(alliance,Constants.SHOOTER_AUTO_START_MULTIPLIER);
            // Bounded, stationary wait; included in the match's 26/30-second clock.
            while(opMode.opModeIsActive()&&clock.seconds()<2){
                odometry.update();
                opMode.telemetry.addData("Startup","Waiting for Pinpoint: %s",odometry.getStatus());opMode.telemetry.update();
                if(odometry.getStatus().name().equals("READY")||odometry.getStatus().name().startsWith("FAULT"))break;
                opMode.idle();
            }
            while(opMode.opModeIsActive()&&routine.isRunning()){
                // Independent match-time guard: no autonomous output can run past
                // the FTC autonomous period even if a routine fails to transition.
                if(clock.seconds()>=30.0){
                    routine.stop();
                    break;
                }
                routine.tick();
                updateFlowerIntakeArm();
                opMode.telemetry.addData("Autonomous",label());
                opMode.telemetry.addData("Current state",routine.getState());
                opMode.telemetry.addData("Auto time","%.1f / 30.0 s",clock.seconds());
                opMode.telemetry.addData("Time remaining","%.1f s",Math.max(0,30.0-clock.seconds()));
                opMode.telemetry.addData("Last error",lastError().isEmpty()?"None":lastError());
                opMode.telemetry.addData("Navigation",routine instanceof TeamTwoHiveAuto?"Opposite-wall shot route":camera==null?"Fixed simulator route; no route search":"Garden pickup + collision-checked start-side-half park");
                opMode.telemetry.addData("Mechanisms",inventory==null?"LIVE hardware outputs; unknown inventory":inventory.status());
                addDebugTelemetry();opMode.telemetry.update();
                opMode.idle();
            }
            // A controller failure previously ended the LinearOpMode immediately, so
            // the Driver Hub only flashed the useful reason before preselecting TeleOp.
            // Keep the robot stopped and the diagnostics visible until the operator
            // presses STOP. Normal completion still exits normally.
            if(opMode.opModeIsActive()&&!lastError().isEmpty()){
                while(opMode.opModeIsActive()&&!opMode.isStopRequested()){
                    opMode.telemetry.addData("Autonomous","ERROR - robot outputs are OFF");
                    opMode.telemetry.addData("Last error",lastError());
                    opMode.telemetry.addLine("Read this screen, then press STOP to exit autonomous.");
                    addDebugTelemetry();
                    opMode.telemetry.update();
                    opMode.idle();
                }
            }
        }catch(java.util.concurrent.CancellationException e){
            // STOP is a normal exit, not an autonomous fault.
        }catch(RuntimeException e){
            if(diagnostics!=null)diagnostics.record("RobotDiag","event=EXCEPTION error="+e);
            com.qualcomm.robotcore.util.RobotLog.ee("BioBuzzAuto",e,"Autonomous hardware/controller fault");
            opMode.telemetry.addData("Autonomous stopped",e.getMessage());opMode.telemetry.update();
        }finally{close();}
    }
    /** Also called when STOP is pressed during INIT before run() ever starts. */
    public void close(){
        if(closed)return;closed=true;
        try {
            SafeShutdown.run(routine::stop,drive::stop,shooter::stop,intake::stop,flowerIntake::lift,()->{if(camera!=null)camera.close();});
        } finally {
            debugOutputs=new Outputs();
            try { logDiagnostics(true); } finally { if(diagnostics!=null)diagnostics.close(); }
        }
    }
}
