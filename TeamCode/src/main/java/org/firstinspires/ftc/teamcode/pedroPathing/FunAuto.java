
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Configs.Config;
import org.firstinspires.ftc.teamcode.Sensors.OdoPods;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Subsystems.Spindexer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AimbotV2;


@Autonomous(name = "Pedro Pathing Autonomous", group = "Autonomous")
@Configurable // Panels
public class FunAuto extends OpMode {
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pedro Pathing follower instance
    private int pathState; // Current autonomous path state (state machine)
    private int AutoState = 0;
    private Spindexer spindexer;
    private Turret turret;
    private OdoPods pods;
    private MecanumDrivetrain drive;
    private  double[] values;
    ElapsedTime pickupTimer;
    ElapsedTime runtimer;
    Config config;


    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);
        buildPaths(); // Build paths
        follower.setStartingPose(new Pose(110, 134, Math.toRadians(90)));
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        config = new Config();
        drive = new MecanumDrivetrain(1,hardwareMap);
        runtimer = new ElapsedTime();
        pickupTimer = new ElapsedTime();
        spindexer = new Spindexer(hardwareMap, runtimer, telemetry);
        turret = new Turret(hardwareMap, config.RedAlliance, follower, telemetry);
        spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
        spindexer.reloadFlickerServo();
        follower.usePredictiveBraking = true;
    }
    public void start(){
        runtimer.startTime();
        runtimer.reset();
    }

    @Override
    public void loop() {

        //subsystems update

        turret.update();
        spindexer.updateState();
        follower.update(); // Update Pedro Pathing
        pathState = autonomousPathUpdate(); // Update autonomous state machine
        // Log values to Panels and Driver Station
        autonomousPathUpdate();
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.getPose().getX());
        panelsTelemetry.debug("Y", follower.getPose().getY());
        panelsTelemetry.debug("Heading", follower.getPose().getHeading());
        panelsTelemetry.update(telemetry);
        switch (AutoState){
            case 0:
                follower.followPath(Fire);
                if(runtimer.seconds() > 0.3){
                    turret.setTurretUsingVelAim();
                    values = AimbotV2.getValues(turret.getDistance());
                    turret.setFlywheelToRPM((int)values[1]);
                    turret.setHoodLaunchAngle(values[0]);
                }
                if(runtimer.seconds() > 1){
                    spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
                }
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                AutoState = 1;
                pickupTimer.reset();
                break;

            }else {
                break;
            }
            case 1:
                turret.setIntakeSpeed(1);
                follower.setMaxPower(0.4);
                if(!follower.isBusy() ) {
                    follower.followPath(Pickup1);
                    AutoState = 2;
                    break;
                } else{
                    break;
                }
            case 2:
                if(!follower.isBusy()) {
                    turret.setIntakeSpeed(-0.4);
                    follower.setMaxPower(1);
                    follower.followPath(Gate);
                    AutoState = 3;
                    break;
                }
                else {
                    if (spindexer.getBallColorImmediately() != Spindexer.color.UNDECTED && pickupTimer.seconds() > 0.01) {
                        //if the spindexer state is 0 and we see a ball move to 1
                        if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) {
                            pickupTimer.reset();
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
                            break;
                        }
                        //if the spindexer state is 1 and we see a ball move to 2
                        else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP && pickupTimer.seconds() > 0.05) {
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
                            pickupTimer.reset();
                            break;
                        }
                        //if the spindexer state is 2 and we see a then end this pickup
                        else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP && pickupTimer.seconds() > 0.09) {
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                            AutoState = 3;
                            follower.followPath(Gate);
                            turret.setIntakeSpeed(0.3);
                            follower.setMaxPower(1);
                            break;
                        }
                    }
                }
            case 3:
                //prepare for firing
                turret.setTurretUsingVelAim();
                if(!follower.isBusy()) {
                    spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                    turret.setIntakeSpeed(0.5);
                    follower.setMaxPower(1);
                    follower.followPath(Fire2);
                    AutoState = 4;
                    break;
                }
                else{
                    break;
                }
            case 4:
                //fire
                turret.setTurretUsingVelAim();
                if(!follower.isBusy()){
                    spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
                }
                if(!follower.isBusy() && spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                    follower.setMaxPower(0.6);
                    turret.setIntakeSpeed(1);
                    follower.followPath(Pickup2);
                    AutoState = 5;
                    break;
                }
                else{
                    break;
                }
            case 5:
                if(!follower.isBusy()) {
                    spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                    turret.setIntakeSpeed(0.5);
                    follower.setMaxPower(1);
                    follower.followPath(Fire3);
                    AutoState = 6;
                    break;
                }
                else{
                    if (spindexer.getBallColorImmediately() != Spindexer.color.UNDECTED && pickupTimer.seconds() > 0.01) {
                        //if the spindexer state is 0 and we see a ball move to 1
                        if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) {
                            pickupTimer.reset();
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
                            break;
                        }
                        //if the spindexer state is 1 and we see a ball move to 2
                        else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP && pickupTimer.seconds() > 0.05) {
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
                            pickupTimer.reset();
                            break;
                        }
                        //if the spindexer state is 2 and we see a then end this pickup
                        else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP && pickupTimer.seconds() > 0.09) {
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                            AutoState = 6;
                            break;
                        }
                        break;
                    }
                }
            case 6:
                turret.setTurretUsingVelAim();
                if(!follower.isBusy()){
                    spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
                }
                if(!follower.isBusy() && spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                    follower.setMaxPower(1);
                    turret.setIntakeSpeed(1);
                    follower.followPath(GateIntake1);
                    AutoState = 7;
                    break;
                }
                else{
                    break;
                }
            case 7:
                if(!follower.isBusy()) {
                    follower.followPath(Fire4);
                    AutoState = 8;
                    break;
                }
                else{
                    break;
                }
            case 8:
                if(!follower.isBusy()) {
                    follower.followPath(GateIntake2);
                    AutoState = 9;
                    break;
                }
                else{
                    break;
                }
            case 9:
                if(!follower.isBusy()) {
                    follower.followPath(Fire5);
                    AutoState = 10;
                    break;
                }
                else{
                    break;
                }
            case 10:
                if(!follower.isBusy()) {
                   requestOpModeStop();
                }
                else{
                    break;
                }





        }
    }
    public PathChain Fire;
    public PathChain Pickup1;
    public PathChain Gate;
    public PathChain Fire2;
    public PathChain Pickup2;
    public PathChain Fire3;
    public PathChain GateIntake1;
    public PathChain Fire4;
    public PathChain GateIntake2;
    public PathChain Fire5;

    public void buildPaths() {
        /* This is our scorePreload path. We are using a BezierLine, which is a straight line. */
    /* Here is an example for Constant Interpolation
    scorePreload.setConstantInterpolation(startPose.getHeading()); */
        Fire = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(110.000, 134.000),
                                new Pose(92.848, 105.302),
                                new Pose(90.000, 84.000)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(0))

                .build();

        Pickup1 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(90.000, 84.000),

                                new Pose(125.000, 84.000)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Gate = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(125.000, 84.000),
                                new Pose(119.833, 81.000),
                                new Pose(127.500, 78.000)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Fire2 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(128.000, 78.000),

                                new Pose(90.000, 78.000)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Pickup2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.000, 78.000),
                                new Pose(102.784, 55.385),
                                new Pose(112.136, 59.010),
                                new Pose(134.000, 59.011)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Fire3 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(134.000, 59.011),
                                new Pose(127.107, 57.398),
                                new Pose(90.000, 78.000)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        GateIntake1 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.000, 78.000),
                                new Pose(99.646, 60.537),
                                new Pose(107.070, 50.659),
                                new Pose(131.500, 62.00)
                        )
                ).setTangentHeadingInterpolation()

                .build();


        Fire4 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(131.000, 59.200),
                                new Pose(121.547, 55.022),
                                new Pose(92.000, 82.000)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        GateIntake2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.000, 78.000),
                                new Pose(99.646, 60.537),
                                new Pose(107.070, 50.659),
                                new Pose(131.500, 62.00)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Fire5 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(131.000, 59.200),
                                new Pose(121.500, 55.000),
                                new Pose(92.000, 82.000)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()

                .build();
    }
    public int autonomousPathUpdate() {
        // Event markers will automatically trigger at their positions
        // Make sure to register NamedCommands in your RobotContainer
        return pathState;
    }


}
    