package org.firstinspires.ftc.teamcode.Retired;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Configs.Config;
import org.firstinspires.ftc.teamcode.Configs.RedAutoPaths;
import org.firstinspires.ftc.teamcode.Sensors.OdoPods;
import org.firstinspires.ftc.teamcode.Subsystems.Aimbots;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Spindexer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AimbotV2;
@Disabled
public class FarRedPointsDump extends LinearOpMode {
    Servo rgb;
    ShooterSubsystem robotSubsystem;
    OdoPods pods;
    MecanumDrivetrain drivetrain;
    RedAutoPaths pathDatabase;
    Object Xpos;
    Object Ypos;
    Object Headingpos;
    Object Alliance;
    Config config;
    private AutonomousState AutoState;
    ElapsedTime timer;
    double speed;
    double time;
    Aimbots aimbots;
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime pickupTimer = new ElapsedTime();

    int tagID;
    Turret turret;
    Spindexer spindexer;
    double[] values;
    boolean stopAiming = false;
    double pickupBallSpeed = 0.33;
    double regularPathSpeed = 1.0;
    public int motifNumber = 0;
    int errorSpeed = 100;
    int pickupState = 0;

    private enum AutonomousState {
        SCAN_APRILTAG, INIT, SHOOT_1, DRIVE_TO_PICKUP_FAR, PICKUP_BALL_FAR_PICKUP, DRIVE_BACK_FROM_FAR_PICKUP,
        SHOOT_2, DRIVE_TO_MIDDLE_PICKUP, PICKUP_BALL_MIDDLE_PICKUP, DRIVE_BACK_FROM_MIDDLE_PICKUP,
        PICKUP_CORNER, SHOOT_3, PARK
    }

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain = new MecanumDrivetrain(1, hardwareMap);
        pods = new OdoPods(hardwareMap, drivetrain);
        pathDatabase = new RedAutoPaths();
        config = new Config();//intialize blackboard objects
        //initialize odopods by using the config class
        pods.setPosition(88, 9, 0);
        timer = new ElapsedTime();
        AutoState = AutonomousState.INIT;
        aimbots = new Aimbots(config.RedAlliance, pods, hardwareMap);
        turret = new Turret(hardwareMap, config.RedAlliance, aimbots, telemetry);
        spindexer = new Spindexer(hardwareMap, runtime, telemetry);
        spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
        // store alliance and position info for Teleop
        blackboard.put(config.AllianceKey, config.RedAlliance);
        blackboard.put(config.turretOffsetKey, turret.getTurretPositionDegreesNotOffField());
        spindexer.reloadFlickerServo();
        while (opModeInInit() && !isStopRequested()) {
            turret.pipeLineSwitch(2);
            if (turret.getFidicualResults() != Config.GPP || turret.getFidicualResults() != Config.PGP ||
                    turret.getFidicualResults() != Config.PPG || runtime.seconds() > 0.5) {
                motifNumber = turret.getFidicualResults();
                telemetry.addData("motif", motifNumber);
                telemetry.update();
                if (gamepad1.right_bumper && gamepad1.left_bumper) {
                    motifNumber = Config.GPP;
                    break;
                }
            }
        }
        waitForStart();
        runtime.reset();
        runtime.startTime();
        timer.reset();

        // Main loop
        while (opModeIsActive()) {
            values = AimbotV2.getValues(aimbots.calculateSideLengthUsingPods());
            spindexer.updateState();
            pods.update();
            turret.update();
            blackboard.put(config.turretOffsetKey, turret.getTurretPositionDegreesNotOffField());
            turret.setFlywheelToRPM((int) values[1]);
            switch (AutoState) {
                case INIT:
                    if (spindexer.getFlickerState() == Spindexer.FlickerServoState.RELOADED && runtime.seconds() > 2) {
                        AutoState = AutonomousState.SHOOT_1;
                        turret.setTurretUsingVelAim();
                        break;
                    } else {
                        pods.holdPosition(88, 14, -90, 1);
                        turret.setTurretUsingVelAim();
                        break;
                    }
                case SHOOT_1:
                    //fire 3 balls
                    //load green in 0 and 2 purples in the other slots TODO
                    drivetrain.drive(0, 0, 0);
                    turret.setIntakeSpeed(0.5);
                    if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                        AutoState = AutonomousState.DRIVE_TO_PICKUP_FAR;
                        break;
                    } else {
                        pods.update();
                        break;
                    }
                case DRIVE_TO_PICKUP_FAR:
                    //strafe to far pickup and turn to orient spike mark before pickuup
                    if (pods.holdPosition(110, 9, -90, regularPathSpeed)) {
                        //set intake speed to prepare for ball
                        turret.setIntakeSpeed(1.0);
                        //go to next state to actually pickup
                        //
                        timer.reset();
                        AutoState = AutonomousState.PICKUP_BALL_FAR_PICKUP;
                        break;
                    } else {
                        break;
                    }
                case PICKUP_BALL_FAR_PICKUP:
                    //drive robot into the 3 balls and pick them up
                    if(timer.seconds() <1.5){
                        pods.holdPosition(133,9,-90,1);
                    }else if(timer.seconds() > 1.5 && timer.seconds() < 3){
                        pods.holdPosition(133,15,-90,1);
                    }else{
                        timer.reset();
                    }
                    //auto spin spindexer to next state after detecting a ball
                    //make sure odo is driving

/*
                case DRIVE_BACK_FROM_FAR_PICKUP:
                    turret.setTurretUsingVelAim();
                    //drive back to the far launch zone triangle after pickup
                    if (pods.holdPosition(88, 9, -90, regularPathSpeed)) {
                        //go next state after reaching the far triangle
                        AutoState = AutonomousState.SHOOT_2;
                        turret.setTurretUsingVelAim();
                        timer.reset();
                    } else {
                        //update turret position
                        //reset odometry position
                        pods.holdPosition(88, 9, -90, regularPathSpeed);
                        turret.setTurretUsingVelAim();
                        break;
                    }
                case SHOOT_2:
                    //fire 3 balls
                    //load green in 0 and 2 purples in the other slots TODO
                    drivetrain.drive(0, 0, 0);
                    turret.setIntakeSpeed(0.5);
                    if(spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)){
                        AutoState = AutonomousState.DRIVE_TO_PICKUP_FAR;
                        break;
                    }else{
                        pods.update();
                        break;
                    }*/
                case PARK:
                    pods.holdPosition(110, 9, -90,1);
            }
            if(runtime.seconds() > 28){
                AutoState = AutonomousState.PARK;
            }
        }
    }
}
