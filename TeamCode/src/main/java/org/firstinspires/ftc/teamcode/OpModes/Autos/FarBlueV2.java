package org.firstinspires.ftc.teamcode.OpModes.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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
@Autonomous(name = "Far Zone Blue V2.5.1")
public class FarBlueV2 extends LinearOpMode {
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
    double [] values;
    boolean stopAiming = false;
    double pickupBallSpeed = 0.33;
    double regularPathSpeed = 1.0;
    public int motifNumber = 0;
    int errorSpeed = 100;

    private enum  AutonomousState{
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
        pods.setPosition(56, 9, 0);
        timer = new ElapsedTime();
        AutoState = AutonomousState.INIT;
        aimbots = new Aimbots(config.BlueAlliance, pods, hardwareMap);
        turret = new Turret(hardwareMap, config.BlueAlliance, aimbots, telemetry);
        spindexer = new Spindexer(hardwareMap, runtime, telemetry);
        spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
        // store alliance and position info for Teleop
        blackboard.put(config.AllianceKey, config.BlueAlliance);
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
            //should this be moved out of the while loop? They are init values, right?
            turret.setServoPoseManaul(0.95);
            if (!stopAiming) {
                turret.setFlywheelToRPM((int) (values[1] * 0.98));
            }
            switch (AutoState) {

                case INIT:
                    if (spindexer.getFlickerState() == Spindexer.FlickerServoState.RELOADED && runtime.seconds() > 2) {
                        AutoState = AutonomousState.SHOOT_1;
                        turret.setTurretUsingVelAim();
                        break;
                    } else {
                        pods.holdPosition(56, 73, 0, 1);
                        turret.setTurretUsingVelAim();
                        break;
                    }
                case SHOOT_1:
                    //fire 3 balls
                    //load green in 0 and 2 purples in the other slots TODO
                    drivetrain.drive(0, 0, 0);
                    turret.setIntakeSpeed(0.5);
                    if (motifNumber == Config.GPP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_FAR;
                            turret.setIntakeSpeed(0);
                            break;
                        } else {
                            turret.setTurretUsingVelAim();
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PGP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_FAR;
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PPG) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_FAR;
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    }
                case DRIVE_TO_PICKUP_FAR:
                    //strafe to far pickup and turn to orient spike mark before pickuup
                    if (pods.holdPosition(41, 55, 90, regularPathSpeed)) {
                        //set intake speed to prepare for ball
                        turret.setIntakeSpeed(1.0);
                        //go to next state to actually pickup
                        //
                        AutoState = AutonomousState.PICKUP_BALL_FAR_PICKUP;
                        break;
                    } else {
                        break;
                    }
                case PICKUP_BALL_FAR_PICKUP:
                    //drive robot into the 3 balls and pick them up
                    if (pods.holdPosition(7, 55, 90, pickupBallSpeed + 0.25)) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_FAR_PICKUP;
                        timer.reset();
                    }
                    if (pods.holdPosition(10, 55, 90, pickupBallSpeed + 0.25)) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_FAR_PICKUP;
                        timer.reset();
                    }
                    else {
                        //auto spin spindexer to next state after detecting a ball
                        if (spindexer.getBallColorImmediately() != Spindexer.color.UNDECTED && pickupTimer.seconds() > 0.01) {
                            //if the spindexer state is 0 and we see a ball move to 1
                            if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) {
                                pickupTimer.reset();
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
                                pods.update();
                                timer.reset();
                                break;
                            }
                            //if the spindexer state is 1 and we see a ball move to 2
                            else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP && pickupTimer.seconds() > 0.05) {
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
                                pickupTimer.reset();
                                pods.update();
                                timer.reset();
                                break;
                            }
                            //if the spindexer state is 2 and we see a then end this pickup
                            else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP && pickupTimer.seconds() > 0.09) {
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                                AutoState = AutonomousState.DRIVE_BACK_FROM_FAR_PICKUP;
                                turret.setIntakeSpeed(0);
                                timer.reset();
                                break;
                            }
                            if (pickupTimer.seconds() > 2) {
                                AutoState = AutonomousState.DRIVE_BACK_FROM_FAR_PICKUP;
                            }
                        }
                        //make sure odo is driving
                        pods.holdPosition(7, 60, 90, pickupBallSpeed + 0.25);
                        break;
                    }
                case DRIVE_BACK_FROM_FAR_PICKUP:
                    //drive back to the far launch zone triangle after pickup
                    if (pods.holdPosition(56, 76, 90, regularPathSpeed)) {
                        //go next state after reaching the far triangle
                        AutoState = AutonomousState.SHOOT_2;
                        turret.setTurretUsingVelAim();
                        timer.reset();
                    } else {
                        //update turret position
                        //reset odometry position
                        pods.holdPosition(56, 76, 90, regularPathSpeed);
                        turret.setTurretUsingVelAim();
                        break;
                    }
                case SHOOT_2:
                    //add shooting code here
                    if (timer.seconds() > 0.5) {
                        drivetrain.drive(0, 0, 0);
                        turret.setIntakeSpeed(0.5);
                        turret.setTurretUsingVelAim();
                        if (motifNumber == Config.GPP) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 150)) {
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                timer.reset();
                                break;
                            } else if (timer.seconds() > 4.5) {
                                timer.reset();
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        } else if (motifNumber == Config.PGP) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 150)) {
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                timer.reset();
                                break;
                            } else if (timer.seconds() > 4.5) {
                                timer.reset();
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        } else if (motifNumber == Config.PPG) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 150)) {
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                timer.reset();
                                break;
                            } else if (timer.seconds() > 4.5) {
                                timer.reset();
                                AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        } else if (timer.seconds() > 4.5) {
                            timer.reset();
                            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_FIRE);
                            AutoState = AutonomousState.DRIVE_TO_MIDDLE_PICKUP;
                            break;
                        }
                    } else {
                        turret.setTurretUsingVelAim();
                        break;
                    }
                case DRIVE_TO_MIDDLE_PICKUP:
                    //prepare for the pickup by aligning robot with the spike mark
                    if (pods.holdPosition(41, 37.5, 90, regularPathSpeed)) {
                        timer.reset();
                        pickupTimer.reset();
                        AutoState = AutonomousState.PICKUP_BALL_MIDDLE_PICKUP;
                        break;
                    } else {
                        pickupTimer.reset();
                        pods.holdPosition(41, 37.5, 90, regularPathSpeed);
                        break;
                    }
                case PICKUP_BALL_MIDDLE_PICKUP:
                    //run through ball to pick it up
                    turret.setIntakeSpeed(1);
                    if (pods.holdPosition(-1, 37.5, 90, pickupBallSpeed + 0.2)) {
                        //stop intake when position is reached
                        turret.setIntakeSpeed(0);
                        AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE_PICKUP;
                        timer.reset();
                        break;
                    }
                    if (pods.holdPosition(11, 37.5, 90, pickupBallSpeed + 0.2)) {
                        //stop intake when position is reached
                        turret.setIntakeSpeed(0);
                        AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE_PICKUP;
                        timer.reset();
                        break;
                    } else if (pickupTimer.seconds() > 3.5) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE_PICKUP;
                        timer.reset();
                    } else {
                        //if we haven't reached the end of the path yet, auto rotate spindexer and hold odometry
                        if (spindexer.getBallColorImmediately() != Spindexer.color.UNDECTED && pickupTimer.seconds() > 0.01) {
                            //if the spindexer state is 0 and we see a ball move to 1
                            if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) {
                                pickupTimer.reset();
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
                                pods.update();
                                break;
                            }
                            //if the spindexer state is 1 and we see a ball move to 2
                            else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP && pickupTimer.seconds() > 0.05) {
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
                                pickupTimer.reset();
                                pods.update();
                                break;
                            }
                            //if the spindexer state is 2 and we see a then end this pickup
                            else if (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP && pickupTimer.seconds() > 0.09) {
                                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                                AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE_PICKUP;
                                turret.setIntakeSpeed(0);
                                timer.reset();
                                break;
                            }
                        }

                        //make sure odo is driving
                    }
                    break;
                case DRIVE_BACK_FROM_MIDDLE_PICKUP:
                    //drive back to fire ball
                    if (pods.holdPosition(56, 76, 90, regularPathSpeed)) {
                        AutoState = AutonomousState.SHOOT_3;
                        timer.reset();
                        break;
                    }
                    if (timer.seconds() > 1.4) {
                        AutoState = AutonomousState.SHOOT_3;
                        timer.reset();
                        break;
                    } else {
                        pods.holdPosition(56, 76, 90, regularPathSpeed);
                        pods.update();
                        turret.setTurretUsingVelAim();
                        break;
                    }

                case SHOOT_3:
                    if(timer.seconds() > 0.4) {
                        turret.setIntakeSpeed(0.5);
                        turret.setTurretUsingVelAim();
                        drivetrain.drive(0, 0, 0);
                        //fire 3 balls code
                        if (motifNumber == Config.GPP) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 100)) {
                                AutoState = AutonomousState.PARK;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        } else if (motifNumber == Config.PGP) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 100)) {
                                AutoState = AutonomousState.PARK;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        } else if (motifNumber == Config.PPG) {
                            if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                    Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP) && turret.flywheelIsUpToSpeed((int) (values[1]), errorSpeed + 100)) {
                                AutoState = AutonomousState.PARK;
                                break;
                            } else {
                                //if we haven't fired 3 balls yet, break; and come back in later
                                break;
                            }
                        }
                    }
                    else{
                        break;
                    }
                case PARK:
                    if (timer.seconds() > 0.4) {
                        //park outside the far triangle to prepare to open the gate
                        pods.holdPosition(44, 70, 0, regularPathSpeed);
                        stopAiming = true;
                        turret.setTurretPositionDegrees(0, regularPathSpeed);
                        //shut off flywheel
                        turret.setFlywheelToRPM(0);
                    } else {
                        break;
                    }



            }
            if (runtime.seconds() > 28) {
                AutoState = AutonomousState.PARK;
            }

        }

    }
}
