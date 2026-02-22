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

@Autonomous(name = "Close Auto Red 9 sorted")
public class CloseRedV3 extends LinearOpMode {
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
        READ_APRILTAG, SHOOT_1, DRIVE_TO_PICKUP_CLOSE, PICKUP_CLOSE, DRIVE_AWAY_FROM_GATE, DRIVE_INTO_GATE, DRIVE_BACK_FROM_CLOSE,
        SHOOT_2,DRIVE_TO_PICKUP_MIDDLE, PICKUP_MIDDLE, DRIVE_BACK_FROM_MIDDLE,
        SHOOT_3, DRIVE_TO_PICKUP_FAR, PICKUP_FAR, DRIVE_BACK_FROM_FAR, SHOOT_4,  PARK
    }

    @Override
    public void runOpMode() throws InterruptedException {
        int iFidicualResult = 0;

        drivetrain = new MecanumDrivetrain(1, hardwareMap);
        pods = new OdoPods(hardwareMap, drivetrain);
        pathDatabase = new RedAutoPaths();
        config = new Config();//intialize blackboard objects
        //initialize odopods by using the config class
        timer = new ElapsedTime();
        AutoState = AutonomousState.READ_APRILTAG;
        aimbots = new Aimbots(config.RedAlliance, pods, hardwareMap);
        turret = new Turret(hardwareMap, config.RedAlliance, aimbots, telemetry);
        spindexer = new Spindexer(hardwareMap, runtime, telemetry);
        spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
        // store alliance and position info for Teleop
        blackboard.put(config.AllianceKey, config.RedAlliance);
        blackboard.put(config.turretOffsetKey, turret.getTurretPositionDegreesNotOffField());
        spindexer.reloadFlickerServo();
        pods.setPosition(110, 135.5, 0);
        waitForStart();
        runtime.reset();
        runtime.startTime();
        timer.reset();

        // Main loop
        while (opModeIsActive()) {
            switch (AutoState) {
                //get the motif from the apriltag
                case READ_APRILTAG:
                    //drive to firing spot 1
                    if (pods.holdPosition(90, 100, 0, 1) && timer.seconds() > 1.4) {
                        if(motifNumber == 0){
                            motifNumber = Config.GPP;
                        }
                       AutoState = AutonomousState.SHOOT_1;
                        timer.reset();
                        break;
                    } else {
                        //only read the apriltag once
                        iFidicualResult = turret.getFidicualResults();
                        turret.pipeLineSwitch(2);
                        if (iFidicualResult != Config.GPP || iFidicualResult != Config.PGP ||
                                iFidicualResult != Config.PPG && motifNumber != 0) {
                            motifNumber = iFidicualResult;
                        }
                        if (motifNumber != 0) {
                            turret.turretAutoAimUsingGoalScalar();
                        }
                        turret.update();
                        pods.update();
                        break;
                    }
                    //shoot the first 3 balls and it's unsorted
                case SHOOT_1:
                    turret.turretAutoAimUsingGoalScalar();
                    drivetrain.drive(0,0,0);
                    if (motifNumber == Config.GPP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_CLOSE;
                            turret.setIntakeSpeed(0);
                            timer.reset();
                            break;
                        } else {
                            turret.setTurretUsingVelAim();
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PGP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_CLOSE;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PPG) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_CLOSE;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    }
                    //drive right in front of the has mark to prepare the pickup
                case DRIVE_TO_PICKUP_CLOSE:
                    turret.setIntakeSpeed(1);
                    spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
                    if (pods.holdPosition(101, 84, -90, 1) || timer.seconds() > 4) {
                        AutoState = AutonomousState.PICKUP_CLOSE;
                        //reset time
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }
                    //drive into the close pickup, spindex and intake
                case PICKUP_CLOSE:
                    //if odo is at position or timer runs out
                    if (pods.holdPosition(132.7, 84, -90, 0.4) || timer.seconds() > 2) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_CLOSE;
                        timer.reset();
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
                                AutoState = AutonomousState.DRIVE_BACK_FROM_CLOSE;
                                timer.reset();
                                break;
                            }
                        }
                        pods.holdPosition(134, 84, -90, 0.4);
                        break;
                    }
                /*case DRIVE_AWAY_FROM_GATE:
                    if (pods.holdPosition(120, 76, -90, 1) && timer.seconds() > 0.8) {
                        turret.setIntakeSpeed(0);
                        AutoState = AutonomousState.DRIVE_INTO_GATE;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }
                    //open the gate, let 3 artifacts out
                case DRIVE_INTO_GATE:
                    if (pods.holdPosition(133, 75, 0, 1)||timer.seconds() > 1.5) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_CLOSE;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }*/
                case DRIVE_BACK_FROM_CLOSE:
                    turret.setIntakeSpeed(0.5);
                    if (pods.holdPosition(85, 76, -90, 1) || timer.seconds() > 1.5) {
                        AutoState = AutonomousState.SHOOT_2;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        turret.turretAutoAimUsingGoalScalar();
                        break;
                    }
                    //shoot 3 balls for the second time
                case SHOOT_2:
                    turret.turretAutoAimUsingGoalScalar();
                    turret.setIntakeSpeed(0.4);
                    drivetrain.drive(0,0,0);
                    if (motifNumber == Config.GPP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_MIDDLE;
                            turret.setIntakeSpeed(0);
                            timer.reset();
                            break;
                        } else {
                            turret.setTurretUsingVelAim();
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PGP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_MIDDLE;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PPG) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.DRIVE_TO_PICKUP_MIDDLE;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    }
                    //drive to the sport right in front of the hash mark
                case DRIVE_TO_PICKUP_MIDDLE:
                    turret.setIntakeSpeed(1);
                    if (pods.holdPosition(103, 59.5, -90, 1)) {
                        AutoState = AutonomousState.PICKUP_MIDDLE;
                        timer.reset();
                        break;
                    } else {
                        break;
                    }
                    //intake 3 balls and spindex them
                case PICKUP_MIDDLE:
                    //if odo is at position or timer runs out
                    if (pods.holdPosition(136.5, 59.5, -90, 0.8) || timer.seconds() > 2.5) {
                        AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE;
                        timer.reset();
                        break;
                    }
                else {
                        pods.holdPosition(134, 59.5, -90, 0.6);
                        pods.update();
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
                                AutoState = AutonomousState.DRIVE_BACK_FROM_MIDDLE;
                                turret.setIntakeSpeed(0);
                                timer.reset();
                                break;
                            }
                        }
                        pods.holdPosition(134, 59.5, -90, 0.3);
                        break;
                    }
                    //drive back from the wall after intaking 3 balls
                case DRIVE_BACK_FROM_MIDDLE:
                    turret.setIntakeSpeed(0.5);
                    if (pods.holdPosition(85, 75, -90, 1)) {
                        AutoState = AutonomousState.SHOOT_3;
                        timer.reset();
                        break;
                    } else {
                        turret.turretAutoAimUsingGoalScalar();
                        pods.update();
                        break;
                    }
                    //shoot 3 balls for the third time, so total is 9 balls
                case SHOOT_3:
                    turret.turretAutoAimUsingGoalScalar();
                    turret.setIntakeSpeed(0.4);
                    drivetrain.drive(0,0,0);
                    if (motifNumber == Config.GPP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.PARK;
                            turret.setIntakeSpeed(0);
                            timer.reset();
                            break;
                        } else {
                            turret.setTurretUsingVelAim();
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PGP) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_1_FIRE, Spindexer.SpindexerRotationalState.SLOT_0_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.PARK;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    } else if (motifNumber == Config.PPG) {
                        if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                                Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                            AutoState = AutonomousState.PARK;
                            timer.reset();
                            break;
                        } else {
                            //if we haven't fired 3 balls yet, break; and come back in later
                            break;
                        }
                    }
                    //drive right in front of the pickup
                /*case DRIVE_TO_PICKUP_FAR:
                    turret.setIntakeSpeed(1);
                    if (pods.holdPosition(100, 35.5, -90, 1) && timer.seconds() > 1.8) {
                        turret.setIntakeSpeed(0);
                        AutoState = AutonomousState.PICKUP_MIDDLE;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }
                    //actually pickup and spindex the balls while driving
                case PICKUP_FAR:
                    pods.holdPosition(134, 35.5, -90, 0.7);
                    pods.update();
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
                            AutoState = AutonomousState.DRIVE_BACK_FROM_FAR;
                            turret.setIntakeSpeed(0);
                            timer.reset();
                            break;
                        }
                    }
                    //drive back from the wall to go fire 3 balls after we just picked them up
                case DRIVE_BACK_FROM_FAR:
                    turret.setIntakeSpeed(1);
                    if (pods.holdPosition(100, 35.5, 0, 1) || timer.seconds() > 1.6) {
                        turret.setIntakeSpeed(0);
                        AutoState = AutonomousState.SHOOT_4;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }
                    //4th shoot, so shoot 3 balls the third time
                case SHOOT_4:
                    if (spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                            Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP)) {
                        AutoState = AutonomousState.PARK;
                        timer.reset();
                        break;
                    } else {
                        pods.update();
                        break;
                    }*/
                case PARK:
                    //stop turret from auto aiming at the goal
                    stopAiming = false;
                    //hold odometry right next to the gate so we can open the gate right after auto
                    pods.holdPosition(119, 72, 0,1);
                    pods.update();
                    turret.setTurretPositionDegrees(0,1);
                    break;
            }
            values = AimbotV2.getValues(aimbots.calculateSideLengthUsingPods());
            turret.setFlywheelToRPM((int)values[1]);
            turret.setHoodLaunchAngle((int)values[0]);
            values = AimbotV2.getValues(aimbots.calculateSideLengthUsingPods());
            pods.update();
            aimbots.update();
            turret.update();
            spindexer.updateState();
            if(runtime.seconds() > 27) {
                AutoState = AutonomousState.PARK;
            }
        }

        //update odometry, turret heading, regression, and spindexer

    }
}