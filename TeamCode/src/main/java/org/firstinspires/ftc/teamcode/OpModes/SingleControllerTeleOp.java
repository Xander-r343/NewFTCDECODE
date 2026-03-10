package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Configs.Config;
import org.firstinspires.ftc.teamcode.Sensors.OdoPods;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Subsystems.Spindexer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AimbotV2;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.opencv.core.Mat;

@TeleOp(name = "Single ControllerTeleOp V2.1.0", group = "teleop")
public class SingleControllerTeleOp extends OpMode {
    Servo rbgIndicator;
    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad previousGamepad1 = new Gamepad();
    public Gamepad currentGamepad2 = new Gamepad();
    public Gamepad previousGamepad2 = new Gamepad();
    MecanumDrivetrain drivetrain;
    OdoPods pods;
    Config config;
    Follower follower;
    Turret turret;
    Spindexer spindexer;
    int vel;
    ElapsedTime runtimer;
    double hoodAngle;
    ElapsedTime firingTimer;
    boolean manualFlywheel = false;
    ElapsedTime timer;
    boolean isFlicking;
    boolean autoSpindexIntake = true;
    boolean justFired = false;
    boolean isIntaking;
    double [] values;
    boolean isParking = false;
    private boolean driveEnable;
    @Override
    public void init() {

        config = new Config();
        //initialize subsystems
        // pods.setPosition(72,9,0);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72, Math.toRadians(90)));
        //rbgIndicator = hardwareMap.get(Servo.class, config.RBGName);
        turret = new Turret(hardwareMap, config.RedAlliance, follower, telemetry);
        //initialize the robotSubsystem class
        //robotSubsystem = new ShooterSubsystem(hardwareMap);
        vel = 0;
        hoodAngle = 0.55;
        //flywheelActive = false;
        //continousAim = false;
        runtimer = new ElapsedTime();
        runtimer.startTime();
        spindexer = new Spindexer(hardwareMap, runtimer, telemetry);
        firingTimer = new ElapsedTime();
        timer = new ElapsedTime();
        spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
        spindexer.reloadFlickerServo();
        //turret.setTurretStaringAngle(-(double)(blackboard.get(config.turretOffsetKey)));
    }

    @Override
    public void loop() {
        follower.update();
        if(gamepad1.a){
            follower.startTeleopDrive();
            driveEnable = !driveEnable;
        }
        if(follower.getPose() != null) {
            values = AimbotV2.getValues(turret.getDistance());
            turret.setTurretUsingVelAim();
        } else{
            values[0] = 0;
            values[1] = 0;
        }
        if(driveEnable) {
            follower.setTeleOpDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);
        //spindexer controls for FIRING:
        //attack (avdacnce)
        if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_FIRE)
            {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_FIRE)
            {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_FIRE) {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_FIRE);
            }
        }
        //retreat
        if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_FIRE)
            {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_FIRE)
            {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_FIRE) {
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_FIRE);
            }
        }

        //goto slot 0 firing position
        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
        }
        //goto slot 2 firing position
        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_FIRE);
        }
        //fire ball controls (flicking servo)
        //fire a single ball and rotate to the next slot afterwards
        if (gamepad1.left_trigger > 0.8) {
            spindexer.fire3Balls(Spindexer.SpindexerRotationalState.SLOT_0_FIRE, Spindexer.SpindexerRotationalState.SLOT_1_FIRE,
                    Spindexer.SpindexerRotationalState.SLOT_2_FIRE, Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
            turret.setIntakeSpeed(0.3);
        }
        //flicker manual controls
        if(currentGamepad1.left_bumper && !previousGamepad1.dpad_left && !isFlicking &&
                (spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_FIRE ||
                        spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_FIRE ||
                        spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_FIRE)){
            spindexer.fireFlickerServo();
            justFired = true;
            firingTimer.reset();
        }
        if(firingTimer.seconds() > 0.3 && justFired){

            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_FIRE)
            {
                justFired = false;
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_FIRE && firingTimer.seconds() > 0.3)
            {
                justFired = false;
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_FIRE);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_FIRE && firingTimer.seconds() > 0.3){
                justFired = false;
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
            }
        }
        if(gamepad1.rightBumperWasReleased()){
            if(autoSpindexIntake) {
                autoSpindexIntake = false;
            }else{
                autoSpindexIntake = true;
            }
        }


        //spindexer controls INTAKE:
        //intake hold for on

        if(gamepad1.a){
            turret.setIntakeSpeed(1.0);
            isIntaking = true;
        }
        else if(gamepad1.right_trigger > 0.2){
            turret.setIntakeSpeed(-gamepad2.right_trigger);
        }
        else{
            turret.setIntakeSpeed(0);
        }
        if(autoSpindexIntake && spindexer.getBallColorImmediately() != Spindexer.color.UNDECTED && isIntaking){
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                timer.reset();
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP && timer.seconds() > 0.3){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
                timer.reset();
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP && timer.seconds() > 0.33){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_FIRE);
                turret.setIntakeSpeed(0);
            }
        }
        //set 0 pose
        if(currentGamepad1.y && !previousGamepad1.y){
            spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
        }
        //advance
        if(currentGamepad1.x && !previousGamepad1.x){
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
            }
        }
        //reverse
        if(currentGamepad1.b && !previousGamepad1.b){
            if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_0_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_2_PICKUP);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_2_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_1_PICKUP);
            }
            else if(spindexer.getState() == Spindexer.SpindexerRotationalState.SLOT_1_PICKUP){
                spindexer.moveSpindexerToPos(Spindexer.SpindexerRotationalState.SLOT_0_PICKUP);
            }
        }

        if(currentGamepad1.right_stick_button && !previousGamepad1.right_stick_button){
            if(!manualFlywheel){
                manualFlywheel = true;
            }
            else{
                manualFlywheel = false;
            }
        }
        //hold park position
        if(!isParking) {
            drivetrain.drive(-gamepad1.left_stick_y * 1, 1 * gamepad1.left_stick_x, gamepad1.right_stick_x * 0.8);
        }
        //update

        if(!manualFlywheel) {
            vel = (int)(values[1]);
            hoodAngle = values[0];
            if(follower.getPose() != null) {
                turret.setTurretUsingVelAim();
            }
        }
        turret.setFlywheelToRPM(vel);
        spindexer.updateState();
        turret.setHoodLaunchAngle(hoodAngle);
        telemetry.update();
        turret.update();


    }
}
