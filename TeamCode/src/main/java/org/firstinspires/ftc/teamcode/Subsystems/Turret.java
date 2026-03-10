package org.firstinspires.ftc.teamcode.Subsystems;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Configs.Config;


import java.util.List;

import dev.nextftc.control.ControlSystem;
import dev.nextftc.control.KineticState;
import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedforward.BasicFeedforwardParameters;
@Configurable
public class Turret {
    public static PIDCoefficients pidC = new PIDCoefficients(0.009, 0.0, 0.0);

    public static BasicFeedforwardParameters ffCoefs = new BasicFeedforwardParameters(0.000006493506494, 0.0, 0.037);


    private Config config;
    private DcMotorEx turretRotater;
    private Servo leftHoodServo;
    private Servo rightHoodServo;
    private DcMotorEx leftFlywheelMotor;
    private DcMotorEx rightFlywheelMotor;
    private DcMotor intake;
    private Limelight3A limelight;
    private LLResult result;
    private LLResult fidicual;
    boolean aimContinuously;
    Telemetry telemetry;
    ControlSystem controlSystem;
    private double startingAngle = 0;
    double turretOffset = 0;
    Follower turretCopy;
    private double targetX;
    private double targetY;
    public static double XY_SCALAR = 0.7;
    public static double ANGULAR_SCALAR = 0.0027;
    public Turret(@NonNull HardwareMap hardwareMap, int alliance, Follower follower, Telemetry tel){
        //initalize turret servos and motor
        config = new Config();
        leftHoodServo = hardwareMap.get(Servo.class, config.leftHoodServo);
        rightHoodServo = hardwareMap.get(Servo.class, config.rightHoodServo);
        leftHoodServo.resetDeviceConfigurationForOpMode();
        leftHoodServo.resetDeviceConfigurationForOpMode();
        //set motor runMode
        turretRotater = hardwareMap.get(DcMotorEx.class, config.turretRotationName);
        turretRotater.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretRotater.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretRotater.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setPIDF_constants(13.0,0,-0.1,6.0);
        //initalize left motor
        leftFlywheelMotor = hardwareMap.get(DcMotorEx.class, config.newRobotLeftFlywheel);
        leftFlywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFlywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftFlywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        //initalize right motor
        rightFlywheelMotor = hardwareMap.get(DcMotorEx.class, config.newRobotRightFlywheel);
        rightFlywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFlywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightFlywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        //intake
        intake = hardwareMap.get(DcMotor.class, config.IntakeMotorName);
        //initalize limelight
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        //aiming:
        aimContinuously = false;
        telemetry = tel;
        controlSystem = ControlSystem.builder()
                .velPid(pidC)
                .basicFF(ffCoefs)
        .build();
        turretCopy = follower;
        if(alliance == config.RedAlliance){
            targetY = 144;
            targetX = 141.5;

        }
        else if(alliance == config.BlueAlliance){
            targetY = 144;
            targetX = 0;
        }
    }

    /**
     * sets the turret to be a specific angle
     * @param AngleOfTarget the wanted angle from the perspective of the field
     * @param power the power to move turret at
     */

    public void setTurretPositionDegrees(double AngleOfTarget, double power){
        int targetPose = 0;
        double heading = Math.toDegrees(turretCopy.getHeading());
        if(heading- (AngleOfTarget) <=135 && heading -(AngleOfTarget)  >= -135) {
            targetPose = (int)AngleOfTarget;
        }
        else if(heading - (AngleOfTarget) < -135){
            targetPose = -135;
        }
        else if(heading -(AngleOfTarget)  > 135){
            targetPose = 135;
        }
        turretRotater.setTargetPosition((int)((((targetPose)+startingAngle) - heading)*config.ticksPerDegree));
        //sets the motor to runnnn
        turretRotater.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        //sets power to given power
        turretRotater.setPower(power);
    }

    public double getTurretPositionDegreesNotOffField(){
        return (turretRotater.getCurrentPosition()/config.ticksPerDegree+ startingAngle);
    }
    public void turretSetIdealAngleUsingLLandPods(){
        setTurretPositionDegrees(Math.toDegrees(turretCopy.getHeading()),1);
        telemetry.addData("motor", turretRotater.getTargetPosition()/28);
        telemetry.addData("aimbots angle",Math.toDegrees(turretCopy.getHeading()));

        telemetry.update();
    }
    public void continuouslyAim(boolean trueOrFalse){
        aimContinuously = trueOrFalse;
    }
    public double getDistance(){
        turretCopy.update();
        double xVector = turretCopy.getDriveVector().getXComponent();
        double yVector = turretCopy.getDriveVector().getYComponent();
        double currentX = turretCopy.getPose().getX();
        double currentY = turretCopy.getPose().getY();
        //scalars
        double XYScalar = 0.8;
        //correct the heading, x, and y controllers based on current velocity
        double correctedXPos = currentX+ (xVector* XYScalar);
        double correctedYPos = currentY + (yVector* XYScalar);
        return Math.hypot(targetX-correctedXPos, targetY - correctedYPos);
    }
    public void setTurretUsingVelAim(){
        turretCopy.update();
        double hVel = Math.toDegrees(turretCopy.getAngularVelocity());
        double xVector = turretCopy.getVelocity().getYComponent();
        double yVector = turretCopy.getVelocity().getXComponent();
        double currentX = turretCopy.getPose().getX();
        double currentY = turretCopy.getPose().getY();
        //scalars
        //correct the heading, x, and y controllers based on current velocity
        double correctedXPos = currentX - (xVector* XY_SCALAR);
        double correctedYPos = currentY - (yVector* XY_SCALAR);
        double correctedHeadingPos = hVel * ANGULAR_SCALAR;
        setTurretPositionDegrees(90-Math.toDegrees(Math.atan2(targetX- correctedXPos,
                targetY - correctedYPos) +correctedHeadingPos),1);

    }

    /**
     * sets the hood to a specific launch angle
     * @param givenLaunchAngle is the desired launch angle
     */
    public void setHoodLaunchAngle(double givenLaunchAngle){
        double servoRange = config.hoodMaximumLaunchAngle - config.hoodMinimumLaunchAngle;
        double givenPosition = givenLaunchAngle/config.hoodMaximumLaunchAngle;
        rightHoodServo.setPosition(givenPosition);
        leftHoodServo.setPosition(1-givenPosition);
    }
    public void setServoPoseManaul(double pose){
        rightHoodServo.setPosition(pose);
        leftHoodServo.setPosition(pose);
    }
    /**
     *
     * @param rpm is the desiredRpm
     */
    public void setFlywheelToRPM(int rpm){
        controlSystem.setGoal(new KineticState(0.0, ((rpm*28)/60)));
    }
    public void setFlywheelToTPS(int tps){
        controlSystem.setGoal(new KineticState(0.0, tps));
    }

    public void update(){
        result = limelight.getLatestResult();

        if(aimContinuously){
            turretSetIdealAngleUsingLLandPods();
        }
        double power;
               power =  controlSystem.calculate(
                        new KineticState(0, rightFlywheelMotor.getVelocity())
                );

        leftFlywheelMotor.setPower(power);
        rightFlywheelMotor.setPower(power);
    }
    /**
     * returns a boolean telling whether the flywheel is at speed or not
     * @param speed the speed to check against the flywheel in rpm
     * @param error the amount of error of margin of rpm to still return true
     */
    public boolean flywheelIsUpToSpeed(int speed, double error){
        if(     (getRpm() < speed + error) &&
                (getRpm() > speed-error))     {
            return true;
        }
        else{
            return false;
        }
    }
    public double getRpm (){
        return rightFlywheelMotor.getVelocity()/config.ticksPerRevFlywheel*60;
    }
    public double getTx(){
        if(result != null) {
            return result.getTx();
        }
        else{
            return 0;
        }
    }
    public void setIntakeSpeed(double speed){
        intake.setPower(speed);
    }
    public int getFidicualResults(){
        List<LLResultTypes.FiducialResult> r = limelight.getLatestResult().getFiducialResults();
        if (r.isEmpty()) return 0;

        LLResultTypes.FiducialResult target = null;
        for (LLResultTypes.FiducialResult i: r) {
            if (i != null &&(i.getFiducialId() ==  Config.GPP || i.getFiducialId() ==  Config.PGP || i.getFiducialId() == Config.PPG)) {
                if(i.getFiducialId() ==  Config.PPG){
                    return Config.PPG;
                }
                else if(i.getFiducialId() ==  Config.PGP){
                    return Config.PGP;
                }
                else if(i.getFiducialId() ==  Config.GPP){
                    return Config.GPP;
                }
            }
        }
        return 0;
    }
    public void setPIDF_constants(double p,double i, double d, double f ){
        PIDFCoefficients coefficients = new PIDFCoefficients(p,i,d,f);
        turretRotater.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
    }
    public void setTurretOffset(double givenAngle){
        turretOffset = givenAngle;
    }
    public void setTurretStaringAngle(double angle){
        startingAngle = angle;
    }
    public void pipeLineSwitch(int targetPipeline){
        limelight.pipelineSwitch(targetPipeline);
    }




}
