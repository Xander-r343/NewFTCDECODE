package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Configs.Config;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
@TeleOp
public class aimtester extends OpMode {
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    Turret turret;
    Config config = new Config();
    double previousLeftX;
    double previousLeftY;
    double previousRightX;
    boolean driveEnable;



    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72, Math.toRadians(90)));
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        turret = new Turret(hardwareMap,  config.RedAlliance, follower, telemetry);
        follower.update();
    }

    @Override
    public void start(){
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        if(gamepad1.a){
            follower.startTeleopDrive();
            driveEnable = !driveEnable;
        }
        if(follower.getPose() != null) {
            turret.setTurretUsingVelAim();
        }
        if(driveEnable) {
            follower.setTeleOpDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }
    }
}
