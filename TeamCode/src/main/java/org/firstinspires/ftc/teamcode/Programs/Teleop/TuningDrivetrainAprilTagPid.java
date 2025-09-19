package org.firstinspires.ftc.teamcode.Programs.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.IMUEx;

@TeleOp(name="TuningDrivetrainAprilTagPid", group="Main Teleop")  // Registers this as a TeleOp mode named "RedTeleop"
public class TuningDrivetrainAprilTagPid extends LinearOpMode {

    private TeleopController teleopController;  // Handles the main TeleOp logic

    private double HEADING_OFFSET = 0;

    public static double p = 0, d = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize TeleopController with hardware map, gamepads, and RED alliance

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        teleopController = new TeleopController(
                this,
                GlobalData.Alliance.RED,
                HEADING_OFFSET
        );



        // Wait for the driver to press START on the Driver Station
        waitForStart();

        teleopController.start();
        // Main loop runs while OpMode is active (until STOP is pressed)
        while (opModeIsActive()) {
            teleopController.operate();  // Execute TeleOp periodic actions
        }
    }
}
