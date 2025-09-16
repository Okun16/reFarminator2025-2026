package org.firstinspires.ftc.teamcode.Programs.Teleop;

import android.annotation.SuppressLint;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.Shooter;
import org.firstinspires.ftc.teamcode.systems.Drivetrain;

public class TeleopController {

    /* =========================
       COMPONENTS & INPUT
       ========================= */
    private final Drivetrain drivetrain;
    private final Shooter shooter;

    private final GamepadEx gamepadEx1;
    private final GamepadEx gamepadEx2;

    private final Telemetry telemetry;

    /* =========================
       CLASS VARIABLES
   ========================= */

    private long lastLoopTime = System.nanoTime();
    private double loopHz = 0;


    /* =========================
       CONFIGURATION CONSTANTS
       ========================= */
    private static final double TRIGGER_DOWN_TOLERANCE = 0.05;

    /* =========================
       CONSTRUCTOR
       ========================= */

    public TeleopController(OpMode opMode, GlobalData.Alliance alliance, double headingOffset) {

        HardwareMap hardwareMap = opMode.hardwareMap;

        this.telemetry = opMode.telemetry;

        // Initialize the Drivetrain with OTOS and 4 drive motors
        this.drivetrain = new Drivetrain(
                hardwareMap.get(SparkFunOTOS.class, "otos"), Math.toRadians(0),
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                hardwareMap.get(DcMotorEx.class, "leftBack"),
                hardwareMap.get(DcMotorEx.class, "rightFront"),
                hardwareMap.get(DcMotorEx.class, "rightBack")
        );
        this.shooter = new Shooter(hardwareMap.get(CRServo.class, "feederRight"),
                hardwareMap.get(CRServo.class, "feederRight"),
                hardwareMap.get(DcMotorEx.class, "launcher")
        );


        this.gamepadEx1 = new GamepadEx(opMode.gamepad1);
        this.gamepadEx2 = new GamepadEx(opMode.gamepad2);

    }

    /* =========================
       MAIN OPERATION LOOP
       ========================= */
    public void operate() {
        operateDrivetrain();
        operateTelemetry();
        operateGamepads();
    }


    /* =========================
       ARM CONTROL LOGIC
       ========================= */

    /* =========================
       DRIVETRAIN CONTROL LOGIC
       ========================= */

    private void operateDrivetrain() {
        // Toggle speed mode on button A press (gamepad1)
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.A)) {
            drivetrain.changeSpdMode();
        }


        // Reset heading on button X press (gamepad1)
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.X)) {
            drivetrain.resetHeading();
        }

        // Drive robot manually using left stick (translation) and right stick (rotation)
        drivetrain.moveManually(
                gamepadEx1.getLeftX(),
                gamepadEx1.getLeftY(),
                gamepadEx1.getRightX()
        );

        drivetrain.operate();
    }

    private void operateShooter(){
        if(gamepadEx1.isDown(GamepadKeys.Button.B)) {
            shooter.launch();
        } else {
            shooter.idle();
        }

        if(gamepadEx1.wasJustPressed(GamepadKeys.Button.A)){
            shooter.prepare();
        }
    }


    @SuppressLint("DefaultLocale")
    private String getLoopsPerSecond() {
        long now = System.nanoTime();
        double loopTimeSec = (now - lastLoopTime) / 1e9;
        lastLoopTime = now;

        if (loopTimeSec > 0) {
            loopHz = 1.0 / loopTimeSec;
        }
        return String.format("%.1f", loopHz);
    }


    private void operateTelemetry(){
        telemetry.addData("heading", drivetrain.getHeading());
        telemetry.update();
    }

    private void operateGamepads(){
        gamepadEx1.readButtons();
        gamepadEx2.readButtons();
    }




}
