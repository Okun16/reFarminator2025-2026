package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.HeadingLocalizer;
import org.firstinspires.ftc.teamcode.Components.IMUEx;
import org.firstinspires.ftc.teamcode.Components.Limelight;
import org.firstinspires.ftc.teamcode.Components.MecanumDriveComponent;
import org.firstinspires.ftc.teamcode.Components.Otos;

@Config
public class Drivetrain {

    /* =========================
       COMPONENTS
       ========================= */
    private MecanumDriveComponent driveComponent;
    private HeadingLocalizer headingLocalizer;
    private Limelight limelight;
    private PIDController pidControllerYaw;

    /* =========================
       CONTROL / STATE
       ========================= */
    public static double pYaw = 0.03, dYaw = 0; // ToDo: tune PID

    public static double TURNING_TO_TAG_RANGE_SPEED = 1;
    public static double TURNING_IN_TAG_RANGE_SPEED = 0.25;
    public static double CLOSE_TO_TAG_RANGE_TOLERANCE = 20;
    public static double TURNING_CLOSE_TO_TAG_SPEED = 0.1;
    public static double TURNING_CLOSE_TO_TAG_RANGE_SPEED = 0.5;

    private enum ControlMode { ALIGNING_TO_TAG, MANUAL }
    private ControlMode controlMode;

    private GlobalData.Alliance alliance;

    private double currentTurningDirectionTagFinding;
    private double prevTurningDirectionTagFinding;

    private boolean prevDetectedTag;

    private double reqSpdX, reqSpdY, reqSpdT;

    private boolean isTagAlignmentRequired;



    /* =========================
       CONSTRUCTORS
       ========================= */
    public Drivetrain(SparkFunOTOS otosSensor, double headingOffset,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.headingLocalizer = new Otos(otosSensor, headingOffset);
        this.pidControllerYaw = new PIDController(pYaw, 0, dYaw);
        this.controlMode = ControlMode.MANUAL;
        isTagAlignmentRequired = false;
    }

    public Drivetrain(IMU imu, double headingOffset,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.headingLocalizer = new IMUEx(imu, headingOffset);
        this.pidControllerYaw = new PIDController(pYaw, 0, dYaw);
        this.controlMode = ControlMode.MANUAL;
        isTagAlignmentRequired = false;
    }


    /* =========================
       MAIN LOOP
       ========================= */

    public void operate() {
        driveComponent.translateSpeedToPower();
    }


    /* =========================
       CONTROL METHODS
       ========================= */
    public void driveManually(double spdX, double spdY, double spdTurn) {
        controlMode = ControlMode.MANUAL;
        reqSpdT = spdTurn;
        reqSpdX = spdX;
        reqSpdY = spdY;
    }







    private void determineSpd() {
        driveComponent.setSpeed(reqSpdX, reqSpdY, reqSpdT);
        driveComponent.adjustSpeedForHeading(Math.toRadians(headingLocalizer.getHeading()));
    }

    private double convertDiffToSpd(double diff, double target) {
        pidControllerYaw.setPID(pYaw, 0, dYaw);
        return pidControllerYaw.calculate(diff, target);
    }



    /* =========================
       TELEMETRY
       ========================= */
    public void displayData(Telemetry telemetry) {
        telemetry.addData("spdT", driveComponent.getSpdTurn());
        telemetry.addData("control mode", controlMode);
        telemetry.addData("prev turning direction", prevTurningDirectionTagFinding);
        telemetry.addData("heading", headingLocalizer.getHeading());
        telemetry.addData("calculated heading", headingLocalizer.getHeading() + 180);
    }


    /* =========================
       EXTERNAL INTERFACE
       ========================= */
    public void changeSpdMode() {
        driveComponent.toggleSpeedMode();
    }

    public void resetHeading() {
        headingLocalizer.resetHeading();
    }

    public double getHeading() {
        return headingLocalizer.getHeading();
    }

    public double getSpdX() {
        return driveComponent.getSpdX();
    }

    public double getSpdY() {
        return driveComponent.getSpdY();
    }

    public double getSpdTurn() {
        return driveComponent.getSpdTurn();
    }
}