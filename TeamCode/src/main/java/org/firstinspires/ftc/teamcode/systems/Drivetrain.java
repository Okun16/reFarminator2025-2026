package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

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
    private IMUEx imu;
    private Limelight limelight;
    private PIDController pidControllerYaw;

    /* =========================
       CONTROL / STATE
       ========================= */
    public static double pYaw = 0.05, dYaw = 0; // ToDo: tune PID


    private final double TURNING_TO_TAG_POWER = 0.5;

    private enum ControlMode { ALIGNING_TO_TAG, MANUAL }
    private ControlMode controlMode;

    private GlobalData.Alliance alliance;

    private int prevTurningDirection;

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
    }

    public Drivetrain(IMU imu, double headingOffset,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.headingLocalizer = new IMUEx(imu, headingOffset);
        this.pidControllerYaw = new PIDController(pYaw, 0, dYaw);
        this.controlMode = ControlMode.MANUAL;
    }

    public Drivetrain(Limelight3A limelight3A,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack,
                      GlobalData.Alliance alliance, IMU imu) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.limelight = new Limelight(limelight3A, alliance);
        this.pidControllerYaw = new PIDController(pYaw, 0, dYaw);
        this.headingLocalizer = new IMUEx(imu);
        this.imu = new IMUEx(imu);
        this.controlMode = ControlMode.MANUAL;
        this.alliance = alliance;
        this.prevTurningDirection = 1;
        pidControllerYaw.setPID(pYaw, 0, dYaw);
    }


    /* =========================
       MAIN LOOP
       ========================= */
    public void start() {
        limelight.start();
    }

    public void operate() {
        limelight.operate();
        determineSpd();
        driveComponent.translateSpeedToPower();
        update();
    }


    /* =========================
       CONTROL METHODS
       ========================= */
    public void driveManually(double spdX, double spdY, double spdTurn) {
        controlMode = ControlMode.MANUAL;
        driveComponent.setSpeed(spdX, spdY, spdTurn);
        driveComponent.adjustSpeedForHeading(Math.toRadians(headingLocalizer.getHeading()));
    }

    public void alignToTag() {
        controlMode = ControlMode.ALIGNING_TO_TAG;
    }

    private void executeTagAlignment() {
        if (limelight.isTagDetected()){
            double Dt = limelight.getDyaw();
            double spdT = convertDiffToSpd(Dt, 0, pidControllerYaw);
            driveComponent.setSpeed(0, 0, spdT);
        }
        else {
            driveComponent.setSpeed(0,0, TURNING_TO_TAG_POWER * determineTurningDirection());
        }
    }

    public int determineTurningDirection() {

        double angle = headingLocalizer.getHeading() + 180;
        double lower, upper;
        if (alliance == GlobalData.Alliance.BLUE) {
            lower = 90;
            upper = 180;
        } else {
            lower = 0;
            upper = 90;
        }

        if (angle <= upper && angle >= lower){
            return prevTurningDirection;
        }

        double diffLower = Math.min(Math.abs(angle-lower), 360-Math.abs(angle-lower));
        double diffUpper = Math.min(Math.abs(angle-upper), 360-Math.abs(angle-upper));

        if (diffLower < diffUpper){
            prevTurningDirection = -1;
            return -1;
        }
        else{
            prevTurningDirection = 1;
            return 1;
        }
    }


    private void determineSpd() {
        if (controlMode == ControlMode.ALIGNING_TO_TAG) {
            executeTagAlignment();
        }
    }

    private double convertDiffToSpd(double diff, double target, PIDController pidController) {
        return pidController.calculate(diff, target);
    }

    private void update() {
        controlMode = ControlMode.MANUAL;
        prevTurningDirection = determineTurningDirection();
    }


    /* =========================
       TELEMETRY
       ========================= */
    public void displayData(Telemetry telemetry) {
        limelight.displayTelemetry(telemetry);
        telemetry.addData("spdX", driveComponent.getSpdX());
        telemetry.addData("spdY", driveComponent.getSpdY());
        telemetry.addData("spdT", driveComponent.getSpdTurn());
        telemetry.addData("control mode", controlMode);
        telemetry.addData("prev turning direction", prevTurningDirection);
        telemetry.addData("heading", imu.getHeading());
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