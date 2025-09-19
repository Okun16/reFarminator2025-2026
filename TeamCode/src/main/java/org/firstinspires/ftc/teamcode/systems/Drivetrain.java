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

    public static double FRICTION_COUNTERACT = 10;

    private enum ControlMode { ALIGNING_TO_TAG, MANUAL }
    private ControlMode controlMode;

    private GlobalData.Alliance alliance;

    private double currentTurningDirectionTagFinding;
    private double prevTurningDirectionTagFinding;

    private boolean prevDetectedTag;

    private double reqSpdX, reqSpdY, reqSpdT;

    private boolean isTagAlignmentRequired;

    private ElapsedTime timer;
    private boolean timerStarted;
    public static double YAW_STATIC_TIME_TOLERANCE = 0.2;
    public static double YAW_SUPER_CLOSE_RANGE = 0.2;
    private boolean inFinalAlignmentStage;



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


    public Drivetrain(Limelight3A limelight3A,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack,
                      GlobalData.Alliance alliance, IMU imu) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.limelight = new Limelight(limelight3A, alliance);
        this.pidControllerYaw = new PIDController(pYaw, 0, dYaw);
        this.headingLocalizer = new IMUEx(imu);
        this.controlMode = ControlMode.MANUAL;
        this.alliance = alliance;
        this.prevTurningDirectionTagFinding = 1;
        this.currentTurningDirectionTagFinding = 1;
        prevDetectedTag = false;
        isTagAlignmentRequired = true;
        timer = new ElapsedTime();
        timerStarted = false;
        inFinalAlignmentStage = false;
    }



    /* =========================
       MAIN LOOP
       ========================= */
    public void start() {
        limelight.start();
    }

    public void operate() {
        if (isTagAlignmentRequired){
            limelight.operate();
        }
        determineSpd();
        driveComponent.translateSpeedToPower();
        update();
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

    public void alignToTag() {
        controlMode = ControlMode.ALIGNING_TO_TAG;
    }

    private void executeTagAlignment() {
        driveComponent.activateFastMode();
        if (limelight.isTagDetected()){
            double Dt = limelight.getDyaw();
            double pidSpdTComponent = convertDiffToSpd(Dt, 0);
            if (!timerStarted){
                timer.reset();
                timerStarted = true;
            }
            if (timerStarted && timer.seconds() > YAW_STATIC_TIME_TOLERANCE) {
                timerStarted = false;

                if (dYaw < YAW_SUPER_CLOSE_RANGE){
                    inFinalAlignmentStage = true;
                }
                else {
                    inFinalAlignmentStage = false;
                }

            }
            if (inFinalAlignmentStage){
                driveComponent.setSpeed(0, 0, pidSpdTComponent * FRICTION_COUNTERACT);
            }
            else driveComponent.setSpeed(0, 0, pidSpdTComponent);
        }
        else {
            driveComponent.setSpeed(0,0, determineTagFindingTurningSpeed());
        }
    }

    public double determineTagFindingTurningSpeed() {

        double angle = headingLocalizer.getHeading() + 180;
        double lower, upper;
        if (alliance == GlobalData.Alliance.BLUE) {
            lower = 0;
            upper = 90;
        } else {
            lower = 90;
            upper = 180;
        }

        double diffLower = Math.min(Math.abs(angle-lower), 360-Math.abs(angle-lower));
        double diffUpper = Math.min(Math.abs(angle-upper), 360-Math.abs(angle-upper));

        boolean shouldTurnClockwise = true;

        if (diffLower < diffUpper){
            shouldTurnClockwise = false;
        }

        double closeToLower = lower - CLOSE_TO_TAG_RANGE_TOLERANCE;
        double closeToUpper = upper + CLOSE_TO_TAG_RANGE_TOLERANCE;

        if (angle <= upper && angle >= lower){
            if (prevDetectedTag && !limelight.isTagDetected()) {
                currentTurningDirectionTagFinding = -1 * prevTurningDirectionTagFinding;
                return currentTurningDirectionTagFinding * TURNING_CLOSE_TO_TAG_SPEED;
            }
            else return prevTurningDirectionTagFinding * TURNING_IN_TAG_RANGE_SPEED;
        }

        else if (angle <= closeToUpper && angle >= closeToLower){
            if (shouldTurnClockwise) currentTurningDirectionTagFinding = 1;
            else currentTurningDirectionTagFinding = -1;
            return currentTurningDirectionTagFinding * TURNING_CLOSE_TO_TAG_RANGE_SPEED;
        }

        else {
            if (shouldTurnClockwise) currentTurningDirectionTagFinding = 1;
            else currentTurningDirectionTagFinding = -1;
            return currentTurningDirectionTagFinding * TURNING_TO_TAG_RANGE_SPEED;
        }

    }


    private void determineSpd() {
        if (controlMode == ControlMode.ALIGNING_TO_TAG) {
            executeTagAlignment();
        }
        else {
            driveComponent.setSpeed(reqSpdX, reqSpdY, reqSpdT);
            driveComponent.adjustSpeedForHeading(Math.toRadians(headingLocalizer.getHeading()));
        }
    }

    private double convertDiffToSpd(double diff, double target) {
        pidControllerYaw.setPID(pYaw, 0, dYaw);
        return pidControllerYaw.calculate(diff, target);
    }

    private void update() {
        controlMode = ControlMode.MANUAL;
        if (isTagAlignmentRequired){
            prevTurningDirectionTagFinding = currentTurningDirectionTagFinding;
            prevDetectedTag = limelight.isTagDetected();
        }
    }


    /* =========================
       TELEMETRY
       ========================= */
    public void displayData(Telemetry telemetry) {
        limelight.displayTelemetry(telemetry);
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