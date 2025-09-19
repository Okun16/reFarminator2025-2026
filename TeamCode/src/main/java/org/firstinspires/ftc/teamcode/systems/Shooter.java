package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Shooter {

    /* =========================
       COMPONENTS
       ========================= */
    private final CRServo rightFeeder;
    private final CRServo leftFeeder;
    private final DcMotor launcher;

    /* =========================
       STATES
       ========================= */
    private enum ShootStage {
        IDLE,
        PREPARE,
        LAUNCH
    }
    private ShootStage controlMode;

    /* =========================
       TIMERS & CONSTANTS
       ========================= */
    public static double PREPARE_MS = 1500;
    public static double LAUNCH_MS  = 4000;
    public static double SHOOTING_POWER = 0.85;
    public static double FEEDEING_POWER = 0.5;


    private final ElapsedTime timer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    private boolean hasTimerStarted;


    private static boolean prepared = false;
    private static boolean launchRequested;


    /* =========================
       CONSTRUCTOR
       ========================= */
    public Shooter(CRServo fr, CRServo fl, DcMotor shooter) {
        leftFeeder = fl;
        rightFeeder = fr;
        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);
        this.launcher = shooter;
        controlMode = ShootStage.IDLE;
        launchRequested = false;
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /* =========================
       MAIN OPERATION
       ========================= */
    public void operate() {

        switchHandler();

        switch (controlMode) {
            case IDLE:
                handleIdle();
                break;

            case PREPARE:
                handlePrepare();
                break;

            case LAUNCH:
                handleLaunch();
                break;
        }
        update();
    }


    private void switchHandler(){
        if(launchRequested){
            if(prepared) controlMode = ShootStage.LAUNCH;
            else controlMode = ShootStage.PREPARE;
        }
        else controlMode = ShootStage.IDLE;
    }

    private void update(){
        if(controlMode == ShootStage.IDLE) prepared = false;
    }

    /* =========================
       POWER CONTROL
       ========================= */
    private void setFeederPower(double power) {
        rightFeeder.setPower(power);
        leftFeeder.setPower(power);
    }

    private void setShooterPower(double power) {
        launcher.setPower(power);
    }

    private void startTimer(){
        if(!hasTimerStarted){
            hasTimerStarted = true;
            timer.reset();
        }
    }

    /* =========================
       STAGE HANDLERS
       ========================= */
    private void handleIdle() {
        setFeederPower(0);
        setShooterPower(0);
    }

    private void handlePrepare() {
        setShooterPower(SHOOTING_POWER);
        startTimer();
        if (timer.milliseconds() >= PREPARE_MS) {
            prepared = true;
            hasTimerStarted = false;
        }
    }

    private void handleLaunch() {
        setShooterPower(SHOOTING_POWER);
        setFeederPower(FEEDEING_POWER);
        startTimer();
        if (timer.milliseconds() >= LAUNCH_MS) {
            hasTimerStarted = false;
            controlMode = ShootStage.IDLE;
            launchRequested = false;
        }
    }

    /* =========================
       PUBLIC CONTROLS
       ========================= */

    public void launch() {
        launchRequested = true;
    }
}
