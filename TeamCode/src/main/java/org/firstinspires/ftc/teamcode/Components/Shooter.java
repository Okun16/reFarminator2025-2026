package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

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
    private static final long PREPARE_MS = 2000;
    private static final long LAUNCH_MS  = 1000;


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
        setShooterPower(1);
        startTimer();
        if (timer.milliseconds() >= PREPARE_MS) {
            prepared = true;
            hasTimerStarted = false;
        }
    }

    private void handleLaunch() {
        setShooterPower(1);
        setFeederPower(1);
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
