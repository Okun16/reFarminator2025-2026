package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    /* =========================
       COMPONENTS
       ========================= */
    private CRServo feederRight;
    private CRServo feederLeft;
    private DcMotor shooter;

    /* =========================
       STATES
       ========================= */
    private enum ShootStage {
        IDLE,
        PREPARE,
        LAUNCH
    }
    private ShootStage mode;

    /* =========================
       TIMERS & CONSTANTS
       ========================= */
    private static final long PREPARE_MS = 500;
    private static final long LAUNCH_MS  = 1000;
    private static final long BREAK_MS   = 200;

    private final ElapsedTime timer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    private boolean hasTimerStarted;


    private static boolean prepared = false;

    /* =========================
       CONSTRUCTOR
       ========================= */
    public Shooter(CRServo fr, CRServo fl, DcMotor shooter) {
        feederLeft = fl;
        feederRight = fr;
        feederRight.setDirection(DcMotorSimple.Direction.REVERSE);
        this.shooter = shooter;
        mode = ShootStage.IDLE;
    }

    /* =========================
       MAIN OPERATION
       ========================= */
    public void operate() {
        switch (mode) {
            case IDLE:
                handleIdleStage();
                prepared = false;
                break;

            case PREPARE:
                prepared = true;
                handlePrepareState();
                break;

            case LAUNCH:
                if (!prepared) {
                    handlePreparation();
                }
                handleLaunchStage();
                break;
        }
    }

    /* =========================
       POWER CONTROL
       ========================= */
    private void setFeederPower(double power) {
        feederRight.setPower(power);
        feederLeft.setPower(power);
    }

    private void setShooterPower(double power) {
        shooter.setPower(power);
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
    private void handleIdleStage() {
        setFeederPower(0);
        setShooterPower(0);
    }

    private void handlePrepareState() {
        setShooterPower(1);
        setFeederPower(0);
    }


    private void handlePreparation() {
        setShooterPower(1);
        startTimer();
        if (timer.milliseconds() >= PREPARE_MS) {
            prepared = true;
            hasTimerStarted = false;
        }
    }

    private void handleLaunchStage() {
        setShooterPower(1);
        setFeederPower(1);
        startTimer();
        if (timer.milliseconds() >= BREAK_MS) {
            setFeederPower(0);
            hasTimerStarted = false;
        }
    }

    /* =========================
       PUBLIC CONTROLS
       ========================= */
    public void idle() {
        startTimer();
        if (timer.milliseconds() <= LAUNCH_MS) {
            mode = ShootStage.IDLE;
            hasTimerStarted = false;
        }
    }

    public void prepare() {
        mode = ShootStage.PREPARE;
    }

    public void launch() {
        mode = ShootStage.LAUNCH;
    }
}
