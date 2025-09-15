package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Shooter {

    private CRServo feederRight;
    private CRServo feederLeft;
    private DcMotor shooter;

    private enum ShootStage{
        IDLE,
        PREPARE,
        LAUNCH
    }
    private ShootStage stage;

    public Shooter(CRServo fr, CRServo fl, DcMotor shooter){
        feederLeft = fl;
        feederRight = fr;
        feederRight.setDirection(DcMotorSimple.Direction.REVERSE);
        this.shooter = shooter;
        stage = ShootStage.IDLE;
    }

    public void operate(){
        switch(stage){
            case IDLE:
                setShooterPower(0);
                setFeederPower(0);
                break;
            case PREPARE:
                setFeederPower(1);
                break;
            case LAUNCH:
                setShooterPower(1);
                break;

        }
    }

    private void setFeederPower(double power){
        feederRight.setPower(power);
        feederLeft.setPower(power);
    }
    private void setShooterPower(double power){
        shooter.setPower(power);
    }

    private void setPrepareState(){
        if(stage == ShootStage.IDLE)stage = ShootStage.PREPARE;
    }

    private void setLaunchStage(){
        if(stage == ShootStage.PREPARE)stage = ShootStage.LAUNCH;
    }

}
