package org.firstinspires.ftc.teamcode.Components;

import com.arcrobotics.ftclib.hardware.motors.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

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
        this.shooter = shooter;
        stage = ShootStage.IDLE;
    }

    public void operate(){
        switch(stage){
            case IDLE:
                break;
            case LAUNCH:
                break;
            case PREPARE:
                break;

        }
    }



}
