package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.HeadingLocalizer;
import org.firstinspires.ftc.teamcode.Components.IMUEx;
//import org.firstinspires.ftc.teamcode.Components.Limelight;
import org.firstinspires.ftc.teamcode.Components.MecanumDriveComponent;
import org.firstinspires.ftc.teamcode.Components.Otos;


@Config
public class Drivetrain {

    /* =========================
       COMPONENTS
       ========================= */
    private final  MecanumDriveComponent driveComponent;

    HeadingLocalizer headingLocalizer;  //otos rep


    /* =========================
       CONSTRUCTOR
       ========================= */
    public Drivetrain(SparkFunOTOS otosSensor, double headingOffset,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.headingLocalizer = new Otos(otosSensor, headingOffset);
    }

    public Drivetrain(BHI260IMU imu, double headingOffset,
                      DcMotor leftFront, DcMotor leftBack,
                      DcMotor rightFront, DcMotor rightBack) {
        this.driveComponent = new MecanumDriveComponent(leftFront, rightFront, leftBack, rightBack);
        this.headingLocalizer = new IMUEx(imu, headingOffset);
    }


    public void operate() {
        driveComponent.translateSpeedToPower();
    }


    /* =========================
       INTERNAL SPEED CALCULATION
//       ========================= */
    public void driveManually(double spdX, double spdY, double spdTurn) {
        determineSpd(spdX, spdY,spdTurn);
    }




    private void determineSpd(double spdX, double spdY, double spdTurn){
        driveComponent.setSpeed( spdX,  spdY, spdTurn);
        driveComponent.adjustSpeedForHeading(headingLocalizer.getHeading());
    }


    public void displayData(Telemetry telemetry){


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

    public double getHeading(){
        return headingLocalizer.getHeading();
    }

    public double getSpdX(){
        return driveComponent.getSpdX();
    }

    public double getSpdY(){
        return driveComponent.getSpdY();
    }

    public double getSpdTurn(){
        return driveComponent.getSpdTurn();
    }

}