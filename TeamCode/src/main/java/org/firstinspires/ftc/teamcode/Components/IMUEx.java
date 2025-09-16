package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class IMUEx implements HeadingLocalizer {

    private BHI260IMU imu;
    private final RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private final RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    private double headingOffset;

    public IMUEx(BHI260IMU imu){
        this.imu = imu;
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logoFacingDirection, usbFacingDirection)));
        imu.resetYaw();
        headingOffset = 0;
    }

    public IMUEx(BHI260IMU imu, double headingOffset){
        this.imu = imu;
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logoFacingDirection, usbFacingDirection)));
        imu.resetYaw();
        this.headingOffset = headingOffset;
    }

    @Override
    public double getHeading(){
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) + headingOffset;
    }

    @Override
    public void resetHeading(){
        imu.resetYaw();
    }
}