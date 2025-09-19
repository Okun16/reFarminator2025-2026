package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class DrivetrainDirectionTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotor rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotor leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotor rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        while (opModeIsActive()){
            if (gamepad1.x) leftFront.setPower(1);
            else leftFront.setPower(0);
            if (gamepad1.y) rightFront.setPower(1);
            else rightFront.setPower(0);
            if (gamepad1.b) rightBack.setPower(1);
            else rightBack.setPower(0);
            if (gamepad1.a) leftBack.setPower(1);
            else leftBack.setPower(0);

        }
    }
}
