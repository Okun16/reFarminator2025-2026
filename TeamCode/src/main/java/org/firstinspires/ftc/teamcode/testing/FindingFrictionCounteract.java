package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.IMUEx;
import org.firstinspires.ftc.teamcode.systems.Drivetrain;

@Autonomous
@Config
public class FindingFrictionCounteract extends LinearOpMode {

    Drivetrain drivetrain;
    ElapsedTime timer;

    public static double CHECKING_INTERVALS = 0.5;
    public static double CHECKING_DURATIONS = 1.5;
    public static double HEADING_DIFFERENCE_TOLERANCE = 1;
    public static double POWER_JUMPS = 0.01;

    @Override
    public void runOpMode() throws InterruptedException {

        timer = new ElapsedTime();

        drivetrain = new Drivetrain(
                hardwareMap.get(IMU.class, "imu"), 0,
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                hardwareMap.get(DcMotorEx.class, "leftBack"),
                hardwareMap.get(DcMotorEx.class, "rightFront"),
                hardwareMap.get(DcMotorEx.class, "rightBack")
        );


        waitForStart();
        timer.reset();
        boolean inRestPhase = false;
        boolean timerStarted = false;
        double power = 0;
        double currentHeading;
        double difference = 0;
        double prevHeading = 0;
        while (opModeIsActive()){
            if (inRestPhase){

                if (!timerStarted){
                    timer.reset();
                    timerStarted = true;
                }

                drivetrain.driveManually(0,0,0);

                if (timer.seconds() >= CHECKING_INTERVALS && timerStarted){
                    timerStarted = false;
                    inRestPhase = false;
                }
            }
            else {
                drivetrain.driveManually(0,0,power);
                if (!timerStarted){
                    timer.reset();
                    timerStarted = true;
                    power += POWER_JUMPS;
                }

                if (timerStarted && CHECKING_DURATIONS <= timer.seconds()){
                    currentHeading = drivetrain.getHeading();
                    difference = Math.abs(prevHeading-currentHeading);
                    prevHeading = currentHeading;
                    inRestPhase = true;
                    timerStarted = false;
                    if (difference > HEADING_DIFFERENCE_TOLERANCE) break;


                }

            }


            drivetrain.operate();

            telemetry.addData("power", power);
            telemetry.addData("checking intervals", CHECKING_INTERVALS);
            telemetry.addData("checking durations", CHECKING_DURATIONS);
            telemetry.addData("power jumps", POWER_JUMPS);
            telemetry.addData("heading difference tolerance", HEADING_DIFFERENCE_TOLERANCE);
            telemetry.addData("heading difference", difference);
            telemetry.update();
        }

        while (opModeIsActive()) {
            telemetry.addData("heading change", difference);
            telemetry.addData("friction counteract:", power);
            telemetry.update();
        }
    }
}
