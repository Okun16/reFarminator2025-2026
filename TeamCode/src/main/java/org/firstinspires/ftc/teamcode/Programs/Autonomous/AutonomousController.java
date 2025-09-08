package org.firstinspires.ftc.teamcode.Programs.Autonomous;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

import org.firstinspires.ftc.teamcode.Components.GlobalData;
import org.firstinspires.ftc.teamcode.Components.roadRunner.MecanumDrive;

public class AutonomousController {


    private MecanumDrive drive;

    private final GlobalData.Alliance alliance;

    private OpMode opMode;

    public AutonomousController(OpMode opMode, Pose2d startPose, GlobalData.Alliance alliance) {
        this.opMode = opMode;
        this.alliance = alliance;
        initializeRobot(opMode.hardwareMap, startPose);
    }

    private void initializeRobot(HardwareMap hardwareMap, Pose2d startPose) {

        drive = new MecanumDrive(hardwareMap, startPose);
    }

    // --------- Common Actions ---------



    // --------- Common Helpers ---------
    public Action buildStrafeToLinearHeading(Pose2d start, Pose2d end) {
        return drive.actionBuilder(start)
                .strafeToLinearHeading(end.position, end.heading)
                .build();
    }
}
