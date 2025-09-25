package org.firstinspires.ftc.teamcode.Programs.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Components.GlobalData;


@Autonomous(name="SimpleAuto")
public class AutoTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Wait for start
        waitForStart();

        // Example: pretend dead wheels say we ended at (50, 100) with heading 90°
        double xPos = 50;
        double yPos = 100;
        double heading = 90;

        // Save values to GlobalData
        GlobalData.x = xPos;
        GlobalData.y = yPos;
        GlobalData.heading = heading;

        telemetry.addLine("Auto Finished");
        telemetry.addData("Saved X", GlobalData.x);
        telemetry.addData("Saved Y", GlobalData.y);
        telemetry.addData("Saved Heading", GlobalData.heading);
        telemetry.update();

        // Keep alive so you can see telemetry until stop is pressed
        sleep(2000);
    }
}
