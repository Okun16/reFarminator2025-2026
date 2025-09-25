package org.firstinspires.ftc.teamcode.Programs.Teleop;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Components.GlobalData;
@TeleOp(name="SimpleTeleOp")
public class TeleopTest extends OpMode{

    @Override
    public void init() {
        // Read the saved position
        telemetry.addLine("TeleOp Init");
        telemetry.addData("X from Auto", GlobalData.x);
        telemetry.addData("Y from Auto", GlobalData.y);
        telemetry.addData("Heading from Auto", GlobalData.heading);
    }

    @Override
    public void loop() {
        // Just continuously show stored values
        telemetry.addData("X from Auto", GlobalData.x);
        telemetry.addData("Y from Auto", GlobalData.y);
        telemetry.addData("Heading from Auto", GlobalData.heading);
        telemetry.update();
    }

}
