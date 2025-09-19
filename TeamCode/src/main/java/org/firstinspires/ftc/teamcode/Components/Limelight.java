package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Components.GlobalData;

import java.util.List;

public class Limelight {

    /* =========================
       CONSTANTS
       ========================= */
    private static final int PIPELINE = 7;
    private static final double LIMELIGHT_DELAY = 200; // ms

    /* =========================
       COMPONENTS
       ========================= */
    private final Limelight3A limelight;
    private final GlobalData.Alliance teamColor;
    private final ElapsedTime lastValidTimer = new ElapsedTime();

    /* =========================
       STATE VARIABLES
       ========================= */
    private LLResult llResult;
    private double Dx, Dy, Dyaw, Dz;
    private GlobalData.Pattern pattern;
    private boolean isTagDetected;

    /* =========================
       CONSTRUCTOR
       ========================= */
    public Limelight(Limelight3A limelight, GlobalData.Alliance teamColor) {
        this.limelight = limelight;
        this.teamColor = teamColor;

        Dx = 0;
        Dy = 0;
        Dyaw = 0;
        Dz = 0;
        pattern = GlobalData.Pattern.NONE;
        isTagDetected = false;

        limelight.pipelineSwitch(PIPELINE);
        lastValidTimer.reset();
    }

    /* =========================
       LIFECYCLE
       ========================= */
    public void start() {
        limelight.start();
    }

    public void operate() {
        llResult = limelight.getLatestResult();

        if (llResult.isValid()) {
            handleValidResult(llResult);
        } else {
            handleInvalidResult();
        }
    }

    /* =========================
       RESULT HANDLERS
       ========================= */
    private void handleValidResult(LLResult result) {
        List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();

        for (LLResultTypes.FiducialResult fr : fiducialResults) {
            if (isAllianceTag(fr)) {
                handleAllianceTag(fr);
            } else {
                handlePatternTag(fr);
            }
        }
    }

    private void handleInvalidResult() {
        if (lastValidTimer.milliseconds() > LIMELIGHT_DELAY) {
            isTagDetected = false;
            Dyaw = 0;
        }
    }

    private void handleAllianceTag(LLResultTypes.FiducialResult fr) {
        calculateTargetPose(fr);
        isTagDetected = true;
        lastValidTimer.reset();
    }

    private void handlePatternTag(LLResultTypes.FiducialResult fr) {
        findPattern(fr);
        if (lastValidTimer.milliseconds() > LIMELIGHT_DELAY) {
            isTagDetected = false;
        }
    }

    /* =========================
       HELPERS
       ========================= */
    private boolean isAllianceTag(LLResultTypes.FiducialResult fr) {
        return (teamColor == GlobalData.Alliance.BLUE && fr.getFiducialId() == 20) ||
                (teamColor == GlobalData.Alliance.RED && fr.getFiducialId() == 24);
    }

    private void calculateTargetPose(LLResultTypes.FiducialResult fr) {
        Dz = -fr.getTargetPoseCameraSpace().getPosition().z;
        Dx = fr.getTargetPoseCameraSpace().getPosition().x;
        Dyaw = Math.toDegrees(Math.atan(Dx / Dz));
    }

    private void findPattern(LLResultTypes.FiducialResult fr) {
        switch (fr.getFiducialId()) {
            case 21: pattern = GlobalData.Pattern.GPP; break;
            case 22: pattern = GlobalData.Pattern.PGP; break;
            case 23: pattern = GlobalData.Pattern.PPG; break;
            default: pattern = GlobalData.Pattern.NONE;
        }
    }

    /* =========================
       GETTERS
       ========================= */
    public double getDx() { return Dx; }
    public double getDy() { return Dy; }
    public double getDz() { return Dz; }
    public double getDyaw() { return Dyaw; }
    public boolean isTagDetected() { return isTagDetected; }
    public GlobalData.Pattern getMotifPattern() { return pattern; }

    /* =========================
       TELEMETRY
       ========================= */
    public void displayTelemetry(Telemetry telemetry) {
        telemetry.addData("Dx", Dx);
        telemetry.addData("Dz", Dz);
        telemetry.addData("Dyaw", Dyaw);
        telemetry.addData("Tag Detected", isTagDetected);
        telemetry.addData("Pattern", pattern);
    }
}
