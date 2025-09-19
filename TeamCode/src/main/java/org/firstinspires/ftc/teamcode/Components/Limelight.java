package org.firstinspires.ftc.teamcode.Components;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

@Config
public class Limelight {

    /* =========================
       CONSTANTS
       ========================= */
    private static final int PIPELINE = 7;
    public static final double LIMELIGHT_DELAY = 200; // ms

    /* =========================
       COMPONENTS
       ========================= */
    private final Limelight3A limelight;
    private final GlobalData.Alliance teamColor;
    private final ElapsedTime lastValidTimer = new ElapsedTime();

    /* =========================
       CACHED VALUES
       ========================= */
    private LLResult cached_llResult;
    private double cached_Dx, cached_Dy, cached_Dyaw, cached_Dz;
    private GlobalData.Pattern cached_pattern;
    private boolean cached_isTagDetected;
    private boolean cached_isAllianceTag;

    /* =========================
       CONSTRUCTOR
       ========================= */
    public Limelight(Limelight3A limelight, GlobalData.Alliance teamColor) {
        this.limelight = limelight;
        this.teamColor = teamColor;

        cached_Dx = 0;
        cached_Dy = 0;
        cached_Dyaw = 0;
        cached_Dz = 0;
        cached_pattern = GlobalData.Pattern.NONE;
        cached_isTagDetected = false;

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
        cached_llResult = limelight.getLatestResult();

        if (cached_llResult.isValid()) {
            handleValidResult(cached_llResult);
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
            cached_isTagDetected = false;
        }
    }

    private void handleAllianceTag(LLResultTypes.FiducialResult fr) {
        calculateTargetPose(fr);
        cached_isTagDetected = true;
        lastValidTimer.reset();
    }

    private void handlePatternTag(LLResultTypes.FiducialResult fr) {
        findPattern(fr);
        if (lastValidTimer.milliseconds() > LIMELIGHT_DELAY) {
            cached_isTagDetected = false;
        }
    }

    /* =========================
       HELPERS
       ========================= */
    private boolean isAllianceTag(LLResultTypes.FiducialResult fr) {
        cached_isAllianceTag = (teamColor == GlobalData.Alliance.BLUE && fr.getFiducialId() == 20) ||
                (teamColor == GlobalData.Alliance.RED && fr.getFiducialId() == 24);
        return cached_isAllianceTag;
    }

    private void calculateTargetPose(LLResultTypes.FiducialResult fr) {
        cached_Dz = fr.getTargetPoseCameraSpace().getPosition().z;
        cached_Dx = fr.getTargetPoseCameraSpace().getPosition().y;
        cached_Dy = -fr.getTargetPoseCameraSpace().getPosition().x;
        cached_Dyaw = Math.toDegrees(Math.atan(cached_Dx / cached_Dz));
    }

    private void findPattern(LLResultTypes.FiducialResult fr) {
        switch (fr.getFiducialId()) {
            case 21: cached_pattern = GlobalData.Pattern.GPP; break;
            case 22: cached_pattern = GlobalData.Pattern.PGP; break;
            case 23: cached_pattern = GlobalData.Pattern.PPG; break;
            default: cached_pattern = GlobalData.Pattern.NONE;
        }
    }

    /* =========================
       GETTERS
       ========================= */
    public double getDx() { return cached_Dx; }
    public double getDy() { return cached_Dy; }
    public double getDz() { return cached_Dz; }
    public double getDyaw() { return cached_Dyaw; }
    public boolean isTagDetected() { return cached_isTagDetected; }
    public GlobalData.Pattern getMotifPattern() { return cached_pattern; }

    /* =========================
       TELEMETRY
       ========================= */
    public void displayTelemetry(Telemetry telemetry) {
        telemetry.addData("Dx", cached_Dx);
        telemetry.addData("Dz", cached_Dz);
        telemetry.addData("Dy", cached_Dy);
        telemetry.addData("Dyaw", cached_Dyaw);
        telemetry.addData("Tag Detected", cached_isTagDetected);
        telemetry.addData("Pattern", cached_pattern);
        telemetry.addData("isAllianceTag", cached_isAllianceTag);
    }
}
