package org.firstinspires.ftc.teamcode.SUBS;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@Config
public class LLcluster {
    private Limelight3A limelight;
    private LLResult latestResult = null; // Cached once per loop

    public static Position cameraPosition = new Position(DistanceUnit.INCH, 0, 3, 13.875, 0);
    public static YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0);

    // Tune this in FTC Dashboard! Degrees to shift toward center when only ONE tag is seen.
    // Use a negative value if a single-tag lock shifts the wrong way.
    public static double SINGLE_TAG_OFFSET_DEG = 5.0;

    public void init(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0); // Make sure your AprilTag pipeline is in slot 0 in the Web UI!
        limelight.start();
    }

    // Call this ONCE per loop inside HARDWARECONFIG.dobulk()
    public void update() {
        if (limelight != null) {
            latestResult = limelight.getLatestResult();
        }
    }

    public void sendToDash() {
        // Left empty for dashboard config integration
    }

    // --- LEFT VS. RIGHT TAG ID MAPPING ---
    // Swap the IDs between Left and Right if your physical tag layout is reversed
    private boolean isLeftAllianceTag(int id, boolean isRedAlliance) {
        if (isRedAlliance) {
            return id == 31 || id == 35; // Red Left tags
        } else {
            return id == 39 || id == 43; // Blue Left tags
        }
    }

    private boolean isRightAllianceTag(int id, boolean isRedAlliance) {
        if (isRedAlliance) {
            return id == 32 || id == 36; // Red Right tags
        } else {
            return id == 40 || id == 44; // Blue Right tags
        }
    }

    private boolean isMatchingAllianceTag(int id, boolean isRedAlliance) {
        return isLeftAllianceTag(id, isRedAlliance) || isRightAllianceTag(id, isRedAlliance);
    }

    // Check if any tag belonging to the active alliance is detected
    public boolean isAllianceTagDetected(boolean isRedAlliance) {
        if (latestResult != null && latestResult.isValid()) {
            for (LLResultTypes.FiducialResult fiducial : latestResult.getFiducialResults()) {
                if (isMatchingAllianceTag(fiducial.getFiducialId(), isRedAlliance)) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Aims at the exact midpoint if both Left and Right tags are seen.
     * If only one side is seen, applies +/- SINGLE_TAG_OFFSET_DEG to aim at the virtual center.
     */
    public double getAllianceBearing(boolean isRedAlliance) {
        if (latestResult == null || !latestResult.isValid()) {
            return 0.0;
        }

        double leftTxSum = 0.0;
        int leftCount = 0;
        double rightTxSum = 0.0;
        int rightCount = 0;

        for (LLResultTypes.FiducialResult fiducial : latestResult.getFiducialResults()) {
            int id = fiducial.getFiducialId();
            if (isLeftAllianceTag(id, isRedAlliance)) {
                leftTxSum += fiducial.getTargetXDegrees();
                leftCount++;
            } else if (isRightAllianceTag(id, isRedAlliance)) {
                rightTxSum += fiducial.getTargetXDegrees();
                rightCount++;
            }
        }

        boolean sawLeft = leftCount > 0;
        boolean sawRight = rightCount > 0;

        if (sawLeft && sawRight) {
            // BOTH sides seen: lock onto the exact midpoint between Left and Right tags
            double avgLeftTx = leftTxSum / leftCount;
            double avgRightTx = rightTxSum / rightCount;
            double centerTx = (avgLeftTx + avgRightTx) / 2.0;
            return -centerTx;
        } else if (sawLeft) {
            // ONLY Left tag seen: shift target to the right (+tx) toward the middle
            double avgLeftTx = leftTxSum / leftCount;
            double estimatedCenterTx = avgLeftTx + SINGLE_TAG_OFFSET_DEG;
            return -estimatedCenterTx;
        } else if (sawRight) {
            // ONLY Right tag seen: shift target to the left (-tx) toward the middle
            double avgRightTx = rightTxSum / rightCount;
            double estimatedCenterTx = avgRightTx - SINGLE_TAG_OFFSET_DEG;
            return -estimatedCenterTx;
        }

        return 0.0;
    }

    // Averages entry angle across all visible alliance tags so it doesn't jump between tags
    public double getAllianceEntryAngle(boolean isRedAlliance) {
        if (latestResult != null && latestResult.isValid()) {
            double xSum = 0.0;
            double zSum = 0.0;
            int count = 0;

            for (LLResultTypes.FiducialResult fiducial : latestResult.getFiducialResults()) {
                if (isMatchingAllianceTag(fiducial.getFiducialId(), isRedAlliance)) {
                    Pose3D pose = fiducial.getCameraPoseTargetSpace();
                    if (pose != null && pose.getPosition().z != 0) {
                        xSum += Math.abs(pose.getPosition().x);
                        zSum += Math.abs(pose.getPosition().z);
                        count++;
                    }
                }
            }
            if (count > 0 && zSum != 0) {
                return Math.toDegrees(Math.atan2(xSum / count, zSum / count));
            }
        }
        return 0.0;
    }

    // Averages true diagonal distance across all visible alliance tags
    public double getAllianceDistance(boolean isRedAlliance) {
        if (latestResult != null && latestResult.isValid()) {
            double distSum = 0.0;
            int count = 0;

            for (LLResultTypes.FiducialResult fiducial : latestResult.getFiducialResults()) {
                if (isMatchingAllianceTag(fiducial.getFiducialId(), isRedAlliance)) {
                    Pose3D pose = fiducial.getCameraPoseTargetSpace();
                    if (pose != null) {
                        double x = pose.getPosition().x;
                        double z = pose.getPosition().z;
                        distSum += Math.hypot(x, z) * 39.3701;
                        count++;
                    }
                }
            }
            if (count > 0) {
                return distSum / count;
            }
        }
        return 0.0;
    }

    public double getDistance() {
        if (latestResult != null && latestResult.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
            if (!fiducials.isEmpty()) {
                Pose3D pose = fiducials.get(0).getCameraPoseTargetSpace();
                if (pose != null) {
                    double x = pose.getPosition().x;
                    double z = pose.getPosition().z;
                    return Math.hypot(x, z) * 39.3701;
                }
            }
        }
        return 0.0;
    }

    public double RANGE() {
        return getDistance();
    }

    public double getBearing() {
        if (latestResult != null && latestResult.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
            if (!fiducials.isEmpty()) {
                return -fiducials.get(0).getTargetXDegrees();
            }
            return -latestResult.getTx();
        }
        return -0.0;
    }

    public boolean isTagDetected() {
        return latestResult != null && latestResult.isValid() && !latestResult.getFiducialResults().isEmpty();
    }

    public void telemetry(Telemetry telemetry) {
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT INITIALIZED");
            return;
        }

        latestResult = limelight.getLatestResult();

        LLStatus status = limelight.getStatus();
        telemetry.addData("LL Connected", limelight.isConnected());
        telemetry.addData("LL Pipeline", "Index: %d | Type: %s", status.getPipelineIndex(), status.getPipelineType());
        telemetry.addData("Red Bearing / Dist", "%.2f deg | %.1f in", getAllianceBearing(true), getAllianceDistance(true));
        telemetry.addData("Blue Bearing / Dist", "%.2f deg | %.1f in", getAllianceBearing(false), getAllianceDistance(false));

        if (latestResult == null) {
            limelight.start();
            telemetry.addData("Limelight Status", "Result is NULL (Calling start()...)");
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
        telemetry.addData("LL Fiducial Count", fiducials.size());

        if (latestResult.isValid() || !fiducials.isEmpty()) {
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                telemetry.addLine(String.format("Tag %d -> X: %.1f deg",
                        fiducial.getFiducialId(), fiducial.getTargetXDegrees()));
            }
        }
    }
}