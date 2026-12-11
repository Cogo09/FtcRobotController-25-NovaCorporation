package org.firstinspires.ftc.teamcode.SUBS;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.List;

@Config
public class motashoota {
    public DcMotorEx turretMotor = null;
    public GoBildaPinpointDriver pinpoint = null;
    private IMU fallbackImu = null;

    // =========================================================================
    // 1. MOTOR, FORWARD & RESTRICTED-ZONE LIMITS (Edit in FTC Dashboard -> motashoota)
    // =========================================================================
    public static String TURRET_MOTOR_NAME = "turretMotor";
    public static int MOTOR_POWER_SIGN = -1;
    public static boolean REVERSE_TURRET_MOTOR = true;

    public static double MOTOR_TICKS_PER_REV = 384.5;
    public static double EXTERNAL_GEAR_RATIO = 3.4;

    // Physical turret angle at Auto INIT (straight forward = 45.0 deg)
    public static double TURRET_START_POS = 45.0;
    public static double TURRET_FORWARD_POS = 45.0;
    public static double TURRET_FULL_ROTATION = 360.0;

    // Safe travel boundaries (negative values allowed; auto-sorted if entered in either order).
    // Everything outside [-110.0, 195.0] is treated as the RESTRICTED ZONE.
    public static double MIN_TURRET_DEG = -110.0;
    public static double MAX_TURRET_DEG = 195.0;
    public static double HARD_CUTOFF_MARGIN_DEG = 15.0;

    // =========================================================================
    // 2. PIDF GAINS (Edit live in FTC Dashboard -> motashoota)
    // =========================================================================
    public static double MANUAL_TEST_POWER = 0.0;

    public static double kP = 0.03;
    public static double kI = 0.000;
    public static double kD = 0.0015;            // Brakes smoothly before reaching -110 or 195 limits
    public static double kS = 0.0001;
    public static double MAX_INTEGRAL_DEG = 10.0;
    public static double MAX_TURRET_POWER = 0.8;
    public static double DEADBAND_DEG = 1.0;

    // =========================================================================
    // 3. STANDALONE ODOMETRY & UNDER-HIVE 180-FLIP SETTINGS
    // =========================================================================
    public static String PINPOINT_DEVICE_NAME = "imu";
    public static boolean ENABLE_ODOM_TURNING = true;
    public static int ODOM_TURRET_SIGN = -1;
    public static boolean ENABLE_2D_STRAFE_COMP = true;
    public static double CAMERA_TIMEOUT_SEC = 0.08;
    public static double DEFAULT_HIVE_DIST_IN = 35.0;
    public static double HIVE_FACE_OFFSET_IN = 16.0;

    // Tracks whatever angle the encoder was zeroed at (45.0 in Auto, or Auto's ending angle in TeleOp)
    private double zeroedStartPosDeg = 45.0;

    private boolean isLocked = true;
    private boolean emergencyTripped = false;
    private boolean targetInRestrictedZone = false;
    private double targetPositionDeg = 45.0;
    private double integralSumDegSec = 0.0;
    private long lastUpdateTimeNs = 0;
    private double lastCommandedPower = 0.0;
    private double lastErrorDeg = 0.0;
    private double lastVelocityDegPerSec = 0.0;

    // Odometry state & anchor variables
    private double odomXIn = 0.0;
    private double odomYIn = 0.0;
    private double odomHeadingDeg = 0.0;
    private boolean externalOdomProvided = false;
    private boolean hasEverReceivedExternalOdom = false;
    private boolean externalOdomControllerActive = false;

    private boolean hasCameraAnchor = false;
    private boolean odomTrackingAllowed = false;
    private boolean unlockedBeforePreset = false;
    private long lastCameraLockTimeNs = 0;

    private double anchoredTurretDeg = 45.0;
    private double anchoredHeadingDeg = 0.0;
    private double anchoredAngleToTargetDeg = 0.0;
    private double anchoredHiveCenterX = 0.0;
    private double anchoredHiveCenterY = 0.0;
    private double initialApproachDirX = -1.0;
    private double lastKnownPhysDistIn = 35.0;
    private String trackingModeStatus = "IDLE / MANUAL PRESET";

    // Default init for Autonomous or fresh TeleOp (turret physically starts at TURRET_START_POS = 45.0)
    public void init(HardwareMap hwMap) {
        init(hwMap, TURRET_START_POS);
    }

    // Overload used by TeleOp to resume from Autonomous's ending turret angle via blackboard
    public void init(HardwareMap hwMap, double startingAngleDeg) {
        zeroedStartPosDeg = (Double.isNaN(startingAngleDeg) || Double.isInfinite(startingAngleDeg))
                ? TURRET_START_POS
                : startingAngleDeg;

        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);

        turretMotor.setDirection(REVERSE_TURRET_MOTOR
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // 1. Connect to goBILDA Pinpoint v2 (tries PINPOINT_DEVICE_NAME, then "pinpoint", then any Pinpoint)
        try {
            pinpoint = hwMap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
        } catch (Exception e1) {
            try {
                pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
            } catch (Exception e2) {
                List<GoBildaPinpointDriver> allPinpoints = hwMap.getAll(GoBildaPinpointDriver.class);
                pinpoint = allPinpoints.isEmpty() ? null : allPinpoints.get(0);
            }
        }

        // 2. Fallback to Control Hub IMU only if no Pinpoint is present
        if (pinpoint == null) {
            try {
                fallbackImu = hwMap.get(IMU.class, "imu");
                IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                ));
                fallbackImu.initialize(params);
            } catch (Exception ignored) {
                fallbackImu = null;
            }
        }

        targetPositionDeg = zeroedStartPosDeg;
        anchoredTurretDeg = zeroedStartPosDeg;
        integralSumDegSec = 0.0;
        isLocked = true;
        emergencyTripped = false;
        targetInRestrictedZone = false;
        hasCameraAnchor = false;
        odomTrackingAllowed = false;
        unlockedBeforePreset = false;
        externalOdomControllerActive = false;
        hasEverReceivedExternalOdom = false;
        lastUpdateTimeNs = System.nanoTime();
    }

    public double getTicksPerDegree() {
        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
    }

    private int degToMotorTicks(double posDeg) {
        return (int) Math.round((posDeg - zeroedStartPosDeg) * getTicksPerDegree());
    }

    private double normalizeDeg(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg <= -180.0) deg += 360.0;
        return deg;
    }

    private double normalizeByPeriod(double val, double period) {
        double half = period / 2.0;
        while (val > half) val -= period;
        while (val <= -half) val += period;
        return val;
    }

    /**
     * Routes the turret along the shortest legal path from its current position to rawTargetDeg
     * (or a coterminal +/- TURRET_FULL_ROTATION equivalent) inside [lowLimit, highLimit],
     * guaranteeing the turret NEVER passes through the restricted zone.
     * Supports negative limits (below 0) and auto-sorts MIN/MAX if entered in reverse order.
     */
    public double getShortestSafeTarget(double rawTargetDeg) {
        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);
        double fullRot = (TURRET_FULL_ROTATION > 1.0) ? TURRET_FULL_ROTATION : 360.0;
        double currentPos = getcurrentPosition();

        // 1. Find all coterminal equivalents (rawTargetDeg + k * fullRot) inside [lowLimit, highLimit]
        int kMin = (int) Math.ceil((lowLimit - rawTargetDeg) / fullRot - 1e-9);
        int kMax = (int) Math.floor((highLimit - rawTargetDeg) / fullRot + 1e-9);

        if (kMin <= kMax) {
            double bestCandidate = rawTargetDeg + (kMin * fullRot);
            double bestTravel = Math.abs(bestCandidate - currentPos);

            for (int k = kMin + 1; k <= kMax; k++) {
                double candidate = rawTargetDeg + (k * fullRot);
                double travel = Math.abs(candidate - currentPos);
                if (travel < bestTravel) {
                    bestTravel = travel;
                    bestCandidate = candidate;
                }
            }
            targetInRestrictedZone = false;
            return Range.clip(bestCandidate, lowLimit, highLimit);
        }

        // 2. Target itself lies INSIDE the restricted zone (no valid wrap exists).
        // Hold safely at whichever boundary edge is angularly closer to the target.
        targetInRestrictedZone = true;
        double distToLow = Math.abs(normalizeByPeriod(rawTargetDeg - lowLimit, fullRot));
        double distToHigh = Math.abs(normalizeByPeriod(rawTargetDeg - highLimit, fullRot));

        if (Math.abs(distToLow - distToHigh) < 1e-3) {
            return (Math.abs(currentPos - lowLimit) <= Math.abs(currentPos - highLimit))
                    ? lowLimit : highLimit;
        }
        return (distToLow < distToHigh) ? lowLimit : highLimit;
    }

    public double getSafeWrappedTargetDeg(double targetDeg) {
        return getShortestSafeTarget(targetDeg);
    }

    public double getcurrentPosition() {
        if (turretMotor == null) return zeroedStartPosDeg;
        double ticksPerDeg = getTicksPerDegree();
        if (Math.abs(ticksPerDeg) < 0.0001) return zeroedStartPosDeg;
        return zeroedStartPosDeg + (turretMotor.getCurrentPosition() / ticksPerDeg);
    }

    public double getCurrentVelocityDegPerSec() {
        if (turretMotor == null) return 0.0;
        double ticksPerDeg = getTicksPerDegree();
        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
        return turretMotor.getVelocity() / ticksPerDeg;
    }

    private void readOdometrySensors() {
        if (externalOdomProvided) {
            externalOdomProvided = false;
            return;
        }
        if (pinpoint != null) {
            pinpoint.update();
            Pose2D pos = pinpoint.getPosition();
            odomXIn = pos.getX(DistanceUnit.INCH);
            odomYIn = pos.getY(DistanceUnit.INCH);
            odomHeadingDeg = pos.getHeading(AngleUnit.DEGREES);
        } else if (fallbackImu != null) {
            odomHeadingDeg = fallbackImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        }
    }

    public void setExternalOdometryPose(double xInches, double yInches, double headingDegrees) {
        this.odomXIn = xInches;
        this.odomYIn = yInches;
        this.odomHeadingDeg = headingDegrees;
        this.externalOdomProvided = true;
        this.hasEverReceivedExternalOdom = true;
    }

    private void saveCameraAnchor(double lockedTurretTargetDeg, double physicalDistIn) {
        anchoredTurretDeg = lockedTurretTargetDeg;
        anchoredHeadingDeg = odomHeadingDeg;
        lastKnownPhysDistIn = (physicalDistIn > 10.0) ? physicalDistIn : DEFAULT_HIVE_DIST_IN;

        double turretRelToRobotDeg = (anchoredTurretDeg - TURRET_FORWARD_POS) * ODOM_TURRET_SIGN;
        double sightFieldAngleRad = Math.toRadians(odomHeadingDeg + turretRelToRobotDeg);

        double faceX = odomXIn + lastKnownPhysDistIn * Math.cos(sightFieldAngleRad);
        double faceY = odomYIn + lastKnownPhysDistIn * Math.sin(sightFieldAngleRad);

        double sideDirX = (Math.cos(sightFieldAngleRad) >= 0.0) ? -1.0 : 1.0;
        anchoredHiveCenterX = faceX - (sideDirX * HIVE_FACE_OFFSET_IN);
        anchoredHiveCenterY = faceY;
        initialApproachDirX = (odomXIn >= anchoredHiveCenterX) ? 1.0 : -1.0;

        anchoredAngleToTargetDeg = normalizeDeg(
                Math.toDegrees(Math.atan2(faceY - odomYIn, faceX - odomXIn)) - odomHeadingDeg
        );

        hasCameraAnchor = true;
        odomTrackingAllowed = true;
        lastCameraLockTimeNs = System.nanoTime();
    }

    public void shootlockFromOdom(double targetPos) {
        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
        targetPositionDeg = getShortestSafeTarget(targetPos);
        isLocked = true;
        externalOdomControllerActive = true;
        trackingModeStatus = String.format("ODOM / SCAN TRACKER (%.1f deg)", targetPositionDeg);
    }

    public void shootlock(double targetPos) {
        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
        targetPositionDeg = getShortestSafeTarget(targetPos);
        isLocked = true;
        externalOdomControllerActive = false;

        if (unlockedBeforePreset) {
            odomTrackingAllowed = false;
            unlockedBeforePreset = false;
            trackingModeStatus = String.format("MANUAL PRESET (%.1f deg)", targetPositionDeg);
        } else {
            readOdometrySensors();
            saveCameraAnchor(targetPositionDeg, lastKnownPhysDistIn);
            trackingModeStatus = "CAMERA LOCK (ANCHORED)";
        }
    }

    public void shootunlock() {
        isLocked = false;
        emergencyTripped = false;
        targetInRestrictedZone = false;
        odomTrackingAllowed = false;
        externalOdomControllerActive = false;
        unlockedBeforePreset = true;
        integralSumDegSec = 0.0;
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
        lastCommandedPower = 0.0;
    }

    public void resetOdometryAnchor() {
        hasCameraAnchor = false;
    }

    public void update() {
        if (turretMotor == null) return;

        readOdometrySensors();

        DcMotorSimple.Direction desiredDir = REVERSE_TURRET_MOTOR
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD;
        if (turretMotor.getDirection() != desiredDir) {
            turretMotor.setDirection(desiredDir);
        }

        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        int powerSign = (MOTOR_POWER_SIGN >= 0) ? 1 : -1;

        if (Math.abs(MANUAL_TEST_POWER) > 0.01) {
            lastCommandedPower = Range.clip(MANUAL_TEST_POWER, -MAX_TURRET_POWER, MAX_TURRET_POWER) * powerSign;
            turretMotor.setPower(lastCommandedPower);
            return;
        }

        if (!isLocked) {
            turretMotor.setPower(0.0);
            lastCommandedPower = 0.0;
            return;
        }

        long nowNs = System.nanoTime();

        // Standalone Odometry Turning (used if HARDWARECONFIG's shootlockFromOdom isn't already driving it)
        double timeSinceLastCameraSec = (nowNs - lastCameraLockTimeNs) / 1e9;
        if (!externalOdomControllerActive && ENABLE_ODOM_TURNING && odomTrackingAllowed
                && hasCameraAnchor && timeSinceLastCameraSec > CAMERA_TIMEOUT_SEC) {

            double angleDeltaDeg;
            if (ENABLE_2D_STRAFE_COMP && (pinpoint != null || hasEverReceivedExternalOdom)) {
                double dxFromCenter = odomXIn - anchoredHiveCenterX;
                boolean crossedUnder = (Math.abs(dxFromCenter) > 2.0
                        && Math.signum(dxFromCenter) != initialApproachDirX);
                double faceDir = crossedUnder ? -initialApproachDirX : initialApproachDirX;

                double targetFaceX = anchoredHiveCenterX + (faceDir * HIVE_FACE_OFFSET_IN);
                double targetFaceY = anchoredHiveCenterY;

                double currentAngleToTargetDeg = normalizeDeg(
                        Math.toDegrees(Math.atan2(targetFaceY - odomYIn, targetFaceX - odomXIn)) - odomHeadingDeg
                );
                angleDeltaDeg = normalizeDeg(currentAngleToTargetDeg - anchoredAngleToTargetDeg);
            } else {
                double headingChangeDeg = normalizeDeg(odomHeadingDeg - anchoredHeadingDeg);
                angleDeltaDeg = -headingChangeDeg;
            }

            double rawOdomTarget = anchoredTurretDeg + (angleDeltaDeg * ODOM_TURRET_SIGN);
            targetPositionDeg = getShortestSafeTarget(rawOdomTarget);
            trackingModeStatus = String.format("ODOM BLIND TURN (dAng: %.1f deg)", angleDeltaDeg);
        }

        // PIDF Position Control Loop
        double currentPosDeg = getcurrentPosition();
        double errorDeg = targetPositionDeg - currentPosDeg;
        lastErrorDeg = errorDeg;

        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
        lastUpdateTimeNs = nowNs;
        if (dtSec <= 0.0001 || dtSec > 0.5) {
            dtSec = 0.02;
        }

        double velocityDegPerSec = getCurrentVelocityDegPerSec();
        lastVelocityDegPerSec = velocityDegPerSec;

        double pidOutput = 0.0;
        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
            integralSumDegSec = 0.0;
            pidOutput = 0.0;
        } else {
            if (Math.abs(errorDeg) < 12.0 && kI > 0.0) {
                integralSumDegSec = Range.clip(
                        integralSumDegSec + (errorDeg * dtSec),
                        -MAX_INTEGRAL_DEG,
                        MAX_INTEGRAL_DEG
                );
            } else {
                integralSumDegSec = 0.0;
            }

            double pTerm = errorDeg * kP;
            double iTerm = integralSumDegSec * kI;
            double dTerm = -velocityDegPerSec * kD;
            double sTerm = Math.signum(errorDeg) * kS;

            pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
        }

        // Directional Safety Cutoff:
        // - Blocks commands pushing FURTHER outside [lowLimit, highLimit] past HARD_CUTOFF_MARGIN_DEG.
        // - Allows commands pulling BACK INSIDE so minor overshoot never freezes the turret.
        // - Hard-kills power if encoder travels 40 deg past the limit (e.g. inverted MOTOR_POWER_SIGN).
        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);

        boolean pastLowSoft = currentPosDeg < (lowLimit - HARD_CUTOFF_MARGIN_DEG);
        boolean pastHighSoft = currentPosDeg > (highLimit + HARD_CUTOFF_MARGIN_DEG);
        boolean pastHardKill = currentPosDeg < (lowLimit - HARD_CUTOFF_MARGIN_DEG - 25.0)
                || currentPosDeg > (highLimit + HARD_CUTOFF_MARGIN_DEG + 25.0);

        if (pastHardKill || (pastLowSoft && pidOutput < 0) || (pastHighSoft && pidOutput > 0)) {
            emergencyTripped = true;
            lastCommandedPower = 0.0;
            turretMotor.setPower(0.0);
            return;
        }
        emergencyTripped = false;

        lastCommandedPower = pidOutput * powerSign;
        turretMotor.setPower(lastCommandedPower);
    }

    public void telemetry(Telemetry telemetry) {
        if (turretMotor == null) {
            telemetry.addData("Turret Motor", "NOT INITIALIZED");
            return;
        }
        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);

        telemetry.addLine("=== TURRET MOTOR + ODOM TELEMETRY ===");
        if (emergencyTripped) {
            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
        }
        if (targetInRestrictedZone) {
            telemetry.addData("RESTRICTED ZONE", "Target blocked! Holding safe edge [%.1f, %.1f]",
                    lowLimit, highLimit);
        }
        telemetry.addData("Safe Window", "[%.1f deg, %.1f deg] (Zeroed: %.1f)",
                lowLimit, highLimit, zeroedStartPosDeg);
        telemetry.addData("Tracking Mode", trackingModeStatus);
        telemetry.addData("Odom Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
                odomXIn, odomYIn, odomHeadingDeg);
        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
                turretMotor.getCurrentPosition(),
                degToMotorTicks(targetPositionDeg));
        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
                lastCommandedPower, lastVelocityDegPerSec);
    }
}
////
//package org.firstinspires.ftc.teamcode.SUBS;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.IMU;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//
//import java.util.List;
//
//@Config
//public class motashoota {
//    public DcMotorEx turretMotor = null;
//    public GoBildaPinpointDriver pinpoint = null;
//    private IMU fallbackImu = null;
//
//    // =========================================================================
//    // 1. MOTOR, FORWARD & RESTRICTED-ZONE LIMITS (Edit in FTC Dashboard -> motashoota)
//    // =========================================================================
//    public static String TURRET_MOTOR_NAME = "turretMotor";
//    public static int MOTOR_POWER_SIGN = -1;
//    public static boolean REVERSE_TURRET_MOTOR = true;
//
//    public static double MOTOR_TICKS_PER_REV = 384.5;
//    public static double EXTERNAL_GEAR_RATIO = 3.4;
//
//    // Set TURRET_START_POS to the physical angle your turret sits at when you press INIT
//    public static double TURRET_START_POS = 45.0;
//    public static double TURRET_FORWARD_POS = 45.0;
//    public static double TURRET_FULL_ROTATION = 360.0;
//
//    // Safe travel boundaries (negative values allowed; auto-sorted if entered in either order).
//    // Everything outside [MIN_TURRET_DEG, MAX_TURRET_DEG] is treated as the RESTRICTED ZONE.
//    public static double MIN_TURRET_DEG = -110.0;
//    public static double MAX_TURRET_DEG = 195.0;
//    public static double HARD_CUTOFF_MARGIN_DEG = 15.0;
//
//    // =========================================================================
//    // 2. PIDF GAINS (Edit live in FTC Dashboard -> motashoota)
//    // =========================================================================
//    public static double MANUAL_TEST_POWER = 0.0;
//
//    public static double kP = 0.04;
//    public static double kI = 0.000;
//    public static double kD = 0.0005;
//    public static double kS = 0.000;
//    public static double MAX_INTEGRAL_DEG = 10.0;
//    public static double MAX_TURRET_POWER = 0.8;
//    public static double DEADBAND_DEG = 1.0;
//
//    // =========================================================================
//    // 3. STANDALONE ODOMETRY & UNDER-HIVE 180-FLIP SETTINGS
//    // =========================================================================
//    public static String PINPOINT_DEVICE_NAME = "imu";
//    public static boolean ENABLE_ODOM_TURNING = true;
//    public static int ODOM_TURRET_SIGN = -1;
//    public static boolean ENABLE_2D_STRAFE_COMP = true;
//    public static double CAMERA_TIMEOUT_SEC = 0.08;
//    public static double DEFAULT_HIVE_DIST_IN = 35.0;
//    public static double HIVE_FACE_OFFSET_IN = 21.5;
//
//    private boolean isLocked = true;
//    private boolean emergencyTripped = false;
//    private boolean targetInRestrictedZone = false;
//    private double targetPositionDeg = 45.0;
//    private double integralSumDegSec = 0.0;
//    private long lastUpdateTimeNs = 0;
//    private double lastCommandedPower = 0.0;
//    private double lastErrorDeg = 0.0;
//    private double lastVelocityDegPerSec = 0.0;
//
//    // Odometry state & anchor variables
//    private double odomXIn = 0.0;
//    private double odomYIn = 0.0;
//    private double odomHeadingDeg = 0.0;
//    private boolean externalOdomProvided = false;
//    private boolean hasEverReceivedExternalOdom = false;
//    private boolean externalOdomControllerActive = false;
//
//    private boolean hasCameraAnchor = false;
//    private boolean odomTrackingAllowed = false;
//    private boolean unlockedBeforePreset = false;
//    private long lastCameraLockTimeNs = 0;
//
//    private double anchoredTurretDeg = 45.0;
//    private double anchoredHeadingDeg = 0.0;
//    private double anchoredAngleToTargetDeg = 0.0;
//    private double anchoredHiveCenterX = 0.0;
//    private double anchoredHiveCenterY = 0.0;
//    private double initialApproachDirX = -1.0;
//    private double lastKnownPhysDistIn = 35.0;
//    private String trackingModeStatus = "IDLE / MANUAL PRESET";
//
//    public void init(HardwareMap hwMap) {
//        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
//
//        turretMotor.setDirection(REVERSE_TURRET_MOTOR
//                ? DcMotorSimple.Direction.REVERSE
//                : DcMotorSimple.Direction.FORWARD);
//
//        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//
//        // 1. Connect to goBILDA Pinpoint v2 (tries PINPOINT_DEVICE_NAME, then "pinpoint", then any Pinpoint)
//        try {
//            pinpoint = hwMap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
//        } catch (Exception e1) {
//            try {
//                pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
//            } catch (Exception e2) {
//                List<GoBildaPinpointDriver> allPinpoints = hwMap.getAll(GoBildaPinpointDriver.class);
//                pinpoint = allPinpoints.isEmpty() ? null : allPinpoints.get(0);
//            }
//        }
//
//        // 2. Fallback to Control Hub IMU only if no Pinpoint is present
//        if (pinpoint == null) {
//            try {
//                fallbackImu = hwMap.get(IMU.class, "imu");
//                IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
//                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
//                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
//                ));
//                fallbackImu.initialize(params);
//            } catch (Exception ignored) {
//                fallbackImu = null;
//            }
//        }
//
//        targetPositionDeg = TURRET_START_POS;
//        anchoredTurretDeg = TURRET_FORWARD_POS;
//        integralSumDegSec = 0.0;
//        isLocked = true;
//        emergencyTripped = false;
//        targetInRestrictedZone = false;
//        hasCameraAnchor = false;
//        odomTrackingAllowed = false;
//        unlockedBeforePreset = false;
//        externalOdomControllerActive = false;
//        hasEverReceivedExternalOdom = false;
//        lastUpdateTimeNs = System.nanoTime();
//    }
//
//    public double getTicksPerDegree() {
//        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
//    }
//
//    private int degToMotorTicks(double posDeg) {
//        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
//    }
//
//    private double normalizeDeg(double deg) {
//        while (deg > 180.0) deg -= 360.0;
//        while (deg <= -180.0) deg += 360.0;
//        return deg;
//    }
//
//    private double normalizeByPeriod(double val, double period) {
//        double half = period / 2.0;
//        while (val > half) val -= period;
//        while (val <= -half) val += period;
//        return val;
//    }
//
//    /**
//     * Routes the turret along the shortest legal path from its current position to rawTargetDeg
//     * (or a coterminal +/- TURRET_FULL_ROTATION equivalent) inside [lowLimit, highLimit],
//     * guaranteeing the turret NEVER passes through the restricted zone.
//     * Supports negative limits (below 0) and auto-sorts MIN/MAX if entered in reverse order.
//     */
//    public double getShortestSafeTarget(double rawTargetDeg) {
//        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
//        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);
//        double fullRot = (TURRET_FULL_ROTATION > 1.0) ? TURRET_FULL_ROTATION : 360.0;
//        double currentPos = getcurrentPosition();
//
//        // 1. Find all coterminal equivalents (rawTargetDeg + k * fullRot) inside [lowLimit, highLimit]
//        int kMin = (int) Math.ceil((lowLimit - rawTargetDeg) / fullRot - 1e-9);
//        int kMax = (int) Math.floor((highLimit - rawTargetDeg) / fullRot + 1e-9);
//
//        if (kMin <= kMax) {
//            // Pick the reachable equivalent with minimum travel distance from currentPos
//            double bestCandidate = rawTargetDeg + (kMin * fullRot);
//            double bestTravel = Math.abs(bestCandidate - currentPos);
//
//            for (int k = kMin + 1; k <= kMax; k++) {
//                double candidate = rawTargetDeg + (k * fullRot);
//                double travel = Math.abs(candidate - currentPos);
//                if (travel < bestTravel) {
//                    bestTravel = travel;
//                    bestCandidate = candidate;
//                }
//            }
//            targetInRestrictedZone = false;
//            return Range.clip(bestCandidate, lowLimit, highLimit);
//        }
//
//        // 2. Target itself lies INSIDE the restricted zone (no valid wrap exists).
//        // Hold safely at whichever boundary edge is angularly closer to the target.
//        targetInRestrictedZone = true;
//        double distToLow = Math.abs(normalizeByPeriod(rawTargetDeg - lowLimit, fullRot));
//        double distToHigh = Math.abs(normalizeByPeriod(rawTargetDeg - highLimit, fullRot));
//
//        if (Math.abs(distToLow - distToHigh) < 1e-3) {
//            return (Math.abs(currentPos - lowLimit) <= Math.abs(currentPos - highLimit))
//                    ? lowLimit : highLimit;
//        }
//        return (distToLow < distToHigh) ? lowLimit : highLimit;
//    }
//
//    // Delegates to the shortest-path restricted-zone router so existing calls work seamlessly
//    public double getSafeWrappedTargetDeg(double targetDeg) {
//        return getShortestSafeTarget(targetDeg);
//    }
//
//    public double getcurrentPosition() {
//        if (turretMotor == null) return TURRET_START_POS;
//        double ticksPerDeg = getTicksPerDegree();
//        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
//        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
//    }
//
//    public double getCurrentVelocityDegPerSec() {
//        if (turretMotor == null) return 0.0;
//        double ticksPerDeg = getTicksPerDegree();
//        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
//        return turretMotor.getVelocity() / ticksPerDeg;
//    }
//
//    private void readOdometrySensors() {
//        if (externalOdomProvided) {
//            externalOdomProvided = false;
//            return;
//        }
//        if (pinpoint != null) {
//            pinpoint.update();
//            Pose2D pos = pinpoint.getPosition();
//            odomXIn = pos.getX(DistanceUnit.INCH);
//            odomYIn = pos.getY(DistanceUnit.INCH);
//            odomHeadingDeg = pos.getHeading(AngleUnit.DEGREES);
//        } else if (fallbackImu != null) {
//            odomHeadingDeg = fallbackImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
//        }
//    }
//
//    /**
//     * Called by HARDWARECONFIG every loop so Pinpoint I2C is only read once per cycle.
//     */
//    public void setExternalOdometryPose(double xInches, double yInches, double headingDegrees) {
//        this.odomXIn = xInches;
//        this.odomYIn = yInches;
//        this.odomHeadingDeg = headingDegrees;
//        this.externalOdomProvided = true;
//        this.hasEverReceivedExternalOdom = true;
//    }
//
//    private void saveCameraAnchor(double lockedTurretTargetDeg, double physicalDistIn) {
//        anchoredTurretDeg = lockedTurretTargetDeg;
//        anchoredHeadingDeg = odomHeadingDeg;
//        lastKnownPhysDistIn = (physicalDistIn > 10.0) ? physicalDistIn : DEFAULT_HIVE_DIST_IN;
//
//        double turretRelToRobotDeg = (anchoredTurretDeg - TURRET_FORWARD_POS) * ODOM_TURRET_SIGN;
//        double sightFieldAngleRad = Math.toRadians(odomHeadingDeg + turretRelToRobotDeg);
//
//        double faceX = odomXIn + lastKnownPhysDistIn * Math.cos(sightFieldAngleRad);
//        double faceY = odomYIn + lastKnownPhysDistIn * Math.sin(sightFieldAngleRad);
//
//        double sideDirX = (Math.cos(sightFieldAngleRad) >= 0.0) ? -1.0 : 1.0;
//        anchoredHiveCenterX = faceX - (sideDirX * HIVE_FACE_OFFSET_IN);
//        anchoredHiveCenterY = faceY;
//        initialApproachDirX = (odomXIn >= anchoredHiveCenterX) ? 1.0 : -1.0;
//
//        anchoredAngleToTargetDeg = normalizeDeg(
//                Math.toDegrees(Math.atan2(faceY - odomYIn, faceX - odomXIn)) - odomHeadingDeg
//        );
//
//        hasCameraAnchor = true;
//        odomTrackingAllowed = true;
//        lastCameraLockTimeNs = System.nanoTime();
//    }
//
//    /**
//     * Commands a turret target directly from HARDWARECONFIG's odometry tracker
//     * without resetting the camera anchor timestamp.
//     */
//    public void shootlockFromOdom(double targetPos) {
//        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
//        targetPositionDeg = getShortestSafeTarget(targetPos);
//        isLocked = true;
//        externalOdomControllerActive = true;
//        trackingModeStatus = String.format("ODOM 180 TRACKER (%.1f deg)", targetPositionDeg);
//    }
//
//    /**
//     * Commands the turret to hold a target angle (camera lock or manual D-Pad preset).
//     */
//    public void shootlock(double targetPos) {
//        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
//        targetPositionDeg = getShortestSafeTarget(targetPos);
//        isLocked = true;
//        externalOdomControllerActive = false;
//
//        if (unlockedBeforePreset) {
//            odomTrackingAllowed = false;
//            unlockedBeforePreset = false;
//            trackingModeStatus = String.format("MANUAL PRESET (%.1f deg)", targetPositionDeg);
//        } else {
//            readOdometrySensors();
//            saveCameraAnchor(targetPositionDeg, lastKnownPhysDistIn);
//            trackingModeStatus = "CAMERA LOCK (ANCHORED)";
//        }
//    }
//
//    public void shootunlock() {
//        isLocked = false;
//        emergencyTripped = false;
//        targetInRestrictedZone = false;
//        odomTrackingAllowed = false;
//        externalOdomControllerActive = false;
//        unlockedBeforePreset = true;
//        integralSumDegSec = 0.0;
//        if (turretMotor != null) {
//            turretMotor.setPower(0.0);
//        }
//        lastCommandedPower = 0.0;
//    }
//
//    public void resetOdometryAnchor() {
//        hasCameraAnchor = false;
//    }
//
//    public void update() {
//        if (turretMotor == null) return;
//
//        readOdometrySensors();
//
//        DcMotorSimple.Direction desiredDir = REVERSE_TURRET_MOTOR
//                ? DcMotorSimple.Direction.REVERSE
//                : DcMotorSimple.Direction.FORWARD;
//        if (turretMotor.getDirection() != desiredDir) {
//            turretMotor.setDirection(desiredDir);
//        }
//
//        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
//            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        }
//
//        int powerSign = (MOTOR_POWER_SIGN >= 0) ? 1 : -1;
//
//        if (Math.abs(MANUAL_TEST_POWER) > 0.01) {
//            lastCommandedPower = Range.clip(MANUAL_TEST_POWER, -MAX_TURRET_POWER, MAX_TURRET_POWER) * powerSign;
//            turretMotor.setPower(lastCommandedPower);
//            return;
//        }
//
//        if (!isLocked) {
//            turretMotor.setPower(0.0);
//            lastCommandedPower = 0.0;
//            return;
//        }
//
//        long nowNs = System.nanoTime();
//
//        // Standalone Odometry Turning (used if HARDWARECONFIG's shootlockFromOdom isn't already driving it)
//        double timeSinceLastCameraSec = (nowNs - lastCameraLockTimeNs) / 1e9;
//        if (!externalOdomControllerActive && ENABLE_ODOM_TURNING && odomTrackingAllowed
//                && hasCameraAnchor && timeSinceLastCameraSec > CAMERA_TIMEOUT_SEC) {
//
//            double angleDeltaDeg;
//            if (ENABLE_2D_STRAFE_COMP && (pinpoint != null || hasEverReceivedExternalOdom)) {
//                double dxFromCenter = odomXIn - anchoredHiveCenterX;
//                boolean crossedUnder = (Math.abs(dxFromCenter) > 2.0
//                        && Math.signum(dxFromCenter) != initialApproachDirX);
//                double faceDir = crossedUnder ? -initialApproachDirX : initialApproachDirX;
//
//                double targetFaceX = anchoredHiveCenterX + (faceDir * HIVE_FACE_OFFSET_IN);
//                double targetFaceY = anchoredHiveCenterY;
//
//                double currentAngleToTargetDeg = normalizeDeg(
//                        Math.toDegrees(Math.atan2(targetFaceY - odomYIn, targetFaceX - odomXIn)) - odomHeadingDeg
//                );
//                angleDeltaDeg = normalizeDeg(currentAngleToTargetDeg - anchoredAngleToTargetDeg);
//            } else {
//                double headingChangeDeg = normalizeDeg(odomHeadingDeg - anchoredHeadingDeg);
//                angleDeltaDeg = -headingChangeDeg;
//            }
//
//            double rawOdomTarget = anchoredTurretDeg + (angleDeltaDeg * ODOM_TURRET_SIGN);
//            targetPositionDeg = getShortestSafeTarget(rawOdomTarget);
//            trackingModeStatus = String.format("ODOM BLIND TURN (dAng: %.1f deg)", angleDeltaDeg);
//        }
//
//        // PIDF Position Control Loop
//        double currentPosDeg = getcurrentPosition();
//        double errorDeg = targetPositionDeg - currentPosDeg;
//        lastErrorDeg = errorDeg;
//
//        // Emergency cutoff using auto-sorted limits so negative bounds never trip falsely
//        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
//        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);
//
//        if (currentPosDeg < (lowLimit - HARD_CUTOFF_MARGIN_DEG)
//                || currentPosDeg > (highLimit + HARD_CUTOFF_MARGIN_DEG)) {
//            emergencyTripped = true;
//            lastCommandedPower = 0.0;
//            turretMotor.setPower(0.0);
//            return;
//        }
//        emergencyTripped = false;
//
//        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
//        lastUpdateTimeNs = nowNs;
//        if (dtSec <= 0.0001 || dtSec > 0.5) {
//            dtSec = 0.02;
//        }
//
//        double velocityDegPerSec = getCurrentVelocityDegPerSec();
//        lastVelocityDegPerSec = velocityDegPerSec;
//
//        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
//            integralSumDegSec = 0.0;
//            lastCommandedPower = 0.0;
//        } else {
//            if (Math.abs(errorDeg) < 12.0 && kI > 0.0) {
//                integralSumDegSec = Range.clip(
//                        integralSumDegSec + (errorDeg * dtSec),
//                        -MAX_INTEGRAL_DEG,
//                        MAX_INTEGRAL_DEG
//                );
//            } else {
//                integralSumDegSec = 0.0;
//            }
//
//            double pTerm = errorDeg * kP;
//            double iTerm = integralSumDegSec * kI;
//            double dTerm = -velocityDegPerSec * kD;
//            double sTerm = Math.signum(errorDeg) * kS;
//
//            double pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
//            lastCommandedPower = pidOutput * powerSign;
//        }
//
//        turretMotor.setPower(lastCommandedPower);
//    }
//
//    public void telemetry(Telemetry telemetry) {
//        if (turretMotor == null) {
//            telemetry.addData("Turret Motor", "NOT INITIALIZED");
//            return;
//        }
//        double lowLimit = Math.min(MIN_TURRET_DEG, MAX_TURRET_DEG);
//        double highLimit = Math.max(MIN_TURRET_DEG, MAX_TURRET_DEG);
//
//        telemetry.addLine("=== TURRET MOTOR + ODOM TELEMETRY ===");
//        if (emergencyTripped) {
//            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
//        }
//        if (targetInRestrictedZone) {
//            telemetry.addData("RESTRICTED ZONE", "Target blocked! Holding safe edge [%.1f, %.1f]",
//                    lowLimit, highLimit);
//        }
//        telemetry.addData("Safe Window", "[%.1f deg, %.1f deg] (Fwd: %.1f)",
//                lowLimit, highLimit, TURRET_FORWARD_POS);
//        telemetry.addData("Tracking Mode", trackingModeStatus);
//        telemetry.addData("Odom Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
//                odomXIn, odomYIn, odomHeadingDeg);
//        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
//                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
//        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
//                turretMotor.getCurrentPosition(),
//                degToMotorTicks(targetPositionDeg));
//        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
//                lastCommandedPower, lastVelocityDegPerSec);
//    }
//}
////package org.firstinspires.ftc.teamcode.SUBS;
////
////import com.acmerobotics.dashboard.config.Config;
////import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
////import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
////import com.qualcomm.robotcore.hardware.DcMotor;
////import com.qualcomm.robotcore.hardware.DcMotorEx;
////import com.qualcomm.robotcore.hardware.DcMotorSimple;
////import com.qualcomm.robotcore.hardware.HardwareMap;
////import com.qualcomm.robotcore.hardware.IMU;
////import com.qualcomm.robotcore.util.Range;
////
////import org.firstinspires.ftc.robotcore.external.Telemetry;
////import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
////import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
////import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
////
////import java.util.List;
////
////@Config
////public class motashoota {
////    public DcMotorEx turretMotor = null;
////    public GoBildaPinpointDriver pinpoint = null;
////    private IMU fallbackImu = null;
////
////    // =========================================================================
////    // 1. MOTOR, FORWARD & RESTRICTED-ZONE LIMITS (Edit in FTC Dashboard -> motashoota)
////    // =========================================================================
////    public static String TURRET_MOTOR_NAME = "turretMotor";
////    public static int MOTOR_POWER_SIGN = -1;
////    public static boolean REVERSE_TURRET_MOTOR = false;
////
////    public static double MOTOR_TICKS_PER_REV = 384.5;
////    public static double EXTERNAL_GEAR_RATIO = 3.4;
////
////    // Set TURRET_START_POS to the physical angle your turret sits at when you press INIT
////    // (Use 45.0 if you point straight forward on INIT)
////    public static double TURRET_START_POS = 45.0;
////    public static double TURRET_FORWARD_POS = 45.0;
////    public static double TURRET_FULL_ROTATION = 360.0;
////
////    // Safe travel boundaries (negative values allowed; auto-sorted if entered in either order).
////    // Everything outside [MIN_TURRET_DEG, MAX_TURRET_DEG] is treated as the RESTRICTED ZONE.
////    // Example centered on Forward = 45: -115.0 to 205.0 (320 deg safe arc, 40 deg restricted zone).
////    public static double MIN_TURRET_DEG = -115.0;
////    public static double MAX_TURRET_DEG = 205.0;
////    public static double HARD_CUTOFF_MARGIN_DEG = 15.0;
//////    // =========================================================================
//////    // 1. MOTOR & ENCODER POLARITY SETTINGS (Tune in FTC Dashboard)
//////    // =========================================================================
//////    public static String TURRET_MOTOR_NAME = "turretMotor";
//////    public static int MOTOR_POWER_SIGN = -1;
//////    public static boolean REVERSE_TURRET_MOTOR = true;
//////
//////    public static double MOTOR_TICKS_PER_REV = 384.5;
//////    public static double EXTERNAL_GEAR_RATIO = 3.4;
//////    public static double TURRET_START_POS = 45;
//////    public static double TURRET_FORWARD_POS = 45;
//////
//////    public static double MIN_TURRET_DEG = 0.0;
//////    public static double MAX_TURRET_DEG = 380;
//////    public static double HARD_CUTOFF_MARGIN_DEG = 15.0;
////
////    // =========================================================================
////    // 2. PIDF GAINS (Tuned for fast 180-degree under-Hive turns without overshoot)
////    // =========================================================================
////    public static double MANUAL_TEST_POWER = 0.0;
////
////    public static double kP = 0.03;
////    public static double kI = 0.000;
////    public static double kD = 0.0001;            // Dampens fast 180-deg swings so turret brakes smoothly
////    public static double kS = 0.0001;
////    public static double MAX_INTEGRAL_DEG = 10.0;
////    public static double MAX_TURRET_POWER = 0.8;// Raised from 0.35 to 0.60 so 180-deg flip completes quickly
////    public static double DEADBAND_DEG = 1.0;
////
////    // =========================================================================
////    // 3. STANDALONE ODOMETRY & UNDER-HIVE 180-FLIP SETTINGS
////    // =========================================================================
////    public static String PINPOINT_DEVICE_NAME = "imu";
////    public static boolean ENABLE_ODOM_TURNING = true;
////    public static int ODOM_TURRET_SIGN = -1;
////    public static boolean ENABLE_2D_STRAFE_COMP = true;
////    public static double CAMERA_TIMEOUT_SEC = 0.08;
////    public static double DEFAULT_HIVE_DIST_IN = 35.0;
////    public static double HIVE_FACE_OFFSET_IN = 21.5;
////
////    private boolean isLocked = true;
////    private boolean emergencyTripped = false;
////    private boolean targetInRestrictedZone = false;
////    private double targetPositionDeg = 80.0;
////    private double integralSumDegSec = 0.0;
////    private long lastUpdateTimeNs = 0;
////    private double lastCommandedPower = 0.0;
////    private double lastErrorDeg = 0.0;
////    private double lastVelocityDegPerSec = 0.0;
////
////    // Odometry state & anchor variables
////    private double odomXIn = 0.0;
////    private double odomYIn = 0.0;
////    private double odomHeadingDeg = 0.0;
////    private boolean externalOdomProvided = false;
////    private boolean externalOdomControllerActive = false;
////
////    private boolean hasCameraAnchor = false;
////    private boolean odomTrackingAllowed = false;
////    private boolean unlockedBeforePreset = false;
////    private long lastCameraLockTimeNs = 0;
////
////    private double anchoredTurretDeg = 150.0;
////    private double anchoredHeadingDeg = 0.0;
////    private double anchoredAngleToTargetDeg = 0.0;
////    private double anchoredHiveCenterX = 0.0;
////    private double anchoredHiveCenterY = 0.0;
////    private double initialApproachDirX = -1.0;
////    private double lastKnownPhysDistIn = 35.0;
////    private String trackingModeStatus = "IDLE / MANUAL PRESET";
////
////    public void init(HardwareMap hwMap) {
////        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
////
////        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
////
////        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////
////        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
////        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////
////        // 1. Connect to goBILDA Pinpoint v2 (tries PINPOINT_DEVICE_NAME, then "pinpoint", then any Pinpoint)
////        try {
////            pinpoint = hwMap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
////        } catch (Exception e1) {
////            try {
////                pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
////            } catch (Exception e2) {
////                List<GoBildaPinpointDriver> allPinpoints = hwMap.getAll(GoBildaPinpointDriver.class);
////                pinpoint = allPinpoints.isEmpty() ? null : allPinpoints.get(0);
////            }
////        }
////
////        // 2. Fallback to Control Hub IMU only if no Pinpoint is present
////        if (pinpoint == null) {
////            try {
////                fallbackImu = hwMap.get(IMU.class, "imu");
////                IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
////                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
////                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
////                ));
////                fallbackImu.initialize(params);
////            } catch (Exception ignored) {
////                fallbackImu = null;
////            }
////        }
////
////        targetPositionDeg = TURRET_START_POS;
////        anchoredTurretDeg = TURRET_FORWARD_POS;
////        integralSumDegSec = 0.0;
////        isLocked = true;
////        emergencyTripped = false;
////        hasCameraAnchor = false;
////        odomTrackingAllowed = false;
////        unlockedBeforePreset = false;
////        externalOdomControllerActive = false;
////        lastUpdateTimeNs = System.nanoTime();
////    }
////
////    public double getTicksPerDegree() {
////        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
////    }
////
////    private int degToMotorTicks(double posDeg) {
////        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
////    }
////
////    private double normalizeDeg(double deg) {
////        while (deg > 180.0) deg -= 360.0;
////        while (deg <= -180.0) deg += 360.0;
////        return deg;
////    }
////
////    public double getSafeWrappedTargetDeg(double targetDeg) {
////        while (targetDeg > MAX_TURRET_DEG && (targetDeg - 360.0) >= MIN_TURRET_DEG) {
////            targetDeg -= 360.0;
////        }
////        while (targetDeg < MIN_TURRET_DEG && (targetDeg + 360.0) <= MAX_TURRET_DEG) {
////            targetDeg += 360.0;
////        }
////        return Range.clip(targetDeg, MIN_TURRET_DEG, MAX_TURRET_DEG);
////    }
////
////    public double getcurrentPosition() {
////        if (turretMotor == null) return TURRET_START_POS;
////        double ticksPerDeg = getTicksPerDegree();
////        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
////        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
////    }
////
////    public double getCurrentVelocityDegPerSec() {
////        if (turretMotor == null) return 0.0;
////        double ticksPerDeg = getTicksPerDegree();
////        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
////        return turretMotor.getVelocity() / ticksPerDeg;
////    }
////
////    private void readOdometrySensors() {
////        if (externalOdomProvided) {
////            externalOdomProvided = false;
////            return;
////        }
////        if (pinpoint != null) {
////            pinpoint.update();
////            Pose2D pos = pinpoint.getPosition();
////            odomXIn = pos.getX(DistanceUnit.INCH);
////            odomYIn = pos.getY(DistanceUnit.INCH);
////            odomHeadingDeg = pos.getHeading(AngleUnit.DEGREES);
////        } else if (fallbackImu != null) {
////            odomHeadingDeg = fallbackImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
////        }
////    }
////
////    /**
////     * Called by HARDWARECONFIG every loop so Pinpoint I2C is only read once per cycle.
////     */
////    public void setExternalOdometryPose(double xInches, double yInches, double headingDegrees) {
////        this.odomXIn = xInches;
////        this.odomYIn = yInches;
////        this.odomHeadingDeg = headingDegrees;
////        this.externalOdomProvided = true;
////    }
////
////    private void saveCameraAnchor(double lockedTurretTargetDeg, double physicalDistIn) {
////        anchoredTurretDeg = lockedTurretTargetDeg;
////        anchoredHeadingDeg = odomHeadingDeg;
////        lastKnownPhysDistIn = (physicalDistIn > 10.0) ? physicalDistIn : DEFAULT_HIVE_DIST_IN;
////
////        double turretRelToRobotDeg = (anchoredTurretDeg - TURRET_FORWARD_POS) * ODOM_TURRET_SIGN;
////        double sightFieldAngleRad = Math.toRadians(odomHeadingDeg + turretRelToRobotDeg);
////
////        double faceX = odomXIn + lastKnownPhysDistIn * Math.cos(sightFieldAngleRad);
////        double faceY = odomYIn + lastKnownPhysDistIn * Math.sin(sightFieldAngleRad);
////
////        double sideDirX = (Math.cos(sightFieldAngleRad) >= 0.0) ? -1.0 : 1.0;
////        anchoredHiveCenterX = faceX - (sideDirX * HIVE_FACE_OFFSET_IN);
////        anchoredHiveCenterY = faceY;
////        initialApproachDirX = (odomXIn >= anchoredHiveCenterX) ? 1.0 : -1.0;
////
////        anchoredAngleToTargetDeg = normalizeDeg(
////                Math.toDegrees(Math.atan2(faceY - odomYIn, faceX - odomXIn)) - odomHeadingDeg
////        );
////
////        hasCameraAnchor = true;
////        odomTrackingAllowed = true;
////        lastCameraLockTimeNs = System.nanoTime();
////    }
////
////    /**
////     * Commands a turret target directly from HARDWARECONFIG's odometry tracker
////     * without resetting the camera anchor timestamp.
////     */
////    public void shootlockFromOdom(double targetPos) {
////        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
////        targetPositionDeg = getSafeWrappedTargetDeg(targetPos);
////        isLocked = true;
////        externalOdomControllerActive = true;
////        trackingModeStatus = String.format("ODOM 180 TRACKER (%.1f deg)", targetPositionDeg);
////    }
////
////    /**
////     * Commands the turret to hold a target angle (camera lock or manual D-Pad preset).
////     */
////    public void shootlock(double targetPos) {
////        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
////        targetPositionDeg = getSafeWrappedTargetDeg(targetPos);
////        isLocked = true;
////        externalOdomControllerActive = false;
////
////        if (unlockedBeforePreset) {
////            odomTrackingAllowed = false;
////            unlockedBeforePreset = false;
////            trackingModeStatus = String.format("MANUAL PRESET (%.1f deg)", targetPositionDeg);
////        } else {
////            readOdometrySensors();
////            saveCameraAnchor(targetPositionDeg, lastKnownPhysDistIn);
////            trackingModeStatus = "CAMERA LOCK (ANCHORED)";
////        }
////    }
////
////    public void shootunlock() {
////        isLocked = false;
////        emergencyTripped = false;
////        odomTrackingAllowed = false;
////        externalOdomControllerActive = false;
////        unlockedBeforePreset = true;
////        integralSumDegSec = 0.0;
////        if (turretMotor != null) {
////            turretMotor.setPower(0.0);
////        }
////        lastCommandedPower = 0.0;
////    }
////
////    public void resetOdometryAnchor() {
////        hasCameraAnchor = false;
////    }
////
////    public void update() {
////        if (turretMotor == null) return;
////
////        readOdometrySensors();
////
////        DcMotorSimple.Direction desiredDir = REVERSE_TURRET_MOTOR
////                ? DcMotorSimple.Direction.REVERSE
////                : DcMotorSimple.Direction.FORWARD;
////        if (turretMotor.getDirection() != desiredDir) {
////            turretMotor.setDirection(desiredDir);
////        }
////
////        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
////            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////        }
////
////        int powerSign = (MOTOR_POWER_SIGN >= 0) ? 1 : -1;
////
////        if (Math.abs(MANUAL_TEST_POWER) > 0.01) {
////            lastCommandedPower = Range.clip(MANUAL_TEST_POWER, -MAX_TURRET_POWER, MAX_TURRET_POWER) * powerSign;
////            turretMotor.setPower(lastCommandedPower);
////            return;
////        }
////
////        if (!isLocked) {
////            turretMotor.setPower(0.0);
////            lastCommandedPower = 0.0;
////            return;
////        }
////
////        long nowNs = System.nanoTime();
////
////        // Standalone Odometry Turning (used if HARDWARECONFIG's shootlockFromOdom isn't already driving it)
////        double timeSinceLastCameraSec = (nowNs - lastCameraLockTimeNs) / 1e9;
////        if (!externalOdomControllerActive && ENABLE_ODOM_TURNING && odomTrackingAllowed
////                && hasCameraAnchor && timeSinceLastCameraSec > CAMERA_TIMEOUT_SEC) {
////
////            double angleDeltaDeg;
////            if (ENABLE_2D_STRAFE_COMP && (pinpoint != null || externalOdomProvided)) {
////                double dxFromCenter = odomXIn - anchoredHiveCenterX;
////                boolean crossedUnder = (Math.abs(dxFromCenter) > 2.0
////                        && Math.signum(dxFromCenter) != initialApproachDirX);
////                double faceDir = crossedUnder ? -initialApproachDirX : initialApproachDirX;
////
////                double targetFaceX = anchoredHiveCenterX + (faceDir * HIVE_FACE_OFFSET_IN);
////                double targetFaceY = anchoredHiveCenterY;
////
////                double currentAngleToTargetDeg = normalizeDeg(
////                        Math.toDegrees(Math.atan2(targetFaceY - odomYIn, targetFaceX - odomXIn)) - odomHeadingDeg
////                );
////                angleDeltaDeg = normalizeDeg(currentAngleToTargetDeg - anchoredAngleToTargetDeg);
////            } else {
////                double headingChangeDeg = normalizeDeg(odomHeadingDeg - anchoredHeadingDeg);
////                angleDeltaDeg = -headingChangeDeg;
////            }
////
////            double rawOdomTarget = anchoredTurretDeg + (angleDeltaDeg * ODOM_TURRET_SIGN);
////            targetPositionDeg = getSafeWrappedTargetDeg(rawOdomTarget);
////            trackingModeStatus = String.format("ODOM BLIND TURN (dAng: %.1f deg)", angleDeltaDeg);
////        }
////
////        // PIDF Position Control Loop
////        double currentPosDeg = getcurrentPosition();
////        double errorDeg = targetPositionDeg - currentPosDeg;
////        lastErrorDeg = errorDeg;
////
////        if (currentPosDeg < (MIN_TURRET_DEG - HARD_CUTOFF_MARGIN_DEG)
////                || currentPosDeg > (MAX_TURRET_DEG + HARD_CUTOFF_MARGIN_DEG)) {
////            emergencyTripped = true;
////            lastCommandedPower = 0.0;
////            turretMotor.setPower(0.0);
////            return;
////        }
////        emergencyTripped = false;
////
////        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
////        lastUpdateTimeNs = nowNs;
////        if (dtSec <= 0.0001 || dtSec > 0.5) {
////            dtSec = 0.02;
////        }
////
////        double velocityDegPerSec = getCurrentVelocityDegPerSec();
////        lastVelocityDegPerSec = velocityDegPerSec;
////
////        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
////            integralSumDegSec = 0.0;
////            lastCommandedPower = 0.0;
////        } else {
////            if (Math.abs(errorDeg) < 12.0 && kI > 0.0) {
////                integralSumDegSec = Range.clip(
////                        integralSumDegSec + (errorDeg * dtSec),
////                        -MAX_INTEGRAL_DEG,
////                        MAX_INTEGRAL_DEG
////                );
////            } else {
////                integralSumDegSec = 0.0;
////            }
////
////            double pTerm = errorDeg * kP;
////            double iTerm = integralSumDegSec * kI;
////            double dTerm = -velocityDegPerSec * kD;
////            double sTerm = Math.signum(errorDeg) * kS;
////
////            double pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
////            lastCommandedPower = pidOutput * powerSign;
////        }
////
////        turretMotor.setPower(lastCommandedPower);
////    }
////
////    public void telemetry(Telemetry telemetry) {
////        if (turretMotor == null) {
////            telemetry.addData("Turret Motor", "NOT INITIALIZED");
////            return;
////        }
////        telemetry.addLine("=== TURRET MOTOR + ODOM TELEMETRY ===");
////        if (emergencyTripped) {
////            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
////        }
////        telemetry.addData("Tracking Mode", trackingModeStatus);
////        telemetry.addData("Odom Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
////                odomXIn, odomYIn, odomHeadingDeg);
////        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
////                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
////        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
////                turretMotor.getCurrentPosition(),
////                degToMotorTicks(targetPositionDeg));
////        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
////                lastCommandedPower, lastVelocityDegPerSec);
////    }
////}
////
//////package org.firstinspires.ftc.teamcode.SUBS;
//////
//////import com.acmerobotics.dashboard.config.Config;
//////import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//////import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
//////import com.qualcomm.robotcore.hardware.DcMotor;
//////import com.qualcomm.robotcore.hardware.DcMotorEx;
//////import com.qualcomm.robotcore.hardware.DcMotorSimple;
//////import com.qualcomm.robotcore.hardware.HardwareMap;
//////import com.qualcomm.robotcore.hardware.IMU;
//////import com.qualcomm.robotcore.util.Range;
//////
//////import org.firstinspires.ftc.robotcore.external.Telemetry;
//////import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//////import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//////import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//////
//////@Config
//////public class motashoota {
//////    public DcMotorEx turretMotor = null;
//////    public GoBildaPinpointDriver pinpoint = null;
//////    private IMU fallbackImu = null;
//////
//////    // =========================================================================
//////    // 1. MOTOR & ENCODER POLARITY SETTINGS (Tune in FTC Dashboard)
//////    // =========================================================================
//////    public static String TURRET_MOTOR_NAME = "turretMotor";
//////
//////    // IMPORTANT: If the turret runs away and Err climbs infinitely, flip MOTOR_POWER_SIGN between 1 and -1!
//////    // Unlike REVERSE_TURRET_MOTOR, this flips ONLY the motor voltage without flipping the encoder ticks.
//////    public static int MOTOR_POWER_SIGN = -1;
//////
//////    // Flips BOTH motor and encoder together (use this only if "Left" and "Right" presets are swapped)
//////    public static boolean REVERSE_TURRET_MOTOR = false;
//////
//////    public static double MOTOR_TICKS_PER_REV = 384.5;
//////    public static double EXTERNAL_GEAR_RATIO = 3.4;
//////    public static double TURRET_START_POS = 80.0;
//////
//////    public static double MIN_TURRET_DEG = 0.0;
//////    public static double MAX_TURRET_DEG = 425.0;
//////    public static double HARD_CUTOFF_MARGIN_DEG = 15.0; // Emergency stop margin past min/max limits
//////
//////    // =========================================================================
//////    // 2. SAFE STARTING PID GAINS (Edit live in FTC Dashboard -> motashoota)
//////    // =========================================================================
//////    public static double MANUAL_TEST_POWER = 0.0;
//////
//////    public static double kP = 0.045;             // Proportional gain
//////    public static double kI = 0.000;             // Keep at 0.0 until kP and kD are tuned
//////    public static double kD = 0.000;             // Raise to 0.0010 - 0.0020 once kP works
//////    public static double kS = 0.03;              // Minimum static friction power
//////    public static double MAX_INTEGRAL_DEG = 10.0;
//////    public static double MAX_TURRET_POWER = 0.35;// Capped at 35% power during tuning for safety
//////    public static double DEADBAND_DEG = 1.0;     // 1.0 deg deadband prevents hunting/overshoot at target
//////
//////    // =========================================================================
//////    // 3. ODOMETRY-POWERED TURNING SETTINGS (When Camera Cannot See AprilTags)
//////    // =========================================================================
//////    public static String PINPOINT_DEVICE_NAME = "imu";
//////    public static boolean ENABLE_ODOM_TURNING = true;
//////    // Flip ODOM_TURRET_SIGN between -1 and 1 if blind rotation turns the turret the wrong way!
//////    public static int ODOM_TURRET_SIGN = -1;
//////    // True = compensates for both robot spinning AND driving/strafing; False = robot spin only
//////    public static boolean ENABLE_2D_STRAFE_COMP = true;
//////    // Time without a camera update before odometry takes over (0.08 sec = 80 ms)
//////    public static double CAMERA_TIMEOUT_SEC = 0.08;
//////    // Default physical distance (in inches) to the Hive if distance isn't passed from LLcluster
//////    public static double DEFAULT_HIVE_DIST_IN = 55.0;
//////
//////    private boolean isLocked = true;
//////    private boolean emergencyTripped = false;
//////    private double targetPositionDeg = 80.0;
//////    private double integralSumDegSec = 0.0;
//////    private long lastUpdateTimeNs = 0;
//////    private double lastCommandedPower = 0.0;
//////    private double lastErrorDeg = 0.0;
//////    private double lastVelocityDegPerSec = 0.0;
//////
//////    // Odometry state & anchor variables
//////    private double odomXIn = 0.0;
//////    private double odomYIn = 0.0;
//////    private double odomHeadingDeg = 0.0;
//////    private boolean externalOdomProvided = false;
//////
//////    private boolean hasCameraAnchor = false;
//////    private boolean odomTrackingAllowed = false;
//////    private boolean unlockedBeforePreset = false;
//////    private long lastCameraLockTimeNs = 0;
//////
//////    private double anchoredTurretDeg = 80.0;
//////    private double anchoredHeadingDeg = 0.0;
//////    private double anchoredAngleToTargetDeg = 0.0;
//////    private double anchoredTargetFieldX = 0.0;
//////    private double anchoredTargetFieldY = 0.0;
//////    private double lastKnownPhysDistIn = 55.0;
//////    private String trackingModeStatus = "IDLE / MANUAL PRESET";
//////
//////    public void init(HardwareMap hwMap) {
//////        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
//////
//////        turretMotor.setDirection(REVERSE_TURRET_MOTOR
//////                ? DcMotorSimple.Direction.REVERSE
//////                : DcMotorSimple.Direction.FORWARD);
//////
//////        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//////
//////        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//////        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//////
//////        // 1. Connect to goBILDA Pinpoint v2 for blind odometry turning
//////        try {
//////            pinpoint = hwMap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
//////            pinpoint.update();
//////        } catch (Exception e) {
//////            pinpoint = null;
//////        }
//////
//////        // 2. Fallback to Control Hub IMU for heading rotation if Pinpoint is not configured
//////        if (pinpoint == null) {
//////            try {
//////                fallbackImu = hwMap.get(IMU.class, "imu");
//////                IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
//////                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
//////                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
//////                ));
//////                fallbackImu.initialize(params);
//////            } catch (Exception ignored) {
//////                fallbackImu = null;
//////            }
//////        }
//////
//////        targetPositionDeg = TURRET_START_POS;
//////        anchoredTurretDeg = TURRET_START_POS;
//////        integralSumDegSec = 0.0;
//////        isLocked = true;
//////        emergencyTripped = false;
//////        hasCameraAnchor = false;
//////        odomTrackingAllowed = false;
//////        unlockedBeforePreset = false;
//////        lastUpdateTimeNs = System.nanoTime();
//////    }
//////
//////    public double getTicksPerDegree() {
//////        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
//////    }
//////
//////    private int degToMotorTicks(double posDeg) {
//////        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
//////    }
//////
//////    private double normalizeDeg(double deg) {
//////        while (deg > 180.0) deg -= 360.0;
//////        while (deg <= -180.0) deg += 360.0;
//////        return deg;
//////    }
//////
//////    /**
//////     * Wraps target by +/- 360 degrees if it crosses MIN_TURRET_DEG or MAX_TURRET_DEG,
//////     * then clamps safely inside [MIN_TURRET_DEG, MAX_TURRET_DEG].
//////     */
//////    public double getSafeWrappedTargetDeg(double targetDeg) {
//////        while (targetDeg > MAX_TURRET_DEG && (targetDeg - 360.0) >= MIN_TURRET_DEG) {
//////            targetDeg -= 360.0;
//////        }
//////        while (targetDeg < MIN_TURRET_DEG && (targetDeg + 360.0) <= MAX_TURRET_DEG) {
//////            targetDeg += 360.0;
//////        }
//////        return Range.clip(targetDeg, MIN_TURRET_DEG, MAX_TURRET_DEG);
//////    }
//////
//////    public double getcurrentPosition() {
//////        if (turretMotor == null) return TURRET_START_POS;
//////        double ticksPerDeg = getTicksPerDegree();
//////        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
//////        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
//////    }
//////
//////    public double getCurrentVelocityDegPerSec() {
//////        if (turretMotor == null) return 0.0;
//////        double ticksPerDeg = getTicksPerDegree();
//////        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
//////        return turretMotor.getVelocity() / ticksPerDeg;
//////    }
//////
//////    // Reads live (X, Y, Heading) from Pinpoint v2 or fallback IMU
//////    private void readOdometrySensors() {
//////        if (externalOdomProvided) {
//////            externalOdomProvided = false; // Consumed external pose for this loop
//////            return;
//////        }
//////        if (pinpoint != null) {
//////            pinpoint.update();
//////            Pose2D pos = pinpoint.getPosition();
//////            odomXIn = pos.getX(DistanceUnit.INCH);
//////            odomYIn = pos.getY(DistanceUnit.INCH);
//////            odomHeadingDeg = pos.getHeading(AngleUnit.DEGREES);
//////        } else if (fallbackImu != null) {
//////            odomHeadingDeg = fallbackImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
//////        }
//////    }
//////
//////    /**
//////     * Optional: Pass RoadRunner or custom odometry pose directly from HARDWARECONFIG.
//////     */
//////    public void setExternalOdometryPose(double xInches, double yInches, double headingDegrees) {
//////        this.odomXIn = xInches;
//////        this.odomYIn = yInches;
//////        this.odomHeadingDeg = headingDegrees;
//////        this.externalOdomProvided = true;
//////    }
//////
//////    // Saves the robot's current odometry pose and turret angle whenever the camera locks a tag
//////    private void saveCameraAnchor(double lockedTurretTargetDeg, double physicalDistIn) {
//////        anchoredTurretDeg = lockedTurretTargetDeg;
//////        anchoredHeadingDeg = odomHeadingDeg;
//////        lastKnownPhysDistIn = (physicalDistIn > 10.0) ? physicalDistIn : DEFAULT_HIVE_DIST_IN;
//////
//////        // Calculate which field direction the turret is currently pointing
//////        double turretRelToRobotDeg = (anchoredTurretDeg - TURRET_START_POS) * ODOM_TURRET_SIGN;
//////        double sightFieldAngleRad = Math.toRadians(odomHeadingDeg + turretRelToRobotDeg);
//////
//////        anchoredTargetFieldX = odomXIn + lastKnownPhysDistIn * Math.cos(sightFieldAngleRad);
//////        anchoredTargetFieldY = odomYIn + lastKnownPhysDistIn * Math.sin(sightFieldAngleRad);
//////        anchoredAngleToTargetDeg = normalizeDeg(
//////                Math.toDegrees(Math.atan2(anchoredTargetFieldY - odomYIn, anchoredTargetFieldX - odomXIn))
//////                        - odomHeadingDeg
//////        );
//////
//////        hasCameraAnchor = true;
//////        odomTrackingAllowed = true;
//////        lastCameraLockTimeNs = System.nanoTime();
//////    }
//////
//////    /**
//////     * All-in-one helper: Call this inside `if (aimbot)` in HARDWARECONFIG.java, OR continue
//////     * calling `shootlock(newTarget)` when a tag is detected (both trigger odometry fallback!).
//////     */
//////    public void trackAprilTagOrOdometry(LLcluster cluster, boolean isRedAlliance, double gain) {
//////        readOdometrySensors();
//////        unlockedBeforePreset = false;
//////        odomTrackingAllowed = true;
//////
//////        if (cluster != null && cluster.isAllianceTagDetected(isRedAlliance)) {
//////            double tagBearing = cluster.getAllianceBearing(isRedAlliance);
//////            double llDist = cluster.getAllianceDistance(isRedAlliance);
//////            double physDist = Math.max(18.0, llDist * 0.65);
//////
//////            double newTarget = getcurrentPosition() - (tagBearing * gain);
//////            targetPositionDeg = getSafeWrappedTargetDeg(newTarget);
//////            isLocked = true;
//////
//////            saveCameraAnchor(targetPositionDeg, physDist);
//////            trackingModeStatus = String.format("CAMERA LOCK (Brg: %.1f)", tagBearing);
//////        }
//////        // If tag is NOT detected, update() will automatically run the odometry turning below!
//////    }
//////
//////    /**
//////     * Commands the turret to hold a target angle.
//////     * - If called right after shootunlock() (manual D-Pad presets), holds fixed chassis angle.
//////     * - If called continuously during aimbot (without shootunlock()), anchors odometry for blind turning!
//////     */
//////    public void shootlock(double targetPos) {
//////        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
//////        targetPositionDeg = getSafeWrappedTargetDeg(targetPos);
//////        isLocked = true;
//////
//////        if (unlockedBeforePreset) {
//////            // Manual D-Pad preset button was pressed: disable odometry turning so preset stays fixed
//////            odomTrackingAllowed = false;
//////            unlockedBeforePreset = false;
//////            trackingModeStatus = String.format("MANUAL PRESET (%.1f deg)", targetPositionDeg);
//////        } else {
//////            // Aimbot camera lock called shootlock(): save odometry anchor for blind turning
//////            readOdometrySensors();
//////            saveCameraAnchor(targetPositionDeg, lastKnownPhysDistIn);
//////            trackingModeStatus = "CAMERA LOCK (ANCHORED)";
//////        }
//////    }
//////
//////    public void shootunlock() {
//////        isLocked = false;
//////        emergencyTripped = false;
//////        odomTrackingAllowed = false;
//////        unlockedBeforePreset = true; // Marks the next shootlock() call as a manual D-Pad preset
//////        integralSumDegSec = 0.0;
//////        if (turretMotor != null) {
//////            turretMotor.setPower(0.0);
//////        }
//////        lastCommandedPower = 0.0;
//////    }
//////
//////    public void resetOdometryAnchor() {
//////        hasCameraAnchor = false;
//////    }
//////
//////    public void update() {
//////        if (turretMotor == null) return;
//////
//////        // 1. Update Pinpoint v2 / IMU odometry every cycle
//////        readOdometrySensors();
//////
//////        DcMotorSimple.Direction desiredDir = REVERSE_TURRET_MOTOR
//////                ? DcMotorSimple.Direction.REVERSE
//////                : DcMotorSimple.Direction.FORWARD;
//////        if (turretMotor.getDirection() != desiredDir) {
//////            turretMotor.setDirection(desiredDir);
//////        }
//////
//////        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
//////            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//////        }
//////
//////        int powerSign = (MOTOR_POWER_SIGN >= 0) ? 1 : -1;
//////
//////        if (Math.abs(MANUAL_TEST_POWER) > 0.01) {
//////            lastCommandedPower = Range.clip(MANUAL_TEST_POWER, -MAX_TURRET_POWER, MAX_TURRET_POWER) * powerSign;
//////            turretMotor.setPower(lastCommandedPower);
//////            return;
//////        }
//////
//////        if (!isLocked) {
//////            turretMotor.setPower(0.0);
//////            lastCommandedPower = 0.0;
//////            return;
//////        }
//////
//////        long nowNs = System.nanoTime();
//////
//////        // 2. ODOMETRY-POWERED TURNING WHEN CAMERA CANNOT SEE APRILTAGS
//////        double timeSinceLastCameraSec = (nowNs - lastCameraLockTimeNs) / 1e9;
//////        if (ENABLE_ODOM_TURNING && odomTrackingAllowed && hasCameraAnchor
//////                && timeSinceLastCameraSec > CAMERA_TIMEOUT_SEC) {
//////
//////            double angleDeltaDeg;
//////            if (ENABLE_2D_STRAFE_COMP && pinpoint != null) {
//////                // Full 2D translation + rotation tracking using Pinpoint (X, Y, Heading)
//////                double dx = anchoredTargetFieldX - odomXIn;
//////                double dy = anchoredTargetFieldY - odomYIn;
//////                double currentAngleToTargetDeg = normalizeDeg(
//////                        Math.toDegrees(Math.atan2(dy, dx)) - odomHeadingDeg
//////                );
//////                angleDeltaDeg = normalizeDeg(currentAngleToTargetDeg - anchoredAngleToTargetDeg);
//////            } else {
//////                // Pure rotation counter-spin using heading change
//////                double headingChangeDeg = normalizeDeg(odomHeadingDeg - anchoredHeadingDeg);
//////                angleDeltaDeg = -headingChangeDeg;
//////            }
//////
//////            double rawOdomTarget = anchoredTurretDeg + (angleDeltaDeg * ODOM_TURRET_SIGN);
//////            targetPositionDeg = getSafeWrappedTargetDeg(rawOdomTarget);
//////            trackingModeStatus = String.format("ODOM BLIND TURN (dAng: %.1f deg)", angleDeltaDeg);
//////        }
//////
//////        // 3. PIDF POSITION CONTROL LOOP
//////        double currentPosDeg = getcurrentPosition();
//////        double errorDeg = targetPositionDeg - currentPosDeg;
//////        lastErrorDeg = errorDeg;
//////
//////        // Emergency Runaway Cutoff: kills power if encoder travels past safe cable bounds
//////        if (currentPosDeg < (MIN_TURRET_DEG - HARD_CUTOFF_MARGIN_DEG)
//////                || currentPosDeg > (MAX_TURRET_DEG + HARD_CUTOFF_MARGIN_DEG)) {
//////            emergencyTripped = true;
//////            lastCommandedPower = 0.0;
//////            turretMotor.setPower(0.0);
//////            return;
//////        }
//////        emergencyTripped = false;
//////
//////        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
//////        lastUpdateTimeNs = nowNs;
//////        if (dtSec <= 0.0001 || dtSec > 0.5) {
//////            dtSec = 0.02;
//////        }
//////
//////        double velocityDegPerSec = getCurrentVelocityDegPerSec();
//////        lastVelocityDegPerSec = velocityDegPerSec;
//////
//////        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
//////            integralSumDegSec = 0.0;
//////            lastCommandedPower = 0.0;
//////        } else {
//////            if (Math.abs(errorDeg) < 12.0 && kI > 0.0) {
//////                integralSumDegSec = Range.clip(
//////                        integralSumDegSec + (errorDeg * dtSec),
//////                        -MAX_INTEGRAL_DEG,
//////                        MAX_INTEGRAL_DEG
//////                );
//////            } else {
//////                integralSumDegSec = 0.0;
//////            }
//////
//////            double pTerm = errorDeg * kP;
//////            double iTerm = integralSumDegSec * kI;
//////            double dTerm = -velocityDegPerSec * kD;
//////            double sTerm = Math.signum(errorDeg) * kS;
//////
//////            double pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
//////            lastCommandedPower = pidOutput * powerSign;
//////        }
//////
//////        turretMotor.setPower(lastCommandedPower);
//////    }
//////
//////    public void telemetry(Telemetry telemetry) {
//////        if (turretMotor == null) {
//////            telemetry.addData("Turret Motor", "NOT INITIALIZED");
//////            return;
//////        }
//////        telemetry.addLine("=== TURRET MOTOR + ODOM TELEMETRY ===");
//////        if (emergencyTripped) {
//////            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
//////        }
//////        telemetry.addData("Tracking Mode", trackingModeStatus);
//////        telemetry.addData("Odom Source", (pinpoint != null) ? "Pinpoint v2 (2D + Heading)"
//////                : (fallbackImu != null) ? "Hub IMU (Heading Only)" : "NONE");
//////        telemetry.addData("Odom Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
//////                odomXIn, odomYIn, odomHeadingDeg);
//////        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
//////                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
//////        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
//////                turretMotor.getCurrentPosition(),
//////                degToMotorTicks(targetPositionDeg));
//////        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
//////                lastCommandedPower, lastVelocityDegPerSec);
//////    }
//////}
//////
//////
//////
////////package org.firstinspires.ftc.teamcode.SUBS;
////////
////////import com.acmerobotics.dashboard.config.Config;
////////import com.qualcomm.robotcore.hardware.DcMotor;
////////import com.qualcomm.robotcore.hardware.DcMotorEx;
////////import com.qualcomm.robotcore.hardware.DcMotorSimple;
////////import com.qualcomm.robotcore.hardware.HardwareMap;
////////import com.qualcomm.robotcore.util.Range;
////////
////////import org.firstinspires.ftc.robotcore.external.Telemetry;
////////
////////@Config
////////public class motashoota {
////////    public DcMotorEx turretMotor = null;
////////
////////    // =========================================================================
////////    // 1. MOTOR & ENCODER POLARITY SETTINGS (Tune in FTC Dashboard)
////////    // =========================================================================
////////    public static String TURRET_MOTOR_NAME = "turretMotor";
////////
////////    // IMPORTANT: If the turret runs away and Err climbs infinitely, flip MOTOR_POWER_SIGN between 1 and -1!
////////    // Unlike REVERSE_TURRET_MOTOR, this flips ONLY the motor voltage without flipping the encoder ticks.
////////    public static int MOTOR_POWER_SIGN = -1;
////////
////////    // Flips BOTH motor and encoder together (use this only if "Left" and "Right" presets are swapped)
////////    public static boolean REVERSE_TURRET_MOTOR = false;
////////
////////    public static double MOTOR_TICKS_PER_REV = 384.5;
////////    public static double EXTERNAL_GEAR_RATIO = 3.4;
////////    public static double TURRET_START_POS = 80.0;
////////
////////    public static double MIN_TURRET_DEG = 0.0;
////////    public static double MAX_TURRET_DEG = 425.0;
////////    public static double HARD_CUTOFF_MARGIN_DEG = 15.0; // Emergency stop margin past min/max limits
////////
////////    // =========================================================================
////////    // 2. SAFE STARTING PID GAINS (Edit live in FTC Dashboard -> motashoota)
////////    // =========================================================================
////////    public static double MANUAL_TEST_POWER = 0.0;
////////
////////    public static double kP = 0.045;             // Start low to prevent violent overshoot
////////    public static double kI = 0.000;             // Keep at 0.0 until kP and kD are tuned
////////    public static double kD = 0.000;             // Raise to 0.0010 - 0.0020 once kP works
////////    public static double kS = 0.03;             // Reduced from 0.12 so turret doesn't launch past target
////////    public static double MAX_INTEGRAL_DEG = 10.0;
////////    public static double MAX_TURRET_POWER = 0.35;// Capped at 35% power during tuning for safety
////////    public static double DEADBAND_DEG = 1.0;     // 1.0 deg deadband prevents hunting/overshoot at target
////////
////////    private boolean isLocked = true;
////////    private boolean emergencyTripped = false;
////////    private double targetPositionDeg = 180.0;
////////    private double integralSumDegSec = 0.0;
////////    private long lastUpdateTimeNs = 0;
////////    private double lastCommandedPower = 0.0;
////////    private double lastErrorDeg = 0.0;
////////    private double lastVelocityDegPerSec = 0.0;
////////
////////    public void init(HardwareMap hwMap) {
////////        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
////////
////////        turretMotor.setDirection(REVERSE_TURRET_MOTOR
////////                ? DcMotorSimple.Direction.REVERSE
////////                : DcMotorSimple.Direction.FORWARD);
////////
////////        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////////
////////        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
////////        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////////
////////        targetPositionDeg = TURRET_START_POS;
////////        integralSumDegSec = 0.0;
////////        isLocked = true;
////////        emergencyTripped = false;
////////        lastUpdateTimeNs = System.nanoTime();
////////    }
////////
////////    public double getTicksPerDegree() {
////////        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
////////    }
////////
////////    private int degToMotorTicks(double posDeg) {
////////        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
////////    }
////////
////////    public double getcurrentPosition() {
////////        if (turretMotor == null) return TURRET_START_POS;
////////        double ticksPerDeg = getTicksPerDegree();
////////        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
////////        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
////////    }
////////
////////    public double getCurrentVelocityDegPerSec() {
////////        if (turretMotor == null) return 0.0;
////////        double ticksPerDeg = getTicksPerDegree();
////////        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
////////        return turretMotor.getVelocity() / ticksPerDeg;
////////    }
////////
////////    public void shootlock(double targetPos) {
////////        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
////////        targetPositionDeg = Range.clip(targetPos, MIN_TURRET_DEG, MAX_TURRET_DEG);
////////        isLocked = true;
////////    }
////////
////////    public void shootunlock() {
////////        isLocked = false;
////////        emergencyTripped = false;
////////        integralSumDegSec = 0.0;
////////        if (turretMotor != null) {
////////            turretMotor.setPower(0.0);
////////        }
////////        lastCommandedPower = 0.0;
////////    }
////////
////////    public void update() {
////////        if (turretMotor == null) return;
////////
////////        DcMotorSimple.Direction desiredDir = REVERSE_TURRET_MOTOR
////////                ? DcMotorSimple.Direction.REVERSE
////////                : DcMotorSimple.Direction.FORWARD;
////////        if (turretMotor.getDirection() != desiredDir) {
////////            turretMotor.setDirection(desiredDir);
////////        }
////////
////////        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
////////            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////////        }
////////
////////        int powerSign = (MOTOR_POWER_SIGN >= 0) ? 1 : -1;
////////
////////        if (Math.abs(MANUAL_TEST_POWER) > 0.01) {
////////            lastCommandedPower = Range.clip(MANUAL_TEST_POWER, -MAX_TURRET_POWER, MAX_TURRET_POWER) * powerSign;
////////            turretMotor.setPower(lastCommandedPower);
////////            return;
////////        }
////////
////////        if (!isLocked) {
////////            turretMotor.setPower(0.0);
////////            lastCommandedPower = 0.0;
////////            return;
////////        }
////////
////////        double currentPosDeg = getcurrentPosition();
////////        double errorDeg = targetPositionDeg - currentPosDeg;
////////        lastErrorDeg = errorDeg;
////////
////////        // Emergency Runaway Cutoff: kills power if encoder travels past safe cable bounds
////////        if (currentPosDeg < (MIN_TURRET_DEG - HARD_CUTOFF_MARGIN_DEG)
////////                || currentPosDeg > (MAX_TURRET_DEG + HARD_CUTOFF_MARGIN_DEG)) {
////////            emergencyTripped = true;
////////            lastCommandedPower = 0.0;
////////            turretMotor.setPower(0.0);
////////            return;
////////        }
////////        emergencyTripped = false;
////////
////////        long nowNs = System.nanoTime();
////////        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
////////        lastUpdateTimeNs = nowNs;
////////        if (dtSec <= 0.0001 || dtSec > 0.5) {
////////            dtSec = 0.02;
////////        }
////////
////////        double velocityDegPerSec = getCurrentVelocityDegPerSec();
////////        lastVelocityDegPerSec = velocityDegPerSec;
////////
////////        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
////////            integralSumDegSec = 0.0;
////////            lastCommandedPower = 0.0;
////////        } else {
////////            if (Math.abs(errorDeg) < 12.0 && kI > 0.0) {
////////                integralSumDegSec = Range.clip(
////////                        integralSumDegSec + (errorDeg * dtSec),
////////                        -MAX_INTEGRAL_DEG,
////////                        MAX_INTEGRAL_DEG
////////                );
////////            } else {
////////                integralSumDegSec = 0.0;
////////            }
////////
////////            double pTerm = errorDeg * kP;
////////            double iTerm = integralSumDegSec * kI;
////////            double dTerm = -velocityDegPerSec * kD;
////////            double sTerm = Math.signum(errorDeg) * kS;
////////
////////            double pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
////////            lastCommandedPower = pidOutput * powerSign;
////////        }
////////
////////        turretMotor.setPower(lastCommandedPower);
////////    }
////////
////////    public void telemetry(Telemetry telemetry) {
////////        if (turretMotor == null) {
////////            telemetry.addData("Turret Motor", "NOT INITIALIZED");
////////            return;
////////        }
////////        telemetry.addLine("=== TURRET MOTOR TELEMETRY ===");
////////        if (emergencyTripped) {
////////            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
////////        }
////////        telemetry.addData("Motor Power Sign", "%d (Port %d)", MOTOR_POWER_SIGN, turretMotor.getPortNumber());
////////        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
////////                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
////////        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
////////                turretMotor.getCurrentPosition(),
////////                degToMotorTicks(targetPositionDeg));
////////        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
////////                lastCommandedPower, lastVelocityDegPerSec);
////////    }
////////}