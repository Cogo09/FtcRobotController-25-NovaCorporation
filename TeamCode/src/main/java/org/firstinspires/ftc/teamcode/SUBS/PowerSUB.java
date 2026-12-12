package org.firstinspires.ftc.teamcode.SUBS;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.UTILITIES.FlyUTIL;

import java.util.List;

@Config
public class PowerSUB {
    private DcMotor intakeReg;
    private DcMotor intakeLock;
    private DcMotorEx shooter;
    private GoBildaPinpointDriver pinpoint = null;

    // =========================================================================
    // 1. LIVE-TUNABLE POWER BY DISTANCE CONSTANTS (Edit in FTC Dashboard -> PowerSUB)
    // =========================================================================
    public static double MIN_DISTANCE = 104.0;        // Closest shooting distance (in Limelight scale inches)
    public static double MAX_DISTANCE = 122.0;        // Farthest shooting distance (in Limelight scale inches)
    public static double MIN_FACTOR = 0.435;           // Velocity multiplier at MIN_DISTANCE
    public static double MAX_FACTOR = 0.465;           // Velocity multiplier at MAX_DISTANCE
    public static double MAX_EXPECTED_ANGLE = 45.0;   // Entry angle (deg) that receives full angle boost
    public static double MAX_ANGLE_BOOST = 0.06;      // Extra multiplier added at MAX_EXPECTED_ANGLE (45 deg)
    public static double MIN_TOTAL_FACTOR = 0.25;     // Floor so driving fast forward never stalls the flywheel
    public static double MAX_TOTAL_FACTOR = 1.0;      // Upper safety cap

    // =========================================================================
    // 2. SHOOT-ON-THE-MOVE VELOCITY COMPENSATION (Edit in FTC Dashboard -> PowerSUB)
    // =========================================================================
    public static boolean ENABLE_VELOCITY_COMP = true;
    public static String PINPOINT_DEVICE_NAME = "imu";      // Matches your HARDWARECONFIG Pinpoint name
    // Factor subtracted per 1 in/s driving toward the Hive (0.0015 * 40 in/s = -0.06 factor reduction)
    public static double RADIAL_VEL_COMP_GAIN = 0.0015;
    // Maximum +/- velocity factor adjustment allowed from robot motion
    public static double MAX_VEL_FACTOR_OFFSET = 0.15;
    // Low-pass filter (0.1 = very smooth, 1.0 = raw unfiltered) to prevent flywheel jitter from encoder noise
    public static double VEL_FILTER_ALPHA = 0.35;
    // Ignore tiny chassis drift below this speed (in/s)
    public static double VEL_DEADBAND_IN_PER_SEC = 1.5;

    // Turret lead-angle parameters (used by HARDWARECONFIG for strafing shots)
    public static double SHOT_FLIGHT_TIME_SEC = 0.65;       // Estimated ball air time from shooter to Hive (sec)
    public static double TURRET_LEAD_GAIN = 1.0;            // Scale factor (0.0 = off, 1.0 = full physics lead)
    public static double MAX_TURRET_LEAD_DEG = 20.0;        // Safety clamp on turret lead angle (degrees)

    // =========================================================================
    // 3. LIVE-TUNABLE PRESET FACTORS & FLYWHEEL PIDF (Defaults from FlyUTIL)
    // =========================================================================
    public static double HIGH_VELO = FlyUTIL.highvelo;
    public static double EXTRA_FACTOR = 0.90;
    public static double LITTLE_FACTOR = 0.44;
    public static double EXTRALITTLE_FACTOR = 0.42;

    public static double SHOOTER_P = FlyUTIL.p;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = FlyUTIL.f;

    // Live state tracking for distance scaling and telemetry
    private double targetDistance = 104.0;
    private double targetEntryAngle = 0.0;
    private double lastCommandedVelo = 0.0;
    private double lastDistanceFactor = 0.0;
    private double lastAngleBoost = 0.0;
    private double lastVelFactorOffset = 0.0;
    private double lastTotalFactor = 0.0;

    // Live robot velocity tracking state (in/s)
    private double fieldVelX = 0.0;
    private double fieldVelY = 0.0;
    private double filteredRadialVel = 0.0;       // + toward Hive, - away from Hive (in/s)
    private double filteredTangentialVel = 0.0;   // + strafing left of sightline, - strafing right (in/s)
    private double fieldAngleToTargetRad = 0.0;
    private double physicalDistToTargetIn = 55.0;
    private double computedTurretLeadDeg = 0.0;

    private boolean externalVelocityProvided = false;
    private double prevTargetDistance = Double.NaN;
    private long lastDistUpdateNs = 0;

    private double appliedP = Double.NaN;
    private double appliedI = Double.NaN;
    private double appliedD = Double.NaN;
    private double appliedF = Double.NaN;

    public enum gunSTATE {ON, OFF, EXTRA, LITTLE, EXTRALITTLE, DISTANCE_BASED, IDLE}

    private PowerSUB.gunSTATE gunStateVar = PowerSUB.gunSTATE.IDLE;

    public void power() {
        gunStateVar = gunSTATE.ON;
    }
    public double getCurrentVelocity() {
        return (shooter != null) ? shooter.getVelocity() : 0.0;
    }

    public double getTargetVelocity() {
        return lastCommandedVelo;
    }

    public void setPowerByDistance(double distanceInches, double entryAngleDegrees) {
        gunStateVar = gunSTATE.DISTANCE_BASED;
        this.targetDistance = distanceInches;
        this.targetEntryAngle = Math.abs(entryAngleDegrees);

        // Fallback radial velocity estimation if HARDWARECONFIG has not injected Pinpoint velocity
        long nowNs = System.nanoTime();
        if (!externalVelocityProvided) {
            if (!Double.isNaN(prevTargetDistance) && lastDistUpdateNs > 0) {
                double dt = (nowNs - lastDistUpdateNs) / 1e9;
                if (dt > 0.005 && dt < 0.25) {
                    // Closing speed is positive when distance is shrinking
                    double rawClosingVel = -(distanceInches - prevTargetDistance) / dt;
                    rawClosingVel = Range.clip(rawClosingVel, -80.0, 80.0);
                    double alpha = Range.clip(VEL_FILTER_ALPHA, 0.05, 1.0);
                    filteredRadialVel += alpha * (rawClosingVel - filteredRadialVel);
                }
            }
            prevTargetDistance = distanceInches;
            lastDistUpdateNs = nowNs;
        }
    }

    /**
     * Feeds live field-centric robot velocity and target geometry into PowerSUB for
     * shoot-on-the-move flywheel and turret lead compensation.
     *
     * @param fieldVelXInPerSec     Robot field X velocity in inches/sec (from Pinpoint getVelX)
     * @param fieldVelYInPerSec     Robot field Y velocity in inches/sec (from Pinpoint getVelY)
     * @param fieldAngleToTargetRad Field angle from robot to Hive face in radians: atan2(dy, dx)
     * @param physDistToTargetIn    Physical floor distance from robot to Hive face in inches
     */

    public void updateRobotVelocity(double fieldVelXInPerSec,
                                    double fieldVelYInPerSec,
                                    double fieldAngleToTargetRad,
                                    double physDistToTargetIn) {
        this.fieldVelX = fieldVelXInPerSec;
        this.fieldVelY = fieldVelYInPerSec;
        this.fieldAngleToTargetRad = fieldAngleToTargetRad;
        this.physicalDistToTargetIn = Math.max(18.0, physDistToTargetIn);
        this.externalVelocityProvided = true;

        // Project field velocity onto the sightline vector pointing from robot -> Hive
        double cosA = Math.cos(fieldAngleToTargetRad);
        double sinA = Math.sin(fieldAngleToTargetRad);

        double rawRadialVel = (fieldVelXInPerSec * cosA) + (fieldVelYInPerSec * sinA);
        double rawTangentialVel = (-fieldVelXInPerSec * sinA) + (fieldVelYInPerSec * cosA);

        double alpha = Range.clip(VEL_FILTER_ALPHA, 0.05, 1.0);
        filteredRadialVel += alpha * (rawRadialVel - filteredRadialVel);
        filteredTangentialVel += alpha * (rawTangentialVel - filteredTangentialVel);

        updateTurretLeadAngle();
    }

    /**
     * Convenience overload: reads field velocity directly from a GoBildaPinpointDriver instance
     * (without triggering a duplicate I2C pinpoint.update() call).
     */
    public void updateRobotVelocityFromPinpoint(GoBildaPinpointDriver ppDriver,
                                                double fieldAngleToTargetRad,
                                                double physDistToTargetIn) {
        if (ppDriver == null) return;
        double vx = ppDriver.getVelX(DistanceUnit.INCH);
        double vy = ppDriver.getVelY(DistanceUnit.INCH);
        if (Double.isNaN(vx) || Double.isNaN(vy)) return;
        updateRobotVelocity(vx, vy, fieldAngleToTargetRad, physDistToTargetIn);
    }

    // Computes lateral lead angle (in degrees CCW+) to add to the turret's desired angle while strafing
    private void updateTurretLeadAngle() {
        if (!ENABLE_VELOCITY_COMP || Math.abs(filteredTangentialVel) < VEL_DEADBAND_IN_PER_SEC) {
            computedTurretLeadDeg = 0.0;
            return;
        }
        // Virtual target shift: aim opposite to sideways robot velocity * flight time
        double effectiveRadialDist = Math.max(24.0, physicalDistToTargetIn - (filteredRadialVel * SHOT_FLIGHT_TIME_SEC));
        double lateralDriftIn = filteredTangentialVel * SHOT_FLIGHT_TIME_SEC;
        double rawLeadDeg = -Math.toDegrees(Math.atan2(lateralDriftIn, effectiveRadialDist)) * TURRET_LEAD_GAIN;
        computedTurretLeadDeg = Range.clip(rawLeadDeg, -MAX_TURRET_LEAD_DEG, MAX_TURRET_LEAD_DEG);
    }

    /**
     * Returns the lateral turret lead angle (degrees CCW+) to compensate for strafing while shooting.
     * Add this directly to desiredTurretRelDeg in HARDWARECONFIG.java.
     */
    public double getTurretLeadAngleDeg() {
        return ENABLE_VELOCITY_COMP ? computedTurretLeadDeg : 0.0;
    }

    public double getRadialVelocityInPerSec() {
        return filteredRadialVel;
    }

    public double getTangentialVelocityInPerSec() {
        return filteredTangentialVel;
    }

    public void littlepower() {
        gunStateVar = gunSTATE.LITTLE;
    }

    public void extralittle() {
        gunStateVar = gunSTATE.EXTRALITTLE;
    }

    public void gunoff() {
        gunStateVar = gunSTATE.OFF;
    }

    public void extrapower() {
        gunStateVar = gunSTATE.EXTRA;
    }

    public void gunidle() {
        gunStateVar = gunSTATE.IDLE;
    }

    public enum intakeSTATE {FRONTON, OFF, ALLON, REVERSE, IDLE}

    private PowerSUB.intakeSTATE intakeStateVar = PowerSUB.intakeSTATE.IDLE;

    public void fronton() {
        intakeStateVar = intakeSTATE.FRONTON;
    }

    public void allon() {
        intakeStateVar = intakeSTATE.ALLON;
    }

    public void intakeoff() {
        intakeStateVar = intakeSTATE.OFF;
    }

    public void intakeidle() {
        intakeStateVar = intakeSTATE.IDLE;
    }

    public void intakereverse() {
        intakeStateVar = intakeSTATE.REVERSE;
    }

    public PowerSUB(HardwareMap hwMap) {
        shooter = hwMap.get(DcMotorEx.class, "shooter");
        intakeReg = hwMap.get(DcMotor.class, "intakeReg");
        intakeLock = hwMap.get(DcMotor.class, "intakeLock");

        intakeReg.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLock.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intakeLock.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeReg.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        syncShooterPIDF();

        // Optional standalone Pinpoint handle (used only if HARDWARECONFIG does not call updateRobotVelocity)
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
    }

    // Automatically updates the motor PIDF coefficients if you tweak SHOOTER_P or SHOOTER_F in FTC Dashboard
    private void syncShooterPIDF() {
        if (shooter == null) return;
        if (SHOOTER_P != appliedP || SHOOTER_I != appliedI || SHOOTER_D != appliedD || SHOOTER_F != appliedF) {
            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            appliedP = SHOOTER_P;
            appliedI = SHOOTER_I;
            appliedD = SHOOTER_D;
            appliedF = SHOOTER_F;
        }
    }

    public void update() {
        syncShooterPIDF();

        // 1. Intake State Machine
        switch (intakeStateVar) {
            case ALLON:
                intakeLock.setPower(0.8);
                intakeReg.setPower(0.8);
                break;

            case FRONTON:
                intakeReg.setPower(1.0);
                intakeLock.setPower(0.0);
                break;

            case OFF:
            case IDLE:
                intakeReg.setPower(0.0);
                intakeLock.setPower(0.0);
                break;

            case REVERSE:
                intakeReg.setPower(-1.0);
                intakeLock.setPower(-1.0);
                break;
        }

        // 2. Shooter Flywheel State Machine
        switch (gunStateVar) {
            case ON:
                lastVelFactorOffset = 0.0;
                lastTotalFactor = 1.0;
                lastCommandedVelo = HIGH_VELO;
                shooter.setVelocity(lastCommandedVelo);
                break;

            case DISTANCE_BASED:
                double span = Math.max(1.0, MAX_DISTANCE - MIN_DISTANCE);
                double clampedDist = Range.clip(targetDistance, MIN_DISTANCE, MAX_DISTANCE);

                // 1. Linear interpolation between MIN_FACTOR and MAX_FACTOR
                lastDistanceFactor = MIN_FACTOR + ((clampedDist - MIN_DISTANCE) / span) * (MAX_FACTOR - MIN_FACTOR);

                // 2. Entry-angle boost for diagonal shots
                double angleSpan = Math.max(1.0, MAX_EXPECTED_ANGLE);
                double clampedAngle = Range.clip(targetEntryAngle, 0.0, angleSpan);
                lastAngleBoost = (clampedAngle / angleSpan) * MAX_ANGLE_BOOST;

                // 3. Shoot-on-the-move radial velocity compensation
                // Driving toward Hive (+radialVel) lowers power; driving away (-radialVel) boosts power
                if (ENABLE_VELOCITY_COMP && Math.abs(filteredRadialVel) >= VEL_DEADBAND_IN_PER_SEC) {
                    double rawVelOffset = -filteredRadialVel * RADIAL_VEL_COMP_GAIN;
                    lastVelFactorOffset = Range.clip(rawVelOffset, -MAX_VEL_FACTOR_OFFSET, MAX_VEL_FACTOR_OFFSET);
                } else {
                    lastVelFactorOffset = 0.0;
                }

                // 4. Combine distance + entry angle + robot velocity offset
                lastTotalFactor = Range.clip(
                        lastDistanceFactor + lastAngleBoost + lastVelFactorOffset,
                        MIN_TOTAL_FACTOR,
                        MAX_TOTAL_FACTOR
                );
                lastCommandedVelo = lastTotalFactor * HIGH_VELO;

                shooter.setVelocity(lastCommandedVelo);
                break;

            case EXTRA:
                lastVelFactorOffset = 0.0;
                lastTotalFactor = EXTRA_FACTOR;
                lastCommandedVelo = EXTRA_FACTOR * HIGH_VELO;
                shooter.setVelocity(lastCommandedVelo);
                break;

            case LITTLE:
                lastVelFactorOffset = 0.0;
                lastTotalFactor = LITTLE_FACTOR;
                lastCommandedVelo = LITTLE_FACTOR * HIGH_VELO;
                shooter.setVelocity(lastCommandedVelo);
                break;

            case EXTRALITTLE:
                lastVelFactorOffset = 0.0;
                lastTotalFactor = EXTRALITTLE_FACTOR;
                lastCommandedVelo = EXTRALITTLE_FACTOR * HIGH_VELO;
                shooter.setVelocity(lastCommandedVelo);
                break;

            case OFF:
            case IDLE:
                lastVelFactorOffset = 0.0;
                lastTotalFactor = 0.0;
                lastCommandedVelo = 0.0;
                shooter.setVelocity(0.0);
                break;
        }
    }

    public void telemetry(Telemetry telemetry) {
        double currentVelo = (shooter != null) ? shooter.getVelocity() : 0.0;
        double currentRPM = (currentVelo / 28.0) * 60.0;
        double targetRPM = (lastCommandedVelo / 28.0) * 60.0;

        telemetry.addLine("=== POWERSUB SHOOTER + SOTM TELEMETRY ===");
        telemetry.addData("Gun State", gunStateVar);
        telemetry.addData("shootervelo (Ticks/s)", "Actual: %.0f | Target: %.0f", currentVelo, lastCommandedVelo);
        telemetry.addData("Shooter Speed (Est RPM)", "Actual: %.0f RPM | Target: %.0f RPM", currentRPM, targetRPM);
        telemetry.addData("Robot Vel (Radial / Strafe)", "%.1f in/s | %.1f in/s (Lead: %.1f deg)",
                filteredRadialVel, filteredTangentialVel, computedTurretLeadDeg);
        if (gunStateVar == gunSTATE.DISTANCE_BASED) {
            telemetry.addData("PowerByDist (Dist / Ang)", "%.1f in | %.1f deg", targetDistance, targetEntryAngle);
            telemetry.addData("Factor Breakdown", "Total: %.2f (Dist: %.2f + Ang: %.2f + Vel: %+.3f)",
                    lastTotalFactor, lastDistanceFactor, lastAngleBoost, lastVelFactorOffset);
        }
    }

    class MotorAction implements Action {
        List<Runnable> funcs;
        private final PowerSUB powersub;

        public MotorAction(PowerSUB powersub, List<Runnable> funcs) {
            this.funcs = funcs;
            this.powersub = powersub;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            for (Runnable func : funcs) {
                func.run();
            }
            powersub.update();
            return false;
        }
    }

    public Action gunAction(List<Runnable> funcs) {
        return new MotorAction(this, funcs);
    }
}
//package org.firstinspires.ftc.teamcode.SUBS;
//
//import androidx.annotation.NonNull;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.Action;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.PIDFCoefficients;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.teamcode.UTILITIES.FlyUTIL;
//
//import java.util.List;
//
//@Config
//public class PowerSUB {
//    private DcMotor intakeReg;
//    private DcMotor intakeLock;
//    private DcMotorEx shooter;
//
//    // =========================================================================
//    // 1. LIVE-TUNABLE POWER BY DISTANCE CONSTANTS (Edit in FTC Dashboard -> PowerSUB)
//    // =========================================================================
//    public static double MIN_DISTANCE = 104.0;        // Closest shooting distance (in Limelight scale inches)
//    public static double MAX_DISTANCE = 122.0;       // Farthest shooting distance (in Limelight scale inches)
//    public static double MIN_FACTOR = 0.45;          // Velocity multiplier at MIN_DISTANCE (80 in)
//    public static double MAX_FACTOR = 0.52;          // Velocity multiplier at MAX_DISTANCE (146 in)
//    public static double MAX_EXPECTED_ANGLE = 45.0;  // Entry angle (deg) that receives full angle boost
//    public static double MAX_ANGLE_BOOST = 0.06;     // Extra multiplier added at MAX_EXPECTED_ANGLE (45 deg)
//    public static double MAX_TOTAL_FACTOR = 1.0;    // Upper safety cap so MAX_FACTOR (1.18) isn't cut off at 1.0!
//
//    // =========================================================================
//    // 2. LIVE-TUNABLE PRESET FACTORS & FLYWHEEL PIDF (Defaults from FlyUTIL)
//    // =========================================================================
//    public static double HIGH_VELO = FlyUTIL.highvelo;
//    public static double EXTRA_FACTOR = 0.90;
//    public static double LITTLE_FACTOR = 0.44;
//    public static double EXTRALITTLE_FACTOR = 0.42;
//
//    public static double SHOOTER_P = FlyUTIL.p;
//    public static double SHOOTER_I = 0.0;
//    public static double SHOOTER_D = 0.0;
//    public static double SHOOTER_F = FlyUTIL.f;
//
//    // Live state tracking for distance scaling and telemetry
//    private double targetDistance = 80.0;
//    private double targetEntryAngle = 0.0;
//    private double lastCommandedVelo = 0.0;
//    private double lastDistanceFactor = 0.0;
//    private double lastAngleBoost = 0.0;
//    private double lastTotalFactor = 0.0;
//
//    private double appliedP = Double.NaN;
//    private double appliedI = Double.NaN;
//    private double appliedD = Double.NaN;
//    private double appliedF = Double.NaN;
//
//    public enum gunSTATE {ON, OFF, EXTRA, LITTLE, EXTRALITTLE, DISTANCE_BASED, IDLE}
//
//    private PowerSUB.gunSTATE gunStateVar = PowerSUB.gunSTATE.IDLE;
//
//    public void power() {
//        gunStateVar = gunSTATE.ON;
//    }
//
//    public void setPowerByDistance(double distanceInches, double entryAngleDegrees) {
//        gunStateVar = gunSTATE.DISTANCE_BASED;
//        this.targetDistance = distanceInches;
//        this.targetEntryAngle = Math.abs(entryAngleDegrees);
//    }
//
//    public void littlepower() {
//        gunStateVar = gunSTATE.LITTLE;
//    }
//
//    public void extralittle() {
//        gunStateVar = gunSTATE.EXTRALITTLE;
//    }
//
//    public void gunoff() {
//        gunStateVar = gunSTATE.OFF;
//    }
//
//    public void extrapower() {
//        gunStateVar = gunSTATE.EXTRA;
//    }
//
//    public void gunidle() {
//        gunStateVar = gunSTATE.IDLE;
//    }
//
//    public enum intakeSTATE {FRONTON, OFF, ALLON, REVERSE, IDLE}
//
//    private PowerSUB.intakeSTATE intakeStateVar = PowerSUB.intakeSTATE.IDLE;
//
//    public void fronton() {
//        intakeStateVar = intakeSTATE.FRONTON;
//    }
//
//    public void allon() {
//        intakeStateVar = intakeSTATE.ALLON;
//    }
//
//    public void intakeoff() {
//        intakeStateVar = intakeSTATE.OFF;
//    }
//
//    public void intakeidle() {
//        intakeStateVar = intakeSTATE.IDLE;
//    }
//
//    public void intakereverse() {
//        intakeStateVar = intakeSTATE.REVERSE;
//    }
//
//    public PowerSUB(HardwareMap hwMap) {
//        shooter = hwMap.get(DcMotorEx.class, "shooter");
//        intakeReg = hwMap.get(DcMotor.class, "intakeReg");
//        intakeLock = hwMap.get(DcMotor.class, "intakeLock");
//
//        intakeReg.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        intakeLock.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//
//        intakeLock.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeReg.setDirection(DcMotorSimple.Direction.REVERSE);
//        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        syncShooterPIDF();
//    }
//
//    // Automatically updates the motor PIDF coefficients if you tweak SHOOTER_P or SHOOTER_F in FTC Dashboard
//    private void syncShooterPIDF() {
//        if (shooter == null) return;
//        if (SHOOTER_P != appliedP || SHOOTER_I != appliedI || SHOOTER_D != appliedD || SHOOTER_F != appliedF) {
//            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
//            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
//            appliedP = SHOOTER_P;
//            appliedI = SHOOTER_I;
//            appliedD = SHOOTER_D;
//            appliedF = SHOOTER_F;
//        }
//    }
//
//    public void update() {
//        syncShooterPIDF();
//
//        // 1. Intake State Machine
//        switch (intakeStateVar) {
//            case ALLON:
//                intakeLock.setPower(1.0);
//                intakeReg.setPower(1.0);
//                break;
//
//            case FRONTON:
//                intakeReg.setPower(1.0);
//                intakeLock.setPower(0.0);
//                break;
//
//            case OFF:
//            case IDLE:
//                intakeReg.setPower(0.0);
//                intakeLock.setPower(0.0);
//                break;
//
//            case REVERSE:
//                intakeReg.setPower(-1.0);
//                intakeLock.setPower(-1.0);
//                break;
//        }
//
//        // 2. Shooter Flywheel State Machine
//        switch (gunStateVar) {
//            case ON:
//                lastTotalFactor = 1.0;
//                lastCommandedVelo = HIGH_VELO;
//                shooter.setVelocity(lastCommandedVelo);
//                break;
//
//            case DISTANCE_BASED:
//                double span = Math.max(1.0, MAX_DISTANCE - MIN_DISTANCE);
//                double clampedDist = Range.clip(targetDistance, MIN_DISTANCE, MAX_DISTANCE);
//
//                // 1. Linear interpolation between MIN_FACTOR and MAX_FACTOR
//                lastDistanceFactor = MIN_FACTOR + ((clampedDist - MIN_DISTANCE) / span) * (MAX_FACTOR - MIN_FACTOR);
//
//                // 2. Entry-angle boost for diagonal shots
//                double angleSpan = Math.max(1.0, MAX_EXPECTED_ANGLE);
//                double clampedAngle = Range.clip(targetEntryAngle, 0.0, angleSpan);
//                lastAngleBoost = (clampedAngle / angleSpan) * MAX_ANGLE_BOOST;
//
//                // 3. Apply combined factor (capped at MAX_TOTAL_FACTOR so 1.18 isn't clipped to 1.0)
//                lastTotalFactor = Range.clip(lastDistanceFactor + lastAngleBoost, 0.0, MAX_TOTAL_FACTOR);
//                lastCommandedVelo = lastTotalFactor * HIGH_VELO;
//
//                shooter.setVelocity(lastCommandedVelo);
//                break;
//
//            case EXTRA:
//                lastTotalFactor = EXTRA_FACTOR;
//                lastCommandedVelo = EXTRA_FACTOR * HIGH_VELO;
//                shooter.setVelocity(lastCommandedVelo);
//                break;
//
//            case LITTLE:
//                lastTotalFactor = LITTLE_FACTOR;
//                lastCommandedVelo = LITTLE_FACTOR * HIGH_VELO;
//                shooter.setVelocity(lastCommandedVelo);
//                break;
//
//            case EXTRALITTLE:
//                lastTotalFactor = EXTRALITTLE_FACTOR;
//                lastCommandedVelo = EXTRALITTLE_FACTOR * HIGH_VELO;
//                shooter.setVelocity(lastCommandedVelo);
//                break;
//
//            case OFF:
//            case IDLE:
//                lastTotalFactor = 0.0;
//                lastCommandedVelo = 0.0;
//                shooter.setVelocity(0.0);
//                break;
//        }
//    }
//
//    public void telemetry(Telemetry telemetry) {
//        double currentVelo = (shooter != null) ? shooter.getVelocity() : 0.0;
//        // Convert ticks/sec to RPM assuming 28 ticks/rev bare 6000 RPM motor
//        double currentRPM = (currentVelo / 28.0) * 60.0;
//        double targetRPM = (lastCommandedVelo / 28.0) * 60.0;
//
//        telemetry.addLine("=== POWERSUB SHOOTER TELEMETRY ===");
//        telemetry.addData("Gun State", gunStateVar);
//        telemetry.addData("shootervelo (Ticks/s)", "Actual: %.0f | Target: %.0f", currentVelo, lastCommandedVelo);
//        telemetry.addData("Shooter Speed (Est RPM)", "Actual: %.0f RPM | Target: %.0f RPM", currentRPM, targetRPM);
//        if (gunStateVar == gunSTATE.DISTANCE_BASED) {
//            telemetry.addData("PowerByDist (Dist / Ang)", "%.1f in | %.1f deg", targetDistance, targetEntryAngle);
//            telemetry.addData("Factor Breakdown", "Total: %.2f (Dist: %.2f + AngBoost: %.2f)",
//                    lastTotalFactor, lastDistanceFactor, lastAngleBoost);
//        }
//    }
//
//    class MotorAction implements Action {
//        List<Runnable> funcs;
//        private final PowerSUB powersub;
//
//        public MotorAction(PowerSUB powersub, List<Runnable> funcs) {
//            this.funcs = funcs;
//            this.powersub = powersub;
//        }
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//            for (Runnable func : funcs) {
//                func.run();
//            }
//            powersub.update();
//            return false;
//        }
//    }
//
//    public Action gunAction(List<Runnable> funcs) {
//        return new MotorAction(this, funcs);
//    }
//}
////package org.firstinspires.ftc.teamcode.SUBS;
////
////import androidx.annotation.NonNull;
////
////import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
////import com.acmerobotics.roadrunner.Action;
////import com.qualcomm.robotcore.hardware.DcMotor;
////import com.qualcomm.robotcore.hardware.DcMotorEx;
////import com.qualcomm.robotcore.hardware.DcMotorSimple;
////import com.qualcomm.robotcore.hardware.HardwareMap;
////import com.qualcomm.robotcore.hardware.PIDFCoefficients;
////
////import org.firstinspires.ftc.robotcore.external.Telemetry;
////import org.firstinspires.ftc.teamcode.UTILITIES.FlyUTIL;
////
////import java.util.List;
////
////public class PowerSUB {
////    private DcMotor intakeReg;
////    private DcMotor intakeLock;
////    private DcMotorEx shooter;
////    // 1. Add these two fields near the top of PowerSUB:
////    private double targetDistance = 0.0;
////    private double targetEntryAngle = 0.0;
////
////    // 2. Update setPowerByDistance to accept both distance and entry angle:
////
////
////
////    public enum gunSTATE {ON, OFF, EXTRA, LITTLE, EXTRALITTLE,DISTANCE_BASED, IDLE}
////
////    //!help
////    private PowerSUB.gunSTATE gunStateVar = PowerSUB.gunSTATE.IDLE;
////
////    public void power() {
////        gunStateVar = gunSTATE.ON;
////    }
////
////    public void setPowerByDistance(double distanceInches, double entryAngleDegrees) {
////        gunStateVar = gunSTATE.DISTANCE_BASED;
////        this.targetDistance = distanceInches;
////        this.targetEntryAngle = Math.abs(entryAngleDegrees);
////    }
////
////    public void littlepower() {
////        gunStateVar = gunSTATE.LITTLE;
////    }
////
////    public void extralittle() {
////        gunStateVar = gunSTATE.EXTRALITTLE;
////    }
////
////    public void gunoff() {
////        gunStateVar = gunSTATE.OFF;
////    }
////
////    public void extrapower() {
////        gunStateVar = gunSTATE.EXTRA;
////    }
////
////    public void gunidle() {
////        gunStateVar = gunSTATE.IDLE;
////    }
////
////    public enum intakeSTATE {FRONTON, OFF, ALLON, REVERSE, IDLE}
////
////    private PowerSUB.intakeSTATE intakeStateVar = PowerSUB.intakeSTATE.IDLE;
////
////    public void fronton() {
////        intakeStateVar = intakeSTATE.FRONTON;
////    }
////
////    public void allon() {
////        intakeStateVar = intakeSTATE.ALLON;
////    }
////    //p
////
////    public void intakeoff() {
////        intakeStateVar = intakeSTATE.OFF;
////    }
////
////    public void intakeidle() {
////        intakeStateVar = intakeSTATE.IDLE;
////    }
////
////    public void intakereverse() {
////        intakeStateVar = intakeSTATE.REVERSE;
////    }
////
////
////    //this is where you put all enums and variables
////    public PowerSUB(HardwareMap hwMap) {
////        shooter = hwMap.get(DcMotorEx.class, "shooter");
////        intakeReg = hwMap.get(DcMotor.class, "intakeReg");
////        intakeLock = hwMap.get(DcMotor.class, "intakeLock");
////        intakeReg.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        intakeLock.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        intakeLock.setDirection(DcMotorSimple.Direction.REVERSE);
////        intakeReg.setDirection(DcMotorSimple.Direction.REVERSE);
////        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
////        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(FlyUTIL.p, 0, 0, FlyUTIL.f);
////        shooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
////
////    }
////
////    public void update() {
////        // this is where you put your state machines and all power functions (call this in our main code)
////        switch (intakeStateVar) {
////            case ALLON:
////                intakeLock.setPower(1);
////                intakeReg.setPower(1);
////
////
////                break;
////            case FRONTON:
////                intakeReg.setPower(1);
////                break;
////
////            case OFF:
////                intakeReg.setPower(0);
////                intakeLock.setPower(0);
////                break;
////            case REVERSE:
////                intakeReg.setPower(-1);
////                intakeLock.setPower(-1);
////                break;
////            case IDLE:
////                intakeLock.setPower(0);
////                intakeReg.setPower(0);
////
////                break;
////        }
////
////        switch (gunStateVar) {
////            case ON:
////                shooter.setVelocity(FlyUTIL.highvelo);
////
////
////                break;
////            case DISTANCE_BASED:
////                double minDistance = 80.0;      // Inches (closest range)
////                double maxDistance = 146.0;     // Inches (farthest range)
////                double minFactor = 0.73;        // 60% velocity at 85 in
////                double maxFactor = 1.18;        // 75% velocity at 112 in
////                double maxExpectedAngle = 45.0; // Degrees
////                double maxAngleBoost = 0.06;    // +12% velocity at 45 deg entry angle
////
////                // 1. Base distance factor (85 in to 112 in)
////                double clampedDist = Math.max(minDistance, Math.min(targetDistance, maxDistance));
////                double distanceFactor = minFactor + (clampedDist - minDistance) / (maxDistance - minDistance) * (maxFactor - minFactor);
////
////                // 2. Backspin compensation boost for angled shots
////                double clampedAngle = Math.min(targetEntryAngle, maxExpectedAngle);
////                double angleBoost = (clampedAngle / maxExpectedAngle) * maxAngleBoost;
////
////                // 3. Apply totalFactor (distanceFactor + angleBoost) to the motors
////                double totalFactor = Math.min(1.0, distanceFactor + angleBoost);
////                double targetVelo = totalFactor * FlyUTIL.highvelo;
////
////                shooter.setVelocity(targetVelo);
////                break;
////            case OFF:
////                shooter.setVelocity(0.0);
////
////                break;
////            case LITTLE:
////                shooter.setVelocity(0.44 * FlyUTIL.highvelo);
////                break;
////            case EXTRALITTLE:
////                shooter.setVelocity(0.42 * FlyUTIL.highvelo);
////                break;//
////
////            case EXTRA:
////
////                shooter.setVelocity(0.90 * FlyUTIL.highvelo);
////                break;
////            case IDLE:
////
////                shooter.setVelocity(0.0 * FlyUTIL.highvelo);
////                break;
////        }
////    }
////
////    // this is where you put your update functions to switch between states
////
////    public void telemetry(Telemetry telemetry) {
////        double currentVeloL = shooter.getVelocity();
////        telemetry.addData("shootervelo", currentVeloL);
////
////    }
////    // add telemetry data here
////
////
////    class MotorAction implements Action {
////        List<Runnable> funcs;
////        private PowerSUB powersub;
////
////        public MotorAction(PowerSUB powersub, List<Runnable> funcs) {
////            this.funcs = funcs;
////            this.powersub = powersub;
////        }//m
////
////
////        @Override
////        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
////            for (Runnable func : funcs) {
////                func.run();
////            }
////            powersub.update();// removes the need for the update to be run after simply updating a claw
////
////            return false;
////        }
////
////    }
////
////    public Action gunAction(List<Runnable> funcs) {
////        return new MotorAction(this, funcs);
////    }
////}