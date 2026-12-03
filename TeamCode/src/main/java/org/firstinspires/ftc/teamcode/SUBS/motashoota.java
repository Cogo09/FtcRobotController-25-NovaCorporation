package org.firstinspires.ftc.teamcode.SUBS;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class motashoota {
    public DcMotorEx turretMotor = null;

    // =========================================================================
    // 1. MOTOR & ENCODER POLARITY SETTINGS (Tune in FTC Dashboard)
    // =========================================================================
    public static String TURRET_MOTOR_NAME = "turretMotor";

    // IMPORTANT: If the turret runs away and Err climbs infinitely, flip MOTOR_POWER_SIGN between 1 and -1!
    // Unlike REVERSE_TURRET_MOTOR, this flips ONLY the motor voltage without flipping the encoder ticks.
    public static int MOTOR_POWER_SIGN = -1;

    // Flips BOTH motor and encoder together (use this only if "Left" and "Right" presets are swapped)
    public static boolean REVERSE_TURRET_MOTOR = false;

    public static double MOTOR_TICKS_PER_REV = 384.5;
    public static double EXTERNAL_GEAR_RATIO = 3.4;
    public static double TURRET_START_POS = 0.0;

    public static double MIN_TURRET_DEG = 0.0;
    public static double MAX_TURRET_DEG = 425.0;
    public static double HARD_CUTOFF_MARGIN_DEG = 15.0; // Emergency stop margin past min/max limits

    // =========================================================================
    // 2. SAFE STARTING PID GAINS (Edit live in FTC Dashboard -> motashoota)
    // =========================================================================
    public static double MANUAL_TEST_POWER = 0.0;

    public static double kP = 0.045;             // Start low to prevent violent overshoot
    public static double kI = 0.000;             // Keep at 0.0 until kP and kD are tuned
    public static double kD = 0.000;             // Raise to 0.0010 - 0.0020 once kP works
    public static double kS = 0.03;             // Reduced from 0.12 so turret doesn't launch past target
    public static double MAX_INTEGRAL_DEG = 10.0;
    public static double MAX_TURRET_POWER = 0.35;// Capped at 35% power during tuning for safety
    public static double DEADBAND_DEG = 1.0;     // 1.0 deg deadband prevents hunting/overshoot at target

    private boolean isLocked = true;
    private boolean emergencyTripped = false;
    private double targetPositionDeg = 180.0;
    private double integralSumDegSec = 0.0;
    private long lastUpdateTimeNs = 0;
    private double lastCommandedPower = 0.0;
    private double lastErrorDeg = 0.0;
    private double lastVelocityDegPerSec = 0.0;

    public void init(HardwareMap hwMap) {
        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);

        turretMotor.setDirection(REVERSE_TURRET_MOTOR
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        targetPositionDeg = TURRET_START_POS;
        integralSumDegSec = 0.0;
        isLocked = true;
        emergencyTripped = false;
        lastUpdateTimeNs = System.nanoTime();
    }

    public double getTicksPerDegree() {
        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
    }

    private int degToMotorTicks(double posDeg) {
        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
    }

    public double getcurrentPosition() {
        if (turretMotor == null) return TURRET_START_POS;
        double ticksPerDeg = getTicksPerDegree();
        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
    }

    public double getCurrentVelocityDegPerSec() {
        if (turretMotor == null) return 0.0;
        double ticksPerDeg = getTicksPerDegree();
        if (Math.abs(ticksPerDeg) < 0.0001) return 0.0;
        return turretMotor.getVelocity() / ticksPerDeg;
    }

    public void shootlock(double targetPos) {
        if (Double.isNaN(targetPos) || Double.isInfinite(targetPos)) return;
        targetPositionDeg = Range.clip(targetPos, MIN_TURRET_DEG, MAX_TURRET_DEG);
        isLocked = true;
    }

    public void shootunlock() {
        isLocked = false;
        emergencyTripped = false;
        integralSumDegSec = 0.0;
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
        lastCommandedPower = 0.0;
    }

    public void update() {
        if (turretMotor == null) return;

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

        double currentPosDeg = getcurrentPosition();
        double errorDeg = targetPositionDeg - currentPosDeg;
        lastErrorDeg = errorDeg;

        // Emergency Runaway Cutoff: kills power if encoder travels past safe cable bounds
        if (currentPosDeg < (MIN_TURRET_DEG - HARD_CUTOFF_MARGIN_DEG)
                || currentPosDeg > (MAX_TURRET_DEG + HARD_CUTOFF_MARGIN_DEG)) {
            emergencyTripped = true;
            lastCommandedPower = 0.0;
            turretMotor.setPower(0.0);
            return;
        }
        emergencyTripped = false;

        long nowNs = System.nanoTime();
        double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
        lastUpdateTimeNs = nowNs;
        if (dtSec <= 0.0001 || dtSec > 0.5) {
            dtSec = 0.02;
        }

        double velocityDegPerSec = getCurrentVelocityDegPerSec();
        lastVelocityDegPerSec = velocityDegPerSec;

        if (Math.abs(errorDeg) <= DEADBAND_DEG) {
            integralSumDegSec = 0.0;
            lastCommandedPower = 0.0;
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

            double pidOutput = Range.clip(pTerm + iTerm + dTerm + sTerm, -MAX_TURRET_POWER, MAX_TURRET_POWER);
            lastCommandedPower = pidOutput * powerSign;
        }

        turretMotor.setPower(lastCommandedPower);
    }

    public void telemetry(Telemetry telemetry) {
        if (turretMotor == null) {
            telemetry.addData("Turret Motor", "NOT INITIALIZED");
            return;
        }
        telemetry.addLine("=== TURRET MOTOR TELEMETRY ===");
        if (emergencyTripped) {
            telemetry.addData("EMERGENCY CUTOFF", "TRIPPED! Flip MOTOR_POWER_SIGN (1 or -1) & re-init!");
        }
        telemetry.addData("Motor Power Sign", "%d (Port %d)", MOTOR_POWER_SIGN, turretMotor.getPortNumber());
        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f | Err: %.1f",
                getcurrentPosition(), targetPositionDeg, lastErrorDeg);
        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
                turretMotor.getCurrentPosition(),
                degToMotorTicks(targetPositionDeg));
        telemetry.addData("Turret Motor Power", "%.2f (Vel: %.1f deg/s)",
                lastCommandedPower, lastVelocityDegPerSec);
    }
}