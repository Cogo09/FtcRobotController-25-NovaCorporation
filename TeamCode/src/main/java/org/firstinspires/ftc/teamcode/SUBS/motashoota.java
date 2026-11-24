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
    // 1. MOTOR & GEAR RATIO SETTINGS (Tune in FTC Dashboard)
    // =========================================================================
    public static String TURRET_MOTOR_NAME = "turretMotor";
    public static boolean REVERSE_TURRET_MOTOR = false; // Flip true if turret spins opposite of encoder/target

    // Motor encoder ticks per 1 output shaft revolution:
    // goBILDA 5203 312 RPM (19.2:1) = 537.7 | 435 RPM (13.7:1) = 384.5 | 117 RPM (50.9:1) = 1425.1
    public static double MOTOR_TICKS_PER_REV = 537.7;

    // External Turret Gear Ratio = (Turret Ring Teeth) / (Motor Pinion Teeth)
    // Example: 120-tooth turret gear driven by a 24-tooth motor gear = 120.0 / 24.0 = 5.0
    public static double EXTERNAL_GEAR_RATIO = 1.0;

    // Position value assigned to the turret when you press INIT (180.0 = straight forward)
    public static double TURRET_START_POS = 180.0;

    // =========================================================================
    // 2. TURRET PID & POWER LIMITS
    // =========================================================================
    public static boolean USE_CUSTOM_PD = true; // True = smooth custom PD loop; False = built-in RUN_TO_POSITION
    public static double kP = 0.035;            // Proportional gain (power per degree of error)
    public static double kD = 0.0015;           // Derivative gain (dampens overshoot/oscillation)
    public static double MAX_TURRET_POWER = 0.75;
    public static double DEADBAND_DEG = 0.5;

    private boolean isLocked = false;
    private double targetPositionDeg = 180.0;
    private double lastErrorDeg = 0.0;
    private long lastUpdateTimeNs = 0;
    private double lastCommandedPower = 0.0;

    public void init(HardwareMap hwMap) {
        turretMotor = hwMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);

        turretMotor.setDirection(REVERSE_TURRET_MOTOR
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Zero the encoder at the physical starting position (point turret forward before INIT!)
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        targetPositionDeg = TURRET_START_POS;
        isLocked = true;
        lastUpdateTimeNs = System.nanoTime();
    }

    // Calculates how many motor encoder ticks equal 1.0 degree of turret rotation
    public double getTicksPerDegree() {
        return (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / 360.0;
    }

    // Converts a turret position (e.g., 90, 180, 280, 350) into raw motor encoder ticks
    private int degToMotorTicks(double posDeg) {
        return (int) Math.round((posDeg - TURRET_START_POS) * getTicksPerDegree());
    }

    // Returns current turret angle in the same 0-360 scale your HARDWARECONFIG already expects
    public double getcurrentPosition() {
        if (turretMotor == null) return TURRET_START_POS;
        double ticksPerDeg = getTicksPerDegree();
        if (Math.abs(ticksPerDeg) < 0.0001) return TURRET_START_POS;
        return TURRET_START_POS + (turretMotor.getCurrentPosition() / ticksPerDeg);
    }

    // Commands the turret to hold a target angle (in degrees/turret units)
    public void shootlock(double targetPos) {
        targetPositionDeg = targetPos;
        isLocked = true;
    }

    // Releases active PID lock so the turret can coast or reset before a new command
    public void shootunlock() {
        isLocked = false;
        if (turretMotor != null && USE_CUSTOM_PD) {
            turretMotor.setPower(0.0);
        }
        lastCommandedPower = 0.0;
    }

    // Called once every loop at the bottom of HARDWARECONFIG.dobulk()
    public void update() {
        if (turretMotor == null) return;

        if (!isLocked) {
            turretMotor.setPower(0.0);
            lastCommandedPower = 0.0;
            return;
        }

        if (USE_CUSTOM_PD) {
            if (turretMotor.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
                turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            double currentPosDeg = getcurrentPosition();
            double errorDeg = targetPositionDeg - currentPosDeg;

            long nowNs = System.nanoTime();
            double dtSec = (nowNs - lastUpdateTimeNs) / 1e9;
            lastUpdateTimeNs = nowNs;
            if (dtSec <= 0.0001 || dtSec > 0.5) {
                dtSec = 0.02;
            }

            double derivative = (errorDeg - lastErrorDeg) / dtSec;
            lastErrorDeg = errorDeg;

            if (Math.abs(errorDeg) <= DEADBAND_DEG) {
                lastCommandedPower = 0.0;
            } else {
                double rawPower = (errorDeg * kP) + (derivative * kD);
                lastCommandedPower = Range.clip(rawPower, -MAX_TURRET_POWER, MAX_TURRET_POWER);
            }

            turretMotor.setPower(lastCommandedPower);
        } else {
            // Built-in Hub Firmware RUN_TO_POSITION fallback
            int targetTicks = degToMotorTicks(targetPositionDeg);
            turretMotor.setTargetPosition(targetTicks);
            if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            turretMotor.setPower(MAX_TURRET_POWER);
            lastCommandedPower = MAX_TURRET_POWER;
        }
    }

    public void telemetry(Telemetry telemetry) {
        if (turretMotor == null) {
            telemetry.addData("Turret Motor", "NOT INITIALIZED");
            return;
        }
        telemetry.addLine("=== TURRET MOTOR TELEMETRY ===");
        telemetry.addData("Turret Locked", isLocked);
        telemetry.addData("Turret Pos (Deg)", "Actual: %.1f | Target: %.1f", getcurrentPosition(), targetPositionDeg);
        telemetry.addData("Turret Encoder (Ticks)", "Actual: %d | Target: %d",
                turretMotor.getCurrentPosition(),
                degToMotorTicks(targetPositionDeg));
        telemetry.addData("Turret Motor Power", "%.2f (Ticks/Deg: %.2f)", lastCommandedPower, getTicksPerDegree());
    }
}