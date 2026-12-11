package org.firstinspires.ftc.teamcode.HARDWARES;

import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
import static org.firstinspires.ftc.teamcode.HARDWARES.UPPERPOWERFILE.upperpowerbound;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
import org.firstinspires.ftc.teamcode.SUBS.Servosub;
import org.firstinspires.ftc.teamcode.SUBS.motashoota;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;

import java.util.List;

@Config
public class HARDWARECONFIG {
    // Blackboard keys for carrying pose, Hive anchor, and turret angle from Auto to TeleOp
    public static String currentpose = "currentpose";
    public static String currentTurretPosKey = "currentTurretPos";
    public static String anchoredHiveXKey = "anchoredHiveCenterX";
    public static String anchoredHiveYKey = "anchoredHiveCenterY";

    LLcluster cluster = new LLcluster();
    boolean slowmode = false;
    Telemetry telemetry = null;
    LinearOpMode opMode = null;
    public motashoota shootersub = null;
    public PowerSUB powersub = null;
    public Servosub servos = null;
    DcMotor frontLeftMotor = null;
    DcMotor backLeftMotor = null;
    DcMotor frontRightMotor = null;
    DcMotor backRightMotor = null;
    public GoBildaPinpointDriver pinpoint = null;

    public boolean isRedAlliance = true; // Default to Red
    private boolean allianceButtonPreviouslyPressed = false;

    public LLResult limelightResult = null;

    double heading = 0;
    double distance = 0;
    Pose2d startPose = null;
    private IMU imu = null;
    MecanumDrive drive = null;
    FtcDashboard dash = null;
    double x = 0;
    double y = 0;
    double indicator = 0;
    public boolean aimbot = false;

    double color = 0;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private InitMovementController imc = null;

    ElapsedTime elapsedTime = null;

    // =========================================================================
    // 1. GOBILDA PINPOINT V2 CONFIGURATION (Editable in FTC Dashboard)
    // =========================================================================
    public static String PINPOINT_DEVICE_NAME = "imu";
    public static boolean CONFIGURE_PINPOINT_IN_CODE = false;
    public static double PINPOINT_X_OFFSET_MM = -84.0;  // Forward pod sideways offset in mm
    public static double PINPOINT_Y_OFFSET_MM = -168.0; // Strafe pod forward/back offset in mm

    // =========================================================================
    // 2. TURRET FORWARD, RESTRICTED ZONE & AUTO-SCAN VARIABLES
    // =========================================================================
    // Forward is exactly 45.0 deg. Safe arc is [-110.0, 195.0] (305 deg);
    // everything outside [-110.0, 195.0] is the restricted zone.
    public static double TURRET_MIN_POS = -110.0;       // Lower safe limit (negative)
    public static double TURRET_MAX_POS = 195.0;        // Upper safe limit (positive)
    public static double TURRET_FULL_ROTATION = 360.0;  // 360 deg per full turret revolution
    public static double TURRET_FORWARD_POS = 45.0;     // Straight forward over robot front bumper
    public static double TURRET_TICKS_PER_DEG = 1.0;    // 1.0 because motashoota outputs true degrees
    public static int TURRET_SIGN = -1;                 // Flip between -1 and 1 if blind/odometry turns opposite
    public static double TURRET_TRIM_DEG = 0.0;         // Fine left/right aiming trim in degrees

    // Auto-Scan settings (sweeps safely inside [-110, 195] when starting blind without an Auto pose)
    public static boolean ENABLE_AUTO_SCAN_FOR_TAG = true;
    public static double SCAN_SPEED_DEG_PER_SEC = 85.0; // Smooth sweep speed while searching for tags
    public static double SCAN_EDGE_MARGIN_DEG = 10.0;   // Stops 10 deg shy of -110 and 195 limits

    // =========================================================================
    // 3. BIOBUZZ 144" x 144" FIELD, CAMERA RELOCALIZATION & UNDER-HIVE 180-FLIP
    // =========================================================================
    public static double FIELD_HALF_SIZE_IN = 72.0;          // 144" x 144" FTC field -> [-72, +72] in
    public static double ROBOT_HALF_SIZE_IN = 9.0;           // 18" max starting robot -> center stays in [-63, +63]
    // Set true ONLY if Pinpoint (0, 0) is strictly initialized to exact field center in Auto/TeleOp
    public static boolean PINPOINT_ZEROED_AT_FIELD_CENTER = false;
    public static double HIVE_ANCHOR_MAX_X_IN = 12.0;        // Tight X anchor guard when zeroed at field center
    public static double HIVE_ANCHOR_MAX_Y_IN = 26.0;        // Allows Red/Blue Hive lateral offset inside 49.46" frame
    public static double MAX_VALID_CAM_PHYS_DIST_IN = 115.0; // Rejects impossible tag spikes wider than field diagonal

    public static boolean IS_CAMERA_ON_TURRET = true;        // True = Limelight spins with turret; False = bolted to chassis
    public static double CAMERA_YAW_OFFSET_DEG = 0.0;        // Static camera mount angle relative to front (0=front, 180=back)
    public static double CAMERA_FORWARD_OFFSET_IN = 7.0;     // Inches camera sits in front (+) or behind (-) robot center
    public static double CAMERA_LATERAL_OFFSET_IN = 5.0;     // Inches camera sits left (+) or right (-) of robot center
    public static double RELOCALIZE_ALPHA = 0.35;            // Smoothly blends camera position into Hive anchor

    // Cell opening center is ~15.4" from pivot (18.8"/2 + 12"/2); frame base half-depth is 19.48"
    public static double HIVE_FACE_OFFSET_IN = 16.0;
    public static double UNDER_HIVE_HYSTERESIS_IN = 2.0;     // Inches past Hive center X before triggering 180-deg flip

    // Synced with PowerSUB.MIN_DISTANCE (104.0) to PowerSUB.MAX_DISTANCE (122.0):
    // 20" physical (close) -> 104.0 | 47" physical (mid) -> 113.0 | 74" physical (far corner) -> 122.0
    public static double POWER_MIN_LL_DIST = 104.0;
    public static double POWER_MAX_LL_DIST = 122.0;
    public static double HOOD_SWITCH_DIST = 113.0;           // Midpoint between 104 and 122 for setVertMID / setVertBOTTOM
    public static double LL_AT_FACE_IN = 104.0;              // Limelight reading at closest shot (20" from Cell)
    public static double PHYS_AT_FACE_IN = 20.0;             // Physical floor inches from Cell at LL_AT_FACE_IN
    public static double LL_TO_PHYS_SLOPE = 3.0;             // (74" - 20") / (122 - 104) = 3.0 phys in per LL unit

    private TurretTrackAction parallelTurretAction = null;

    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
        powersub = new PowerSUB(hwmap);
        shootersub = new motashoota();

        // In TeleOp, inherit the exact turret angle from Autonomous if saved in blackboard
        if (!auto && blackboard.containsKey(currentTurretPosKey)
                && blackboard.get(currentTurretPosKey) instanceof Number) {
            double savedTurretDeg = ((Number) blackboard.get(currentTurretPosKey)).doubleValue();
            shootersub.init(hwmap, savedTurretDeg);
        } else {
            shootersub.init(hwmap); // Auto or fresh TeleOp assumes turret starts at TURRET_START_POS (45.0 deg)
        }

        initrobot(hwmap, om, auto);
    }

    Action t = null;

    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
        opMode = om;
        telemetry = om.telemetry;
        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
        backRightMotor = hwmap.dcMotor.get("backRightMotor");

        dash = FtcDashboard.getInstance();

        boolean hasSavedAutoPose = (!auto && blackboard.containsKey(currentpose)
                && blackboard.get(currentpose) instanceof Pose2d);
        Pose2d initialPose = hasSavedAutoPose
                ? (Pose2d) blackboard.get(currentpose)
                : new Pose2d(-48, 0, 0);

        // 1. Initialize RoadRunner MecanumDrive first
        drive = new MecanumDrive(hwmap, initialPose);

        // 2. Connect to goBILDA Pinpoint v2 (tries PINPOINT_DEVICE_NAME, then "pinpoint", then any Pinpoint on bus)
        try {
            pinpoint = hwmap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
        } catch (Exception e1) {
            try {
                pinpoint = hwmap.get(GoBildaPinpointDriver.class, "pinpoint");
            } catch (Exception e2) {
                List<GoBildaPinpointDriver> allPinpoints = hwmap.getAll(GoBildaPinpointDriver.class);
                pinpoint = allPinpoints.isEmpty() ? null : allPinpoints.get(0);
            }
        }

        if (pinpoint != null) {
            try {
                if (CONFIGURE_PINPOINT_IN_CODE) {
                    pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
                    pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                    pinpoint.setEncoderDirections(
                            GoBildaPinpointDriver.EncoderDirection.FORWARD,
                            GoBildaPinpointDriver.EncoderDirection.FORWARD
                    );
                }
                pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        initialPose.position.x,
                        initialPose.position.y,
                        AngleUnit.RADIANS,
                        initialPose.heading.toDouble()
                ));
                pinpoint.update();
            } catch (Exception ignored) {
            }
        }

        parallelTurretAction = new TurretTrackAction(drive, initialPose);

        // If TeleOp inherited a real field pose from Autonomous, trust it immediately instead of scanning
        if (hasSavedAutoPose) {
            parallelTurretAction.hasRelocalizedOnce = true;
            if (blackboard.get(anchoredHiveXKey) instanceof Number
                    && blackboard.get(anchoredHiveYKey) instanceof Number) {
                parallelTurretAction.anchoredHiveCenterX = ((Number) blackboard.get(anchoredHiveXKey)).doubleValue();
                parallelTurretAction.anchoredHiveCenterY = ((Number) blackboard.get(anchoredHiveYKey)).doubleValue();
            } else {
                parallelTurretAction.anchoredHiveCenterX = 0.0;
                parallelTurretAction.anchoredHiveCenterY = 0.0;
            }
            parallelTurretAction.debugStatus = "INHERITED AUTO POSE (READY)";
        }

        // 3. Set drivetrain directions after MecanumDrive
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        cluster.init(hwmap);
        cluster.sendToDash();

        elapsedTime = new ElapsedTime();
    }

    /**
     * Call this inside your Autonomous loop so TeleOp starts with the exact Pinpoint pose,
     * Hive anchor, and turret angle even if the 30-second Auto timer ends mid-motion.
     */
    public void saveStateForTeleOp() {
        if (parallelTurretAction != null) {
            blackboard.put(currentpose, new Pose2d(
                    parallelTurretAction.robotX,
                    parallelTurretAction.robotY,
                    Math.toRadians(parallelTurretAction.robotHeadingDeg)
            ));
            if (parallelTurretAction.hasRelocalizedOnce) {
                blackboard.put(anchoredHiveXKey, parallelTurretAction.anchoredHiveCenterX);
                blackboard.put(anchoredHiveYKey, parallelTurretAction.anchoredHiveCenterY);
            }
        }
        if (shootersub != null) {
            blackboard.put(currentTurretPosKey, shootersub.getcurrentPosition());
        }
    }

    Action runningaction = null;

    public double getrange() {
        return cluster.getDistance();
    }

    public void sendDashboardPacket() {
        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Limelight Distance (in)", cluster.getDistance());
        packet.put("Limelight Bearing (deg)", cluster.getBearing());
        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
        if (parallelTurretAction != null) {
            packet.put("Pinpoint X (in)", parallelTurretAction.robotX);
            packet.put("Pinpoint Y (in)", parallelTurretAction.robotY);
            packet.put("Pinpoint Heading (deg)", parallelTurretAction.robotHeadingDeg);
            packet.put("Turret Target", parallelTurretAction.debugSafeTarget);
            packet.put("Active Shoot Dist (LL Scale)", parallelTurretAction.activeShootDist);
        }

        dash.sendTelemetryPacket(packet);
    }

    public void buildtelemetry() {
        telemetry.addData("slowmode", slowmode);
        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
        telemetry.addData("Pinpoint Connected", (pinpoint != null) ? "YES" : "FALLBACK (drive.localizer)");
        telemetry.addData("Aimbot", aimbot ? "ACTIVE (CAM + SCAN + ODOM 180)" : "OFF (Press D-Pad Up)");

        if (parallelTurretAction != null) {
            telemetry.addLine("=== BIOBUZZ TURRET TRACKER & UNDER-HIVE 180 FLIP ===");
            telemetry.addData("Tracker State", parallelTurretAction.debugStatus);
            telemetry.addData("Pinpoint Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
                    parallelTurretAction.robotX,
                    parallelTurretAction.robotY,
                    parallelTurretAction.robotHeadingDeg);
            telemetry.addData("Hive Center Anchor (X, Y)", "(%.1f in, %.1f in) | Crossed Under: %s",
                    parallelTurretAction.anchoredHiveCenterX,
                    parallelTurretAction.anchoredHiveCenterY,
                    parallelTurretAction.crossedUnderHive ? "YES (180 FLIPPED TO OPPOSITE)" : "NO");
            telemetry.addData("Target Hive Face", parallelTurretAction.targetingEastFace
                    ? "EAST FACE (+" + HIVE_FACE_OFFSET_IN + ", 0)"
                    : "WEST FACE (-" + HIVE_FACE_OFFSET_IN + ", 0)");
            telemetry.addData("Desired Turret Angle", "%.1f deg", parallelTurretAction.debugDesiredTurretDeg);
            telemetry.addData("Turret Actual -> Safe Target", "%.1f -> %.1f (Raw: %.1f)",
                    shootersub.getcurrentPosition(),
                    parallelTurretAction.debugSafeTarget,
                    parallelTurretAction.debugRawTarget);
            telemetry.addData("PowerByDist Input (Dist / Angle)", "%.1f in (%s) | %.1f deg",
                    parallelTurretAction.activeShootDist,
                    parallelTurretAction.usingLiveCameraDist ? "LIVE CAM" : "ODOM",
                    parallelTurretAction.activeEntryAngleDeg);
        }

        cluster.telemetry(telemetry);
        shootersub.telemetry(telemetry);
        powersub.telemetry(telemetry);

        telemetry.update();
    }

    boolean touchpadwpressed = false;

    public void dobulk() {
        imc.checkHasMovedOnInit();
        cluster.update();

        // Always update Pinpoint odometry, feed PowerSUB velocity, and sync motashoota every cycle
        if (parallelTurretAction != null) {
            parallelTurretAction.updateOdometryAndRelocalize();
        }

        double y = -opMode.gamepad1.left_stick_y;
        double x = opMode.gamepad1.left_stick_x * 1.1;
        double rx = opMode.gamepad1.right_stick_x;
        boolean touchpadpressed = opMode.gamepad1.touchpad;
        if (touchpadpressed && !touchpadwpressed) {
            slowmode = !slowmode;
        }
        touchpadwpressed = touchpadpressed;
        double slowmodemultiplier = 0.5;

        // 1. Alliance Toggle Button (Gamepad 2 Right Stick Click)
        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
            isRedAlliance = !isRedAlliance;
            if (parallelTurretAction != null) {
                parallelTurretAction.resetAnchor();
            }
            if (shootersub != null) {
                shootersub.resetOdometryAnchor();
            }
        }
        allianceButtonPreviouslyPressed = allianceButtonPressed;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double multiplier = 1;
        if (slowmode) {
            multiplier = slowmodemultiplier;
        }
        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
        double backRightPower = ((y + x - rx) / denominator) * multiplier;

        // Flywheel Trigger Control:
        // Uses setPowerByDistance whenever aimbot is active OR the camera sees an alliance tag
        if (opMode.gamepad2.right_trigger > 0) {
            if (parallelTurretAction != null && (aimbot || cluster.isAllianceTagDetected(isRedAlliance))) {
                parallelTurretAction.updateShootingDistanceAndHood();
                powersub.setPowerByDistance(
                        parallelTurretAction.activeShootDist,
                        parallelTurretAction.activeEntryAngleDeg
                );
            } else {
                powersub.extrapower();
            }
        } else if (opMode.gamepad2.left_trigger > 0) {
            powersub.power();
        } else {
            powersub.gunidle();
        }

        if (opMode.gamepad1.left_trigger > 0) {
            servos.setRampUP();
        }
        if (opMode.gamepad1.right_trigger > 0) {
            servos.setRampDOWN();
        }
        if (opMode.gamepad2.right_bumper) {
            powersub.allon();
        } else if (opMode.gamepad1.right_bumper) {
            powersub.fronton();
        } else if (opMode.gamepad1.left_bumper) {
            powersub.intakereverse();
        } else if (opMode.gamepad2.left_bumper) {
            powersub.intakereverse();
        } else {
            powersub.intakeidle();
        }

        // Manual Turret Presets (updated for Forward = 45.0 inside [-110.0, 195.0])
        if (opMode.gamepad2.dpad_left) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(TURRET_FORWARD_POS);          // 45.0 deg (Straight Forward)
        }
        if (opMode.gamepad2.dpad_down) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(TURRET_FORWARD_POS + 90.0);   // 135.0 deg (90 deg Left/Right)
        }
        if (opMode.gamepad2.a) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(TURRET_FORWARD_POS - 90.0);   // -45.0 deg (90 deg Opposite Side)
        }
        if (opMode.gamepad2.dpad_right) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(TURRET_MAX_POS);              // 195.0 deg (Upper Safe Edge)
        }
        if (opMode.gamepad2.x) {
            servos.setVertBOTTOM();
        }
        if (opMode.gamepad2.y) {
            servos.setVertTOP();
        }

        if (opMode.gamepad2.dpad_up) {
            aimbot = true;
        }

        // 2. Execute Hybrid Camera Lock + Auto-Scan + Shoot-on-the-Move + Under-Hive 180-Flip
        if (aimbot && parallelTurretAction != null) {
            parallelTurretAction.aimFromOdometry();
        }

        frontLeftMotor.setPower(frontLeftPower);
        backLeftMotor.setPower(backLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backRightMotor.setPower(backRightPower);

        shootersub.update();
        servos.update();
        powersub.update();
        buildtelemetry();
        sendDashboardPacket();
    }

    public void dobulkalt() {
        imc.checkHasMovedOnInit();
        cluster.update();

        if (parallelTurretAction != null) {
            parallelTurretAction.updateOdometryAndRelocalize();
        }

        double y = -opMode.gamepad1.left_stick_y;
        double x = opMode.gamepad1.left_stick_x * 1.1;
        double rx = opMode.gamepad1.right_stick_x;
        boolean touchpadpressed = opMode.gamepad1.touchpad;
        if (touchpadpressed && !touchpadwpressed) {
            slowmode = !slowmode;
        }
        touchpadwpressed = touchpadpressed;
        double slowmodemultiplier = 0.5;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double multiplier = 1;
        if (slowmode) {
            multiplier = slowmodemultiplier;
        }
        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
        double backRightPower = ((y + x - rx) / denominator) * multiplier;

        if (aimbot && parallelTurretAction != null) {
            parallelTurretAction.aimFromOdometry();
        }

        frontLeftMotor.setPower(frontLeftPower);
        backLeftMotor.setPower(backLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backRightMotor.setPower(backRightPower);

        shootersub.update();
        servos.update();
        powersub.update();
        buildtelemetry();
        sendDashboardPacket();
    }

    public Action Turn(double angle) {
        Scribe.getInstance().logData("here");
        return drive.actionBuilder(drive.localizer.getPose())
                .turnTo(Math.toRadians(angle + 15)).build();
    }

    public void lockit(double angle) {
        TelemetryPacket p = new TelemetryPacket();

        if (angle != 0 && Math.abs(angle) > 20) {
            Action t = Turn(Math.toRadians(angle));

            if (runningaction != null) {
                Actions.runBlocking(runningaction);
                runningaction = null;
            } else {
                runningaction = t;
            }
            dash.sendTelemetryPacket(p);
        }
    }

    /**
     * Hybrid Camera + Auto-Scan + Pinpoint v2 Odometry Turret Tracker (BIOBUZZ 144" x 144" Field):
     * 1. Reads Pinpoint pose and feeds field velocity into PowerSUB for shoot-on-the-move.
     * 2. When the Limelight sees an alliance AprilTag: locks onto the tag with lateral strafe lead,
     *    uses live Limelight distance for PowerSUB (104-122 scale), and anchors the Hive Center
     *    inside 144" x 144" field sanity bounds.
     * 3. If starting blind with no Auto pose or prior tag sighting: sweeps safely inside [-110, 195]
     *    until the Limelight spots a tag, then snaps immediately to camera lock.
     * 4. When blind with a known pose or crossing under the Hive: flips to the opposite Hive face
     *    (+/- HIVE_FACE_OFFSET_IN) when robotX crosses anchoredHiveCenterX, routing along the
     *    shortest safe path outside the restricted zone.
     */
    public class TurretTrackAction implements Action {
        private final MecanumDrive rrDrive;

        public double robotX = -48.0;
        public double robotY = 0.0;
        public double robotHeadingDeg = 0.0;

        private double fallbackOffsetX = 0.0;
        private double fallbackOffsetY = 0.0;

        public boolean hasRelocalizedOnce = false;
        public double anchoredHiveCenterX = 0.0;
        public double anchoredHiveCenterY = 0.0;
        private double initialApproachDirX = -1.0; // -1 = approached from West (-X), +1 = approached from East (+X)
        public boolean crossedUnderHive = false;
        public boolean targetingEastFace = false;

        // Auto-Scan state variables (used when starting blind with no Auto pose)
        private boolean isScanning = false;
        private double scanTargetDeg = 45.0;
        private int scanDirection = 1; // +1 toward MAX (195), -1 toward MIN (-110)
        private long lastScanTimeNs = 0;

        public double lastCamX = 0.0;
        public double lastCamY = 0.0;

        // Live Distance & Entry Angle for PowerSUB.setPowerByDistance()
        public double activeShootDist = 104.0;
        public double activeEntryAngleDeg = 0.0;
        public boolean usingLiveCameraDist = false;

        public String debugStatus = "ODOM ACTIVE (WAITING FOR TAG)";
        public double debugDesiredTurretDeg = 0.0;
        public double debugRawTarget = 45.0;
        public double debugSafeTarget = 45.0;
        public double debugVirtualLLDist = 104.0;
        public double debugEntryAngleDeg = 0.0;

        public TurretTrackAction(MecanumDrive rrDrive) {
            this(rrDrive, new Pose2d(-48, 0, 0));
        }

        public TurretTrackAction(MecanumDrive rrDrive, Pose2d initialPose) {
            this.rrDrive = rrDrive;
            if (initialPose != null) {
                this.robotX = initialPose.position.x;
                this.robotY = initialPose.position.y;
                this.robotHeadingDeg = Math.toDegrees(initialPose.heading.toDouble());
            }
        }

        public void resetAnchor() {
            hasRelocalizedOnce = false;
            crossedUnderHive = false;
            isScanning = false;
            anchoredHiveCenterX = 0.0;
            anchoredHiveCenterY = 0.0;
            debugStatus = "ANCHOR RESET - AUTO-SCAN READY";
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

        // Converts Limelight telemetry distance (104-122 scale) to physical floor inches from Hive Cell
        private double limelightToPhysicalFaceDist(double llDist) {
            return Math.max(12.0, PHYS_AT_FACE_IN + (llDist - LL_AT_FACE_IN) * LL_TO_PHYS_SLOPE);
        }

        // Maps physical floor distance (20" to 74" on a 144"x144" field) to PowerSUB's 104-122 scale
        private double physicalFaceToLimelightDist(double physDist) {
            double llScale = LL_AT_FACE_IN + ((physDist - PHYS_AT_FACE_IN) / LL_TO_PHYS_SLOPE);
            return Math.max(POWER_MIN_LL_DIST, Math.min(POWER_MAX_LL_DIST, llScale));
        }

        /**
         * Routes the turret along the shortest path from its current position to target
         * (or a +/- TURRET_FULL_ROTATION equivalent) inside [lowLimit, highLimit],
         * without ever crossing the restricted zone outside those bounds.
         * Supports negative limits in either TURRET_MIN_POS or TURRET_MAX_POS.
         */
        private double getSafeTurretTarget(double target) {
            double lowLimit = Math.min(TURRET_MIN_POS, TURRET_MAX_POS);
            double highLimit = Math.max(TURRET_MIN_POS, TURRET_MAX_POS);
            double fullRot = (TURRET_FULL_ROTATION > 1.0) ? TURRET_FULL_ROTATION : 360.0;
            double currentPos = (shootersub != null) ? shootersub.getcurrentPosition() : TURRET_FORWARD_POS;

            // 1. Find all coterminal equivalents (target + k * fullRot) inside the safe window
            int kMin = (int) Math.ceil((lowLimit - target) / fullRot - 1e-9);
            int kMax = (int) Math.floor((highLimit - target) / fullRot + 1e-9);

            if (kMin <= kMax) {
                double bestCandidate = target + (kMin * fullRot);
                double bestTravel = Math.abs(bestCandidate - currentPos);

                for (int k = kMin + 1; k <= kMax; k++) {
                    double candidate = target + (k * fullRot);
                    double travel = Math.abs(candidate - currentPos);
                    if (travel < bestTravel) {
                        bestTravel = travel;
                        bestCandidate = candidate;
                    }
                }
                return Math.max(lowLimit, Math.min(bestCandidate, highLimit));
            }

            // 2. Target itself lies inside the restricted zone (no valid wrap exists).
            // Hold safely at whichever boundary edge is angularly closer to the target.
            double distToLow = Math.abs(normalizeByPeriod(target - lowLimit, fullRot));
            double distToHigh = Math.abs(normalizeByPeriod(target - highLimit, fullRot));

            if (Math.abs(distToLow - distToHigh) < 1e-3) {
                return (Math.abs(currentPos - lowLimit) <= Math.abs(currentPos - highLimit))
                        ? lowLimit : highLimit;
            }
            return (distToLow < distToHigh) ? lowLimit : highLimit;
        }

        /**
         * Step 1 (Runs every loop): Reads Pinpoint v2 pose, feeds velocity to PowerSUB
         * for shoot-on-the-move compensation, and synchronizes motashoota.
         */
        public void updateOdometryAndRelocalize() {
            if (pinpoint != null) {
                pinpoint.update();
                Pose2D ppPose = pinpoint.getPosition();
                robotX = ppPose.getX(DistanceUnit.INCH);
                robotY = ppPose.getY(DistanceUnit.INCH);
                robotHeadingDeg = ppPose.getHeading(AngleUnit.DEGREES);

                if (powersub != null) {
                    double activeFaceX = anchoredHiveCenterX
                            + (targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN);
                    double activeFaceY = anchoredHiveCenterY;
                    double dxToFace = activeFaceX - robotX;
                    double dyToFace = activeFaceY - robotY;
                    powersub.updateRobotVelocityFromPinpoint(
                            pinpoint,
                            Math.atan2(dyToFace, dxToFace),
                            Math.hypot(dxToFace, dyToFace)
                    );
                }
            } else if (rrDrive != null) {
                rrDrive.localizer.update();
                Pose2d rrPose = rrDrive.localizer.getPose();
                robotX = rrPose.position.x + fallbackOffsetX;
                robotY = rrPose.position.y + fallbackOffsetY;
                robotHeadingDeg = Math.toDegrees(rrPose.heading.toDouble());
            }

            // Keep motashoota synchronized with the single Pinpoint read
            if (shootersub != null) {
                shootersub.setExternalOdometryPose(robotX, robotY, robotHeadingDeg);
            }
        }

        /**
         * Updates activeShootDist (104-122 scale), activeEntryAngleDeg, and hood servo
         * from live camera (if visible) or Pinpoint odometry (if blind / crossing under Hive).
         */
        public void updateShootingDistanceAndHood() {
            if (cluster.isAllianceTagDetected(isRedAlliance)) {
                double llDist = cluster.getAllianceDistance(isRedAlliance);
                double llEntry = cluster.getAllianceEntryAngle(isRedAlliance);
                if (llDist > 0) {
                    activeShootDist = Math.max(POWER_MIN_LL_DIST, Math.min(POWER_MAX_LL_DIST, llDist));
                    activeEntryAngleDeg = llEntry;
                    usingLiveCameraDist = true;
                }
            } else {
                double faceOffset = targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
                double targetFaceX = anchoredHiveCenterX + faceOffset;
                double targetFaceY = anchoredHiveCenterY;

                double dx = targetFaceX - robotX;
                double dy = targetFaceY - robotY;
                double physDistToFace = Math.hypot(dx, dy);

                activeShootDist = physicalFaceToLimelightDist(physDistToFace);
                activeEntryAngleDeg = Math.toDegrees(Math.atan2(Math.abs(dy), Math.abs(dx)));
                usingLiveCameraDist = false;
            }

            debugVirtualLLDist = activeShootDist;
            debugEntryAngleDeg = activeEntryAngleDeg;

            // Hood transition synced to the 104-122 scale (flips at HOOD_SWITCH_DIST = 113.0)
            if (!opMode.gamepad2.x && !opMode.gamepad2.y) {
                if (activeShootDist < HOOD_SWITCH_DIST) {
                    servos.setVertMID();
                } else {
                    servos.setVertBOTTOM();
                }
            }
        }

        /**
         * Step 2 (Runs when aimbot is true):
         * - Camera visible: locks directly onto AprilTag with strafe lead and anchors Hive Center.
         * - Camera blind & no Auto/prior lock: sweeps safely inside [-110, 195] to find a tag.
         * - Camera blind & known pose: tracks via Pinpoint odometry with under-Hive 180 flip.
         */
        public void aimFromOdometry() {
            double leadDeg = (powersub != null) ? powersub.getTurretLeadAngleDeg() : 0.0;

            if (cluster.isAllianceTagDetected(isRedAlliance)) {
                // =========================================================================
                // A. CAMERA SEES ALLIANCE APRILTAG: Direct Camera Lock + Strafe Lead
                // =========================================================================
                isScanning = false;

                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
                double llDist = cluster.getAllianceDistance(isRedAlliance);
                double currentTurretPos = shootersub.getcurrentPosition();

                // 1. Compute un-leaded angle to real Hive tag (for anchoring) and leaded target (for aiming)
                double baseTurretTarget;
                double baseTurretAngleRelDeg;
                double commandedTurretTarget;

                if (IS_CAMERA_ON_TURRET) {
                    baseTurretTarget = currentTurretPos - (tagBearing * TURRET_TICKS_PER_DEG);
                    baseTurretAngleRelDeg = ((baseTurretTarget - TURRET_FORWARD_POS)
                            / TURRET_TICKS_PER_DEG) * TURRET_SIGN;
                    commandedTurretTarget = baseTurretTarget + (leadDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
                } else {
                    double physDistFromCam = limelightToPhysicalFaceDist(llDist);
                    double camRayRad = Math.toRadians(CAMERA_YAW_OFFSET_DEG + tagBearing);
                    double tagRelTurretX = CAMERA_FORWARD_OFFSET_IN + physDistFromCam * Math.cos(camRayRad);
                    double tagRelTurretY = CAMERA_LATERAL_OFFSET_IN + physDistFromCam * Math.sin(camRayRad);

                    baseTurretAngleRelDeg = normalizeDeg(
                            Math.toDegrees(Math.atan2(tagRelTurretY, tagRelTurretX)) + TURRET_TRIM_DEG
                    );
                    double leadedAngleRelDeg = normalizeDeg(baseTurretAngleRelDeg + leadDeg);
                    commandedTurretTarget = TURRET_FORWARD_POS
                            + (leadedAngleRelDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
                }

                debugDesiredTurretDeg = normalizeDeg(baseTurretAngleRelDeg + leadDeg);
                debugRawTarget = commandedTurretTarget;
                debugSafeTarget = getSafeTurretTarget(debugRawTarget);
                shootersub.shootlock(debugSafeTarget);

                // 2. Anchor the Hive Center with 144" x 144" field sanity bounds
                double physDistToFace = limelightToPhysicalFaceDist(llDist);
                if (physDistToFace <= MAX_VALID_CAM_PHYS_DIST_IN) {
                    double fieldAngleToHiveRad = Math.toRadians(robotHeadingDeg + baseTurretAngleRelDeg);

                    double projectedFaceX = robotX + physDistToFace * Math.cos(fieldAngleToHiveRad);
                    double projectedFaceY = robotY + physDistToFace * Math.sin(fieldAngleToHiveRad);

                    double sideDirX = (Math.cos(fieldAngleToHiveRad) >= 0.0) ? -1.0 : 1.0;
                    double newHiveCenterX = projectedFaceX - (sideDirX * HIVE_FACE_OFFSET_IN);
                    double newHiveCenterY = projectedFaceY;

                    double maxAllowedX = PINPOINT_ZEROED_AT_FIELD_CENTER
                            ? HIVE_ANCHOR_MAX_X_IN
                            : (FIELD_HALF_SIZE_IN - ROBOT_HALF_SIZE_IN);
                    double maxAllowedY = PINPOINT_ZEROED_AT_FIELD_CENTER
                            ? HIVE_ANCHOR_MAX_Y_IN
                            : (FIELD_HALF_SIZE_IN - ROBOT_HALF_SIZE_IN);

                    if (Math.abs(newHiveCenterX) <= maxAllowedX
                            && Math.abs(newHiveCenterY) <= maxAllowedY) {
                        if (!hasRelocalizedOnce) {
                            anchoredHiveCenterX = newHiveCenterX;
                            anchoredHiveCenterY = newHiveCenterY;
                            hasRelocalizedOnce = true;
                        } else {
                            double alpha = Math.max(0.05, Math.min(1.0, RELOCALIZE_ALPHA));
                            anchoredHiveCenterX += alpha * (newHiveCenterX - anchoredHiveCenterX);
                            anchoredHiveCenterY += alpha * (newHiveCenterY - anchoredHiveCenterY);
                        }
                    }
                }

                initialApproachDirX = (robotX >= anchoredHiveCenterX) ? 1.0 : -1.0;
                targetingEastFace = (initialApproachDirX > 0.0);
                crossedUnderHive = false;
                lastCamX = robotX;
                lastCamY = robotY;

                debugStatus = String.format("CAMERA LOCK ON %s HIVE (Brg: %.1f, Lead: %.1f)",
                        targetingEastFace ? "EAST" : "WEST", tagBearing, leadDeg);

            } else if (!hasRelocalizedOnce && ENABLE_AUTO_SCAN_FOR_TAG) {
                // =========================================================================
                // B1. NO AUTO POSE & NO TAG SEEN YET: Sweep Safely Inside [-110, 195]
                // =========================================================================
                double lowLimit = Math.min(TURRET_MIN_POS, TURRET_MAX_POS);
                double highLimit = Math.max(TURRET_MIN_POS, TURRET_MAX_POS);
                double lowScan = lowLimit + SCAN_EDGE_MARGIN_DEG;
                double highScan = highLimit - SCAN_EDGE_MARGIN_DEG;

                if (lowScan >= highScan) {
                    lowScan = lowLimit;
                    highScan = highLimit;
                }

                long nowNs = System.nanoTime();
                if (!isScanning) {
                    scanTargetDeg = Math.max(lowScan, Math.min(shootersub.getcurrentPosition(), highScan));
                    lastScanTimeNs = nowNs;
                    isScanning = true;
                } else {
                    double dt = (nowNs - lastScanTimeNs) / 1e9;
                    lastScanTimeNs = nowNs;
                    if (dt > 0.0 && dt < 0.25) {
                        scanTargetDeg += scanDirection * SCAN_SPEED_DEG_PER_SEC * dt;
                    }
                }

                // Bounce smoothly at safe edges without entering the restricted zone
                if (scanTargetDeg >= highScan) {
                    scanTargetDeg = highScan;
                    scanDirection = -1;
                } else if (scanTargetDeg <= lowScan) {
                    scanTargetDeg = lowScan;
                    scanDirection = 1;
                }

                debugDesiredTurretDeg = (scanTargetDeg - TURRET_FORWARD_POS) * TURRET_SIGN;
                debugRawTarget = scanTargetDeg;
                debugSafeTarget = getSafeTurretTarget(scanTargetDeg);
                shootersub.shootlockFromOdom(debugSafeTarget);

                debugStatus = String.format("AUTO-SCANNING FOR TAG (%.1f deg)", debugSafeTarget);

            } else {
                // =========================================================================
                // B2. KNOWN POSE (FROM AUTO OR PRIOR TAG): 2D Odometry + Under-Hive 180 Flip
                // =========================================================================
                isScanning = false;

                double dxFromCenter = robotX - anchoredHiveCenterX;

                if (Math.abs(dxFromCenter) > UNDER_HIVE_HYSTERESIS_IN) {
                    double currentSideDirX = Math.signum(dxFromCenter);
                    crossedUnderHive = (currentSideDirX != initialApproachDirX);
                    targetingEastFace = (currentSideDirX > 0.0);
                } else {
                    targetingEastFace = (initialApproachDirX > 0.0);
                }

                double activeFaceOffset = targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
                double targetFaceX = anchoredHiveCenterX + activeFaceOffset;
                double targetFaceY = anchoredHiveCenterY;

                double dx = targetFaceX - robotX;
                double dy = targetFaceY - robotY;

                double fieldAngleToTargetDeg = Math.toDegrees(Math.atan2(dy, dx));
                double desiredTurretRelDeg = normalizeDeg(
                        fieldAngleToTargetDeg - robotHeadingDeg + TURRET_TRIM_DEG + leadDeg
                );
                debugDesiredTurretDeg = desiredTurretRelDeg;

                debugRawTarget = TURRET_FORWARD_POS + (desiredTurretRelDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
                debugSafeTarget = getSafeTurretTarget(debugRawTarget);

                shootersub.shootlockFromOdom(debugSafeTarget);

                debugStatus = crossedUnderHive
                        ? String.format("UNDER-HIVE 180 FLIP -> %s FACE (%.1f deg)",
                        targetingEastFace ? "EAST" : "WEST", desiredTurretRelDeg)
                        : String.format("BLIND ODOM HOLD -> %s FACE (%.1f deg)",
                        targetingEastFace ? "EAST" : "WEST", desiredTurretRelDeg);
            }

            // C. Update Distance, Entry Angle, Hood Servo & Flywheel PowerByDistance
            updateShootingDistanceAndHood();
            if (opMode.gamepad2.right_trigger > 0) {
                powersub.setPowerByDistance(activeShootDist, activeEntryAngleDeg);
            }
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            cluster.update();
            updateOdometryAndRelocalize();
            aimFromOdometry();
            shootersub.update();
            servos.update();
            powersub.update();
            saveStateForTeleOp();
            return opMode.opModeIsActive();
        }
    }

    public Action turretTrackAction() {
        return parallelTurretAction;
    }

    public Action turretTrackAction(MecanumDrive rrDrive) {
        return new TurretTrackAction(rrDrive);
    }
}
//package org.firstinspires.ftc.teamcode.HARDWARES;
//
//import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
//
//import androidx.annotation.NonNull;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.Action;
//import com.acmerobotics.roadrunner.Pose2d;
//import com.acmerobotics.roadrunner.ftc.Actions;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.IMU;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
//import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
//import org.firstinspires.ftc.teamcode.SUBS.Servosub;
//import org.firstinspires.ftc.teamcode.SUBS.motashoota;
//import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
//import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;
//
//import java.util.List;
//
//@Config
//public class HARDWARECONFIG {
//    LLcluster cluster = new LLcluster();
//    boolean slowmode = false;
//    Telemetry telemetry = null;
//    LinearOpMode opMode = null;
//    //public SHOOTERSUB shootersub = null;
//    public motashoota shootersub = null;
//    public PowerSUB powersub = null;
//    public Servosub servos = null;
//    DcMotor frontLeftMotor = null;
//    DcMotor backLeftMotor = null;
//    DcMotor frontRightMotor = null;
//    DcMotor backRightMotor = null;
//    //Limelight3A limelight = null;
//    public GoBildaPinpointDriver pinpoint = null;
////    Rev2mDistanceSensor dist1 = null;
////    Rev2mDistanceSensor dist2 = null;
////    Rev2mDistanceSensor dist3 = null;
////    Rev2mDistanceSensor dist4 = null;
////    LED ledred;
////    LED ledgreen;
////    LED ledamber;
//
//    public boolean isRedAlliance = true; // Default to Red
//    private boolean allianceButtonPreviouslyPressed = false;
//
//    public LLResult limelightResult = null;
//
//    double heading = 0;
//    double distance = 0;
//    Pose2d startPose = null;
//    private IMU imu = null;
//    MecanumDrive drive = null;
//    FtcDashboard dash = null;
//    double x = 0;
//    double y = 0;
//    double indicator = 0;
//    public boolean aimbot = false;
//
//    double color = 0;
//
//    private VisionPortal visionPortal;
//    private AprilTagProcessor aprilTag;
//    private InitMovementController imc = null;
//
//    ElapsedTime elapsedTime = null;
//
//    // =========================================================================
//    // 1. GOBILDA PINPOINT V2 CONFIGURATION (Editable in FTC Dashboard)
//    // =========================================================================
//    public static String PINPOINT_DEVICE_NAME = "imu";
//    public static boolean CONFIGURE_PINPOINT_IN_CODE = false;
//    public static double PINPOINT_X_OFFSET_MM = -84.0;  // Forward pod sideways offset in mm
//    public static double PINPOINT_Y_OFFSET_MM = -168.0; // Strafe pod forward/back offset in mm
//
//    // =========================================================================
//    // 2. TURRET ENCODER & CABLE LIMIT VARIABLES
//    // =========================================================================
//    // NOTE: Straight forward is 150.0. A 180-deg turn requires +/- 162 units (at 0.9 ticks/deg),
//    // which reaches 312.0. Keeping TURRET_MIN_POS = 0 and TURRET_MAX_POS = 350 allows a full 180-deg turn!
//    public static double TURRET_MIN_POS = 0.0;          // Lower safe wire limit
//    public static double TURRET_MAX_POS = 400;        // Upper safe wire limit (allows 180-deg turn from 150 -> 312)
//    public static double TURRET_FULL_ROTATION = 380;  // 360 deg * 0.9 ticks/deg = 324.0 units per full rotation
//    public static double TURRET_FORWARD_POS = 45;    // Turret pos when barrel points straight over robot front
//    public static double TURRET_TICKS_PER_DEG = 1.32;    // Turret units per 1 degree of physical rotation
//    public static int TURRET_SIGN = -1;                 // Flip between -1 and 1 if blind/under-Hive turn goes the wrong way
//    public static double TURRET_TRIM_DEG = 0.0;         // Fine left/right aiming trim in degrees
//
//    // =========================================================================
//    // 3. CAMERA LOCK, RELOCALIZATION & UNDER-HIVE 180-FLIP VARIABLES
//    // =========================================================================
//    public static boolean IS_CAMERA_ON_TURRET = false;       // True = Limelight spins with turret; False = bolted to chassis
//    public static double CAMERA_YAW_OFFSET_DEG = 0.0;       // Static camera mount angle relative to front (0=front, 180=back)
//    public static double CAMERA_FORWARD_OFFSET_IN = 7.0;    // Inches camera sits in front (+) or behind (-) robot center
//    public static double CAMERA_LATERAL_OFFSET_IN = 5.0;    // Inches camera sits left (+) or right (-) of robot center
//    public static double RELOCALIZE_ALPHA = 0.35;           // Smoothly blends camera position into Pinpoint odometry
//    public static double HIVE_FACE_OFFSET_IN = 21.5;        // Center of Hive (0,0) to East (+21.5) and West (-21.5) faces
//    public static double UNDER_HIVE_HYSTERESIS_IN = 2.0;    // Inches past Hive center X before triggering 180-deg flip
//
//    // Distance scaling between physical floor inches and PowerSUB Limelight distance (80 to 145 scale)
//    public static double POWER_MIN_LL_DIST = 80.0;          // PowerSUB.setPowerByDistance minimum distance scale
//    public static double LL_AT_FACE_IN = 80.0;              // Limelight distance reading right at the Hive face
//    public static double PHYS_AT_FACE_IN = 35.0;            // True physical floor inches from Hive face when LL reads 80
//    public static double LL_TO_PHYS_SLOPE = 1.8;            // Physical inches gained per 1.0 inch of Limelight distance
//
//    private TurretTrackAction parallelTurretAction = null;
//
//    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
//        powersub = new PowerSUB(hwmap);
//        shootersub = new motashoota();
//        shootersub.init(hwmap);
//
//        initrobot(hwmap, om, auto);
//    }
//
//    Action t = null;
//
//    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
//        opMode = om;
//        telemetry = om.telemetry;
//        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
//        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
//        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
//        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
//        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
//        backRightMotor = hwmap.dcMotor.get("backRightMotor");
////        dist1 = hwmap.get(Rev2mDistanceSensor.class, "dist1");
////        dist2 = hwmap.get(Rev2mDistanceSensor.class, "dist2");
////        dist3 = hwmap.get(Rev2mDistanceSensor.class, "dist3");
////        dist4 = hwmap.get(Rev2mDistanceSensor.class, "dist4");
////        ledred = hwmap.get(LED.class, "ledred");
////        ledgreen = hwmap.get(LED.class, "ledgreen");
////        ledamber = hwmap.get(LED.class, "ledamber");
//
//        dash = FtcDashboard.getInstance();
//
//        Pose2d initialPose = (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(-48, 0, 0));
//
//        // 1. Initialize RoadRunner MecanumDrive first
//        drive = new MecanumDrive(hwmap, initialPose);
//
//        // 2. Connect to goBILDA Pinpoint v2 (tries PINPOINT_DEVICE_NAME, then "pinpoint", then any Pinpoint on bus)
//        try {
//            pinpoint = hwmap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
//        } catch (Exception e1) {
//            try {
//                pinpoint = hwmap.get(GoBildaPinpointDriver.class, "imu");
//            } catch (Exception e2) {
//                List<GoBildaPinpointDriver> allPinpoints = hwmap.getAll(GoBildaPinpointDriver.class);
//                pinpoint = allPinpoints.isEmpty() ? null : allPinpoints.get(0);
//            }
//        }
//
//        if (pinpoint != null) {
//            try {
//                if (CONFIGURE_PINPOINT_IN_CODE) {
//                    pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
//                    pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//                    pinpoint.setEncoderDirections(
//                            GoBildaPinpointDriver.EncoderDirection.FORWARD,
//                            GoBildaPinpointDriver.EncoderDirection.FORWARD
//                    );
//                }
//                pinpoint.setPosition(new Pose2D(
//                        DistanceUnit.INCH,
//                        initialPose.position.x,
//                        initialPose.position.y,
//                        AngleUnit.RADIANS,
//                        initialPose.heading.toDouble()
//                ));
//                pinpoint.update();
//            } catch (Exception ignored) {
//            }
//        }
//
//        parallelTurretAction = new TurretTrackAction(drive);
//
//        // 3. Set drivetrain directions after MecanumDrive
//        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        cluster.init(hwmap);
//        cluster.sendToDash();
//
//        elapsedTime = new ElapsedTime();
//    }
//
//    public static String currentpose = "currentpose";
//
//    Action runningaction = null;
//
//    public double getrange() {
//        return cluster.getDistance();
//    }
//
//    public void sendDashboardPacket() {
//        TelemetryPacket packet = new TelemetryPacket();
//
//        packet.put("Limelight Distance (in)", cluster.getDistance());
//        packet.put("Limelight Bearing (deg)", cluster.getBearing());
//        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
//        if (parallelTurretAction != null) {
//            packet.put("Pinpoint X (in)", parallelTurretAction.robotX);
//            packet.put("Pinpoint Y (in)", parallelTurretAction.robotY);
//            packet.put("Pinpoint Heading (deg)", parallelTurretAction.robotHeadingDeg);
//            packet.put("Turret Target", parallelTurretAction.debugSafeTarget);
//            packet.put("Active Shoot Dist (LL Scale)", parallelTurretAction.activeShootDist);
//        }
//
//        dash.sendTelemetryPacket(packet);
//    }
//
//    public void buildtelemetry() {
//        telemetry.addData("slowmode", slowmode);
//        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
//        telemetry.addData("Pinpoint Connected", (pinpoint != null) ? "YES" : "FALLBACK (drive.localizer)");
//        telemetry.addData("Aimbot", aimbot ? "ACTIVE (CAM + ODOM 180 FLIP)" : "OFF (Press D-Pad Up)");
//
//        if (parallelTurretAction != null) {
//            telemetry.addLine("=== TURRET TRACKER & UNDER-HIVE 180 FLIP ===");
//            telemetry.addData("Tracker State", parallelTurretAction.debugStatus);
//            telemetry.addData("Pinpoint Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
//                    parallelTurretAction.robotX,
//                    parallelTurretAction.robotY,
//                    parallelTurretAction.robotHeadingDeg);
//            telemetry.addData("Hive Center Anchor (X, Y)", "(%.1f in, %.1f in) | Crossed Under: %s",
//                    parallelTurretAction.anchoredHiveCenterX,
//                    parallelTurretAction.anchoredHiveCenterY,
//                    parallelTurretAction.crossedUnderHive ? "YES (180 FLIPPED TO OPPOSITE)" : "NO");
//            telemetry.addData("Target Hive Face", parallelTurretAction.targetingEastFace
//                    ? "EAST FACE (+" + HIVE_FACE_OFFSET_IN + ", 0)"
//                    : "WEST FACE (-" + HIVE_FACE_OFFSET_IN + ", 0)");
//            telemetry.addData("Desired Turret Angle", "%.1f deg", parallelTurretAction.debugDesiredTurretDeg);
//            telemetry.addData("Turret Actual -> Safe Target", "%.1f -> %.1f (Raw: %.1f)",
//                    shootersub.getcurrentPosition(),
//                    parallelTurretAction.debugSafeTarget,
//                    parallelTurretAction.debugRawTarget);
//            telemetry.addData("PowerByDist Input (Dist / Angle)", "%.1f in (%s) | %.1f deg",
//                    parallelTurretAction.activeShootDist,
//                    parallelTurretAction.usingLiveCameraDist ? "LIVE CAM" : "ODOM",
//                    parallelTurretAction.activeEntryAngleDeg);
//        }
//
//        cluster.telemetry(telemetry);
//        shootersub.telemetry(telemetry);
//        powersub.telemetry(telemetry);
//
//        telemetry.update();
//    }
//
//    boolean touchpadwpressed = false;
//
//    public void dobulk() {
//        imc.checkHasMovedOnInit();
//        cluster.update();
//
//        // Always update Pinpoint odometry and pass pose to motashoota every cycle
//        if (parallelTurretAction != null) {
//            parallelTurretAction.updateOdometryAndRelocalize();
//        }
//
//        double y = -opMode.gamepad1.left_stick_y;
//        double x = opMode.gamepad1.left_stick_x * 1.1;
//        double rx = opMode.gamepad1.right_stick_x;
//        boolean touchpadpressed = opMode.gamepad1.touchpad;
//        if (touchpadpressed && !touchpadwpressed) {
//            slowmode = !slowmode;
//        }
//        touchpadwpressed = touchpadpressed;
//        double slowmodemultiplier = 0.5;
//
//        // 1. Alliance Toggle Button (Gamepad 2 Right Stick Click)
//        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
//        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
//            isRedAlliance = !isRedAlliance;
//            if (parallelTurretAction != null) {
//                parallelTurretAction.resetAnchor();
//            }
//            if (shootersub != null) {
//                shootersub.resetOdometryAnchor();
//            }
//        }
//        allianceButtonPreviouslyPressed = allianceButtonPressed;
//
//        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
//        double multiplier = 1;
//        if (slowmode) {
//            multiplier = slowmodemultiplier;
//        }
//        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
//        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
//        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
//        double backRightPower = ((y + x - rx) / denominator) * multiplier;
//
//        // Flywheel Trigger Control:
//        // Uses setPowerByDistance whenever aimbot is active OR the camera currently sees an alliance tag!
//        if (opMode.gamepad2.right_trigger > 0) {
//            if (parallelTurretAction != null && (aimbot || cluster.isAllianceTagDetected(isRedAlliance))) {
//                parallelTurretAction.updateShootingDistanceAndHood();
//                powersub.setPowerByDistance(
//                        parallelTurretAction.activeShootDist,
//                        parallelTurretAction.activeEntryAngleDeg
//                );
//            } else {
//                powersub.extrapower();
//            }
//        } else if (opMode.gamepad2.left_trigger > 0) {
//            powersub.power();
//        } else {
//            powersub.gunidle();
//        }
//
//        if (opMode.gamepad1.left_trigger > 0) {
//            servos.setRampUP();
//        }
//        if (opMode.gamepad1.right_trigger > 0) {
//            servos.setRampDOWN();
//        }
//        if (opMode.gamepad2.right_bumper) {
//            powersub.allon();
//        } else if (opMode.gamepad1.right_bumper) {
//            powersub.fronton();
//        } else if (opMode.gamepad1.left_bumper) {
//            powersub.intakereverse();
//        } else if (opMode.gamepad2.left_bumper) {
//            powersub.intakereverse();
//        } else {
//            powersub.intakeidle();
//        }
//
//        // Manual Turret Presets (exits aimbot so manual buttons hold position)
//        if (opMode.gamepad2.dpad_down) {
//            aimbot = false;
//            shootersub.shootunlock();
//            shootersub.shootlock(280);
//        }
//        if (opMode.gamepad2.dpad_left) {
//            aimbot = false;
//            shootersub.shootunlock();
//            shootersub.shootlock(180.0);
//        }
//        if (opMode.gamepad2.dpad_right) {
//            aimbot = false;
//            shootersub.shootunlock();
//            shootersub.shootlock(350.0);
//        }
//        if (opMode.gamepad2.a) {
//            aimbot = false;
//            shootersub.shootunlock();
//            shootersub.shootlock(45);
//        }
//        if (opMode.gamepad2.x) {
//            servos.setVertBOTTOM();
//        }
//        if (opMode.gamepad2.y) {
//            servos.setVertTOP();
//        }
//
//        if (opMode.gamepad2.dpad_up) {
//            aimbot = true;
//        }
//
//        // 2. Execute Hybrid Camera Lock + Under-Hive 180-Flip Odometry Tracking
//        if (aimbot && parallelTurretAction != null) {
//            parallelTurretAction.aimFromOdometry();
//        }
//
//        frontLeftMotor.setPower(frontLeftPower);
//        backLeftMotor.setPower(backLeftPower);
//        frontRightMotor.setPower(frontRightPower);
//        backRightMotor.setPower(backRightPower);
//
//        shootersub.update();
//        servos.update();
//        powersub.update();
//        buildtelemetry();
//        sendDashboardPacket();
//    }
//
//    public void dobulkalt() {
//        imc.checkHasMovedOnInit();
//        cluster.update();
//
//        if (parallelTurretAction != null) {
//            parallelTurretAction.updateOdometryAndRelocalize();
//        }
//
//        double y = -opMode.gamepad1.left_stick_y;
//        double x = opMode.gamepad1.left_stick_x * 1.1;
//        double rx = opMode.gamepad1.right_stick_x;
//        boolean touchpadpressed = opMode.gamepad1.touchpad;
//        if (touchpadpressed && !touchpadwpressed) {
//            slowmode = !slowmode;
//        }
//        touchpadwpressed = touchpadpressed;
//        double slowmodemultiplier = 0.5;
//
//        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
//        double multiplier = 1;
//        if (slowmode) {
//            multiplier = slowmodemultiplier;
//        }
//        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
//        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
//        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
//        double backRightPower = ((y + x - rx) / denominator) * multiplier;
//
//        if (aimbot && parallelTurretAction != null) {
//            parallelTurretAction.aimFromOdometry();
//        }
//
//        frontLeftMotor.setPower(frontLeftPower);
//        backLeftMotor.setPower(backLeftPower);
//        frontRightMotor.setPower(frontRightPower);
//        backRightMotor.setPower(backRightPower);
//
//        shootersub.update();
//        servos.update();
//        powersub.update();
//        buildtelemetry();
//        sendDashboardPacket();
//    }
//
//    public Action Turn(double angle) {
//        Scribe.getInstance().logData("here");
//        return drive.actionBuilder(drive.localizer.getPose())
//                .turnTo(Math.toRadians(angle + 15)).build();
//    }
//
//    public void lockit(double angle) {
//        TelemetryPacket p = new TelemetryPacket();
//
//        if (angle != 0 && Math.abs(angle) > 20) {
//            Action t = Turn(Math.toRadians(angle));
//
//            if (runningaction != null) {
//                Actions.runBlocking(runningaction);
//                runningaction = null;
//            } else {
//                runningaction = t;
//            }
//            dash.sendTelemetryPacket(p);
//        }
//    }
//
//    /**
//     * Hybrid Camera + Pinpoint v2 Odometry Turret Tracker:
//     * 1. When the Limelight sees an alliance AprilTag: locks the turret directly onto the tag,
//     * uses live Limelight distance for setPowerByDistance(), and anchors the Hive Center (X, Y)
//     * in Pinpoint odometry coordinates.
//     * 2. When driving blind or crossing under the Hive: tracks the anchored Hive face using Pinpoint
//     * odometry. The instant robotX crosses past anchoredHiveCenterX, flips the target face to the
//     * opposite side of the Hive (+/- HIVE_FACE_OFFSET_IN), turning the turret 180 degrees so the
//     * camera immediately sees and locks onto the opposite Hive's AprilTags.
//     */
//    public class TurretTrackAction implements Action {
//        private final MecanumDrive rrDrive;
//
//        public double robotX = -48.0;
//        public double robotY = 0.0;
//        public double robotHeadingDeg = 0.0;
//
//        private double fallbackOffsetX = 0.0;
//        private double fallbackOffsetY = 0.0;
//
//        public boolean hasRelocalizedOnce = false;
//        public double anchoredHiveCenterX = 0.0;
//        public double anchoredHiveCenterY = 0.0;
//        private double initialApproachDirX = -1.0; // -1 = approached from West (-X), +1 = approached from East (+X)
//        public boolean crossedUnderHive = false;
//        public boolean targetingEastFace = false;
//
//        public double lastCamX = 0.0;
//        public double lastCamY = 0.0;
//
//        // Live Distance & Entry Angle for PowerSUB.setPowerByDistance()
//        public double activeShootDist = 85.0;
//        public double activeEntryAngleDeg = 0.0;
//        public boolean usingLiveCameraDist = false;
//
//        public String debugStatus = "ODOM ACTIVE (WAITING FOR TAG)";
//        public double debugDesiredTurretDeg = 0.0;
//        public double debugRawTarget = 150.0;
//        public double debugSafeTarget = 150.0;
//        public double debugVirtualLLDist = 85.0;
//        public double debugEntryAngleDeg = 0.0;
//
//        public TurretTrackAction(MecanumDrive rrDrive) {
//            this.rrDrive = rrDrive;
//        }
//
//        public void resetAnchor() {
//            hasRelocalizedOnce = false;
//            crossedUnderHive = false;
//            anchoredHiveCenterX = 0.0;
//            anchoredHiveCenterY = 0.0;
//            debugStatus = "ANCHOR RESET - SHOW TAG";
//        }
//
//        private double normalizeDeg(double deg) {
//            while (deg > 180.0) deg -= 360.0;
//            while (deg <= -180.0) deg += 360.0;
//            return deg;
//        }
//
//        // Converts Limelight telemetry distance (80-110 in) to physical floor distance from Hive face
//        private double limelightToPhysicalFaceDist(double llDist) {
//            return Math.max(12.0, PHYS_AT_FACE_IN + (llDist - LL_AT_FACE_IN) * LL_TO_PHYS_SLOPE);
//        }
//
//        // Converts physical floor distance from Hive face back to PowerSUB Limelight scale (80-145 in)
//        private double physicalFaceToLimelightDist(double physDist) {
//            double llScale = LL_AT_FACE_IN + ((physDist - PHYS_AT_FACE_IN) / LL_TO_PHYS_SLOPE);
//            return Math.max(POWER_MIN_LL_DIST, llScale);
//        }
//
//        // Wraps +/- TURRET_FULL_ROTATION if crossing wire limits, then clamps to [TURRET_MIN_POS, TURRET_MAX_POS]
//        private double normalizeByPeriod(double val, double period) {
//            double half = period / 2.0;
//            while (val > half) val -= period;
//            while (val <= -half) val += period;
//            return val;
//        }
//
//        /**
//         * Routes the turret along the shortest path from its current position to target
//         * (or a +/- TURRET_FULL_ROTATION equivalent) inside [lowLimit, highLimit],
//         * without ever crossing the restricted zone outside those bounds.
//         * Supports negative limits in either TURRET_MIN_POS or TURRET_MAX_POS.
//         */
//        private double getSafeTurretTarget(double target) {
//            double lowLimit = Math.min(TURRET_MIN_POS, TURRET_MAX_POS);
//            double highLimit = Math.max(TURRET_MIN_POS, TURRET_MAX_POS);
//            double fullRot = (TURRET_FULL_ROTATION > 1.0) ? TURRET_FULL_ROTATION : 360.0;
//            double currentPos = (shootersub != null) ? shootersub.getcurrentPosition() : TURRET_FORWARD_POS;
//
//            // 1. Find all coterminal equivalents (target + k * fullRot) inside the safe window
//            int kMin = (int) Math.ceil((lowLimit - target) / fullRot - 1e-9);
//            int kMax = (int) Math.floor((highLimit - target) / fullRot + 1e-9);
//
//            if (kMin <= kMax) {
//                // Pick whichever safe equivalent is closest to the turret's current position
//                double bestCandidate = target + (kMin * fullRot);
//                double bestTravel = Math.abs(bestCandidate - currentPos);
//
//                for (int k = kMin + 1; k <= kMax; k++) {
//                    double candidate = target + (k * fullRot);
//                    double travel = Math.abs(candidate - currentPos);
//                    if (travel < bestTravel) {
//                        bestTravel = travel;
//                        bestCandidate = candidate;
//                    }
//                }
//                return Math.max(lowLimit, Math.min(bestCandidate, highLimit));
//            }
//
//            // 2. Target itself sits inside the restricted zone (no valid wrap exists).
//            // Stop at whichever safe boundary edge is angularly closer to the target.
//            double distToLow = Math.abs(normalizeByPeriod(target - lowLimit, fullRot));
//            double distToHigh = Math.abs(normalizeByPeriod(target - highLimit, fullRot));
//
//            if (Math.abs(distToLow - distToHigh) < 1e-3) {
//                return (Math.abs(currentPos - lowLimit) <= Math.abs(currentPos - highLimit))
//                        ? lowLimit : highLimit;
//            }
//            return (distToLow < distToHigh) ? lowLimit : highLimit;
//        }
////            private double getSafeTurretTarget(double target) {
////                if (TURRET_FULL_ROTATION > 0) {
////                    while (target > TURRET_MAX_POS && (target - TURRET_FULL_ROTATION) >= TURRET_MIN_POS) {
////                        target -= TURRET_FULL_ROTATION;
////                    }
////                    while (target < TURRET_MIN_POS && (target + TURRET_FULL_ROTATION) <= TURRET_MAX_POS) {
////                        target += TURRET_FULL_ROTATION;
////                    }
////                }
////                return Math.max(TURRET_MIN_POS, Math.min(target, TURRET_MAX_POS));
////            }
//
//        /**
//         * Step 1 (Runs every loop): Reads live Pinpoint v2 odometry and synchronizes motashoota.
//         */
//        public void updateOdometryAndRelocalize() {
//            if (pinpoint != null) {
//                pinpoint.update();
//                Pose2D ppPose = pinpoint.getPosition();
//                robotX = ppPose.getX(DistanceUnit.INCH);
//                robotY = ppPose.getY(DistanceUnit.INCH);
//                robotHeadingDeg = ppPose.getHeading(AngleUnit.DEGREES);
//
//                // Runs right after Pinpoint updates so PowerSUB gets fresh velocity every loop
//                if (powersub != null) {
//                    double activeFaceX = anchoredHiveCenterX + (targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN);
//                    double activeFaceY = anchoredHiveCenterY;
//                    double dxToFace = activeFaceX - robotX;
//                    double dyToFace = activeFaceY - robotY;
//                    powersub.updateRobotVelocityFromPinpoint(
//                            pinpoint,
//                            Math.atan2(dyToFace, dxToFace),
//                            Math.hypot(dxToFace, dyToFace)
//                    );
//                }
//            } else if (rrDrive != null) {
//                rrDrive.localizer.update();
//                Pose2d rrPose = rrDrive.localizer.getPose();
//                robotX = rrPose.position.x + fallbackOffsetX;
//                robotY = rrPose.position.y + fallbackOffsetY;
//                robotHeadingDeg = Math.toDegrees(rrPose.heading.toDouble());
//            }
//
//            // Keep motashoota synchronized with the single Pinpoint read
//            if (shootersub != null) {
//                shootersub.setExternalOdometryPose(robotX, robotY, robotHeadingDeg);
//            }
//        }
//
//        /**
//         * Updates activeShootDist, activeEntryAngleDeg, and hood servo from live camera (if visible)
//         * or Pinpoint odometry (if blind / crossing under Hive).
//         */
//        public void updateShootingDistanceAndHood() {
//            if (cluster.isAllianceTagDetected(isRedAlliance)) {
//                double llDist = cluster.getAllianceDistance(isRedAlliance);
//                double llEntry = cluster.getAllianceEntryAngle(isRedAlliance);
//                if (llDist > 0) {
//                    activeShootDist = Math.max(POWER_MIN_LL_DIST, llDist);
//                    activeEntryAngleDeg = llEntry;
//                    usingLiveCameraDist = true;
//                }
//            } else {
//                // Compute distance and entry angle from Pinpoint odometry to active Hive face
//                double faceOffset = targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
//                double targetFaceX = anchoredHiveCenterX + faceOffset;
//                double targetFaceY = anchoredHiveCenterY;
//
//                double dx = targetFaceX - robotX;
//                double dy = targetFaceY - robotY;
//                double physDistToFace = Math.hypot(dx, dy);
//
//                activeShootDist = physicalFaceToLimelightDist(physDistToFace);
//                activeEntryAngleDeg = Math.toDegrees(Math.atan2(Math.abs(dy), Math.abs(dx)));
//                usingLiveCameraDist = false;
//            }
//
//            debugVirtualLLDist = activeShootDist;
//            debugEntryAngleDeg = activeEntryAngleDeg;
//
//            // Adjust hood servo by distance unless driver is holding manual X or Y
//            if (!opMode.gamepad2.x && !opMode.gamepad2.y) {
//                if (activeShootDist < 90.0) {
//                    servos.setVertMID();
//                } else {
//                    servos.setVertBOTTOM();
//                }
//            }
//        }
//
//        /**
//         * Step 2 (Runs when aimbot is true):
//         * - Locks directly onto the AprilTag when visible and anchors the Hive Center.
//         * - When blind and crossing under the Hive (robotX crosses anchoredHiveCenterX),
//         * turns the turret 180 degrees to face the opposite Hive face until the camera
//         * picks up the opposite Hive's AprilTags!
//         */
//        public void aimFromOdometry() {
//            double leadDeg = (powersub != null) ? powersub.getTurretLeadAngleDeg() : 0.0;
//
//            if (cluster.isAllianceTagDetected(isRedAlliance)) {
//                // =========================================================================
//                // A. CAMERA SEES ALLIANCE APRILTAG: Direct Camera Lock + Strafe Lead
//                // =========================================================================
//                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
//                double llDist = cluster.getAllianceDistance(isRedAlliance);
//                double currentTurretPos = shootersub.getcurrentPosition();
//
//                // 1. Compute un-leaded angle to the real Hive tag (for anchoring) and leaded target (for aiming)
//                double baseTurretTarget;
//                double baseTurretAngleRelDeg;
//                double commandedTurretTarget;
//
//                if (IS_CAMERA_ON_TURRET) {
//                    baseTurretTarget = currentTurretPos - (tagBearing * TURRET_TICKS_PER_DEG);
//                    baseTurretAngleRelDeg = ((baseTurretTarget - TURRET_FORWARD_POS)
//                            / TURRET_TICKS_PER_DEG) * TURRET_SIGN;
//                    commandedTurretTarget = baseTurretTarget + (leadDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
//                } else {
//                    double physDistFromCam = limelightToPhysicalFaceDist(llDist);
//                    double camRayRad = Math.toRadians(CAMERA_YAW_OFFSET_DEG + tagBearing);
//                    double tagRelTurretX = CAMERA_FORWARD_OFFSET_IN + physDistFromCam * Math.cos(camRayRad);
//                    double tagRelTurretY = CAMERA_LATERAL_OFFSET_IN + physDistFromCam * Math.sin(camRayRad);
//
//                    baseTurretAngleRelDeg = normalizeDeg(
//                            Math.toDegrees(Math.atan2(tagRelTurretY, tagRelTurretX)) + TURRET_TRIM_DEG
//                    );
//                    double leadedAngleRelDeg = normalizeDeg(baseTurretAngleRelDeg + leadDeg);
//                    commandedTurretTarget = TURRET_FORWARD_POS
//                            + (leadedAngleRelDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
//                }
//
//                debugDesiredTurretDeg = normalizeDeg(baseTurretAngleRelDeg + leadDeg);
//                debugRawTarget = commandedTurretTarget;
//                debugSafeTarget = getSafeTurretTarget(debugRawTarget);
//                shootersub.shootlock(debugSafeTarget);
//
//                // 2. Anchor the true Hive Center using the un-leaded sightline so strafing never shifts the anchor
//                double physDistToFace = limelightToPhysicalFaceDist(llDist);
//                double fieldAngleToHiveRad = Math.toRadians(robotHeadingDeg + baseTurretAngleRelDeg);
//
//                double projectedFaceX = robotX + physDistToFace * Math.cos(fieldAngleToHiveRad);
//                double projectedFaceY = robotY + physDistToFace * Math.sin(fieldAngleToHiveRad);
//
//                double sideDirX = (Math.cos(fieldAngleToHiveRad) >= 0.0) ? -1.0 : 1.0;
//                double newHiveCenterX = projectedFaceX - (sideDirX * HIVE_FACE_OFFSET_IN);
//                double newHiveCenterY = projectedFaceY;
//
//                if (!hasRelocalizedOnce) {
//                    anchoredHiveCenterX = newHiveCenterX;
//                    anchoredHiveCenterY = newHiveCenterY;
//                    hasRelocalizedOnce = true;
//                } else {
//                    double alpha = Math.max(0.05, Math.min(1.0, RELOCALIZE_ALPHA));
//                    anchoredHiveCenterX += alpha * (newHiveCenterX - anchoredHiveCenterX);
//                    anchoredHiveCenterY += alpha * (newHiveCenterY - anchoredHiveCenterY);
//                }
//
//                initialApproachDirX = (robotX >= anchoredHiveCenterX) ? 1.0 : -1.0;
//                targetingEastFace = (initialApproachDirX > 0.0);
//                crossedUnderHive = false;
//                lastCamX = robotX;
//                lastCamY = robotY;
//
//                debugStatus = String.format("CAMERA LOCK ON %s HIVE (Brg: %.1f, Lead: %.1f)",
//                        targetingEastFace ? "EAST" : "WEST", tagBearing, leadDeg);
//            } else {
//                // =========================================================================
//                // B. CAMERA BLIND / DRIVING UNDER HIVE: 2D Odometry + 180-Deg Opposite Flip
//                // =========================================================================
//                double dxFromCenter = robotX - anchoredHiveCenterX;
//
//                if (Math.abs(dxFromCenter) > UNDER_HIVE_HYSTERESIS_IN) {
//                    double currentSideDirX = Math.signum(dxFromCenter);
//                    crossedUnderHive = (currentSideDirX != initialApproachDirX);
//                    targetingEastFace = (currentSideDirX > 0.0);
//                } else {
//                    targetingEastFace = (initialApproachDirX > 0.0);
//                }
//
//                double activeFaceOffset = targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
//                double targetFaceX = anchoredHiveCenterX + activeFaceOffset;
//                double targetFaceY = anchoredHiveCenterY;
//
//                double dx = targetFaceX - robotX;
//                double dy = targetFaceY - robotY;
//
//                // Declared here, then combined with robotHeadingDeg, trim, and strafe leadDeg
//                double fieldAngleToTargetDeg = Math.toDegrees(Math.atan2(dy, dx));
//                double desiredTurretRelDeg = normalizeDeg(
//                        fieldAngleToTargetDeg - robotHeadingDeg + TURRET_TRIM_DEG + leadDeg
//                );
//                debugDesiredTurretDeg = desiredTurretRelDeg;
//
//                debugRawTarget = TURRET_FORWARD_POS + (desiredTurretRelDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
//                debugSafeTarget = getSafeTurretTarget(debugRawTarget);
//
//                shootersub.shootlockFromOdom(debugSafeTarget);
//
//                debugStatus = crossedUnderHive
//                        ? String.format("UNDER-HIVE 180 FLIP -> %s FACE (%.1f deg)",
//                        targetingEastFace ? "EAST" : "WEST", desiredTurretRelDeg)
//                        : String.format("BLIND ODOM HOLD -> %s FACE (%.1f deg)",
//                        targetingEastFace ? "EAST" : "WEST", desiredTurretRelDeg);
//            }
//
//            // C. Update Distance, Entry Angle, Hood Servo & Flywheel PowerByDistance
//            updateShootingDistanceAndHood();
//            if (opMode.gamepad2.right_trigger > 0) {
//                powersub.setPowerByDistance(activeShootDist, activeEntryAngleDeg);
//            }
//        }
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket packet) {
//            cluster.update();
//            updateOdometryAndRelocalize();
//            aimFromOdometry();
//            shootersub.update();
//            servos.update();
//            powersub.update();
//            return opMode.opModeIsActive();
//        }
//    }
//
//    public Action turretTrackAction() {
//        return parallelTurretAction;
//    }
//
//    public Action turretTrackAction(MecanumDrive rrDrive) {
//        return new TurretTrackAction(rrDrive);
//    }
//}
////package org.firstinspires.ftc.teamcode.HARDWARES;
////
////import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
////import static org.firstinspires.ftc.teamcode.HARDWARES.UPPERPOWERFILE.upperpowerbound;
////
////import androidx.annotation.NonNull;
////
////import com.acmerobotics.dashboard.FtcDashboard;
////import com.acmerobotics.dashboard.config.Config;
////import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
////import com.acmerobotics.roadrunner.Action;
////import com.acmerobotics.roadrunner.Pose2d;
////import com.acmerobotics.roadrunner.ftc.Actions;
////import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
////import com.qualcomm.hardware.limelightvision.LLResult;
////import com.qualcomm.hardware.limelightvision.Limelight3A;
////import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
////import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
////import com.qualcomm.robotcore.hardware.DcMotor;
////import com.qualcomm.robotcore.hardware.DcMotorSimple;
////import com.qualcomm.robotcore.hardware.HardwareMap;
////import com.qualcomm.robotcore.hardware.IMU;
////import com.qualcomm.robotcore.hardware.LED;
////import com.qualcomm.robotcore.util.ElapsedTime;
////
////import org.firstinspires.ftc.robotcore.external.Telemetry;
////import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
////import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
////import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
////import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
////import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
////import org.firstinspires.ftc.teamcode.SUBS.SHOOTERSUB;
////import org.firstinspires.ftc.teamcode.SUBS.Servosub;
////import org.firstinspires.ftc.teamcode.SUBS.motashoota;
////import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
////import org.firstinspires.ftc.vision.VisionPortal;
////import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
////import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
////import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;
////
////@Config
////public class HARDWARECONFIG {
////    LLcluster cluster = new LLcluster();
////    boolean slowmode = false;
////    Telemetry telemetry = null;
////    LinearOpMode opMode = null;
////    //public SHOOTERSUB shootersub = null;
////    public motashoota shootersub = null;
////    public PowerSUB powersub = null;
////    public Servosub servos = null;
////    DcMotor frontLeftMotor = null;
////    DcMotor backLeftMotor = null;
////    DcMotor frontRightMotor = null;
////    DcMotor backRightMotor = null;
////    //Limelight3A limelight = null;
////    public GoBildaPinpointDriver pinpoint = null;
///// /    Rev2mDistanceSensor dist1 = null;
///// /    Rev2mDistanceSensor dist2 = null;
///// /    Rev2mDistanceSensor dist3 = null;
///// /    Rev2mDistanceSensor dist4 = null;
///// /    LED ledred;
///// /    LED ledgreen;
///// /    LED ledamber;
////
////    public boolean isRedAlliance = true; // Default to Red
////    private boolean allianceButtonPreviouslyPressed = false;
////
////    public LLResult limelightResult = null;
////
////    double heading = 0;
////    double distance = 0;
////    Pose2d startPose = null;
////    private IMU imu = null;
////    MecanumDrive drive = null;
////    FtcDashboard dash = null;
////    double x = 0;
////    double y = 0;
////    double indicator = 0;
////    public boolean aimbot = false;
////
////    double color = 0;
////
////    private VisionPortal visionPortal;
////    private AprilTagProcessor aprilTag;
////    private InitMovementController imc = null;
////
////    ElapsedTime elapsedTime = null;
////
////    // =========================================================================
////    // 1. GOBILDA PINPOINT V2 CONFIGURATION (Editable in FTC Dashboard)
////    // =========================================================================
////    public static String PINPOINT_DEVICE_NAME = "imu";
////    // Set true ONLY if MecanumDrive/PinpointLocalizer does not already configure pod offsets
////    public static boolean CONFIGURE_PINPOINT_IN_CODE = false;
////    public static double PINPOINT_X_OFFSET_MM = -84.0;  // Forward pod sideways offset in mm
////    public static double PINPOINT_Y_OFFSET_MM = -168.0; // Strafe pod forward/back offset in mm
////
////    // =========================================================================
////    // 2. TURRET ENCODER & CABLE LIMIT VARIABLES
////    // =========================================================================
////    public static double TURRET_MIN_POS = 60;          // Lower safe wire limit
////    public static double TURRET_MAX_POS = 250;        // Upper safe wire limit
////    public static double TURRET_FULL_ROTATION = 360.0;  // Turret ticks per full 360-deg revolution
////    public static double TURRET_FORWARD_POS = 150.0;    // Turret pos when barrel points straight over robot front
////    public static double TURRET_TICKS_PER_DEG = 0.9;    // Turret ticks per 1 degree
////    public static int TURRET_SIGN = -1;                 // Flip between -1 and 1 if turret turns the wrong way
////    public static double TURRET_TRIM_DEG = 0.0;         // Fine left/right aiming trim in degrees
////
////    // =========================================================================
////    // 3. CAMERA RELOCALIZATION & HIVE GEOMETRY VARIABLES
////    // =========================================================================
////    public static boolean IS_CAMERA_ON_TURRET = false;      // False = static chassis mount; True = spins with turret
////    public static double CAMERA_YAW_OFFSET_DEG = 0.0;       // Static camera mount angle relative to front (0=front, 180=back)
////    public static double CAMERA_FORWARD_OFFSET_IN = 7.0;    // Inches camera sits in front (+) or behind (-) robot center
////    public static double CAMERA_LATERAL_OFFSET_IN = 5.0;    // Inches camera sits left (+) or right (-) of robot center
////    public static double RELOCALIZE_ALPHA = 0.5;           // 0.25 = smooth blend into Pinpoint; 1.0 = instant snap
////    public static double HIVE_FACE_OFFSET_IN = 21.5;        // Center of Hive (0,0) to East (+19.5) and West (-19.5) faces
////    public static double LL_AT_FACE_IN = 70.0;              // Limelight distance reading right at the Hive face
////    public static double PHYS_AT_FACE_IN = 35;            // True physical floor inches from Hive face when LL reads 80
////    public static double LL_TO_PHYS_SLOPE = 1.8;            // Physical inches gained per 1.0 inch of Limelight distance
////
////    private TurretTrackAction parallelTurretAction = null;
////
////    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
////        initrobot(hwmap, om, auto);
////
////        powersub = new PowerSUB(hwmap);
////        shootersub = new motashoota();
////
////        //shootersub = new SHOOTERSUB();
////        shootersub.init(hwmap);
////    }
////
////    Action t = null;
////
////    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
////        opMode = om;
////        telemetry = om.telemetry;
////        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
////        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
////        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
////        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
////        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
////        backRightMotor = hwmap.dcMotor.get("backRightMotor");
//////        dist1 = hwmap.get(Rev2mDistanceSensor.class, "dist1");
//////        dist2 = hwmap.get(Rev2mDistanceSensor.class, "dist2");
//////        dist3 = hwmap.get(Rev2mDistanceSensor.class, "dist3");
//////        dist4 = hwmap.get(Rev2mDistanceSensor.class, "dist4");
//////        ledred = hwmap.get(LED.class, "ledred");
//////        ledgreen = hwmap.get(LED.class, "ledgreen");
//////        ledamber = hwmap.get(LED.class, "ledamber");
////
////        dash = FtcDashboard.getInstance();
////
////        Pose2d initialPose = (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(-48, 0, 0));
////
////        // 1. Initialize RoadRunner MecanumDrive first
////        drive = new MecanumDrive(hwmap, initialPose);
////
////        // 2. Connect to goBILDA Pinpoint v2 Odometry Computer
////        try {
////            pinpoint = hwmap.get(GoBildaPinpointDriver.class, PINPOINT_DEVICE_NAME);
////            if (CONFIGURE_PINPOINT_IN_CODE) {
////                pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
////                pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
////                pinpoint.setEncoderDirections(
////                        GoBildaPinpointDriver.EncoderDirection.FORWARD,
////                        GoBildaPinpointDriver.EncoderDirection.FORWARD
////                );
////            }
////            pinpoint.setPosition(new Pose2D(
////                    DistanceUnit.INCH,
////                    initialPose.position.x,
////                    initialPose.position.y,
////                    AngleUnit.RADIANS,
////                    initialPose.heading.toDouble()
////            ));
////            pinpoint.update();
////        } catch (Exception e) {
////            pinpoint = null; // Falls back to drive.localizer if Pinpoint is named differently
////        }
////
////        parallelTurretAction = new TurretTrackAction(drive);
////
////        // 3. Set drivetrain directions after MecanumDrive
////        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
////        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
////
////        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////
////        cluster.init(hwmap);
////        cluster.sendToDash();
////
////        elapsedTime = new ElapsedTime();
////    }
////
////    public static String currentpose = "currentpose";
////
////    Action runningaction = null;
////
////
////
////
////    public double getrange() {
////        return cluster.getDistance();
////    }
////
////    public void sendDashboardPacket() {
////        TelemetryPacket packet = new TelemetryPacket();
////
////        packet.put("Limelight Distance (in)", cluster.getDistance());
////        packet.put("Limelight Bearing (deg)", cluster.getBearing());
////        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
////        if (parallelTurretAction != null) {
////            packet.put("Pinpoint X (in)", parallelTurretAction.robotX);
////            packet.put("Pinpoint Y (in)", parallelTurretAction.robotY);
////            packet.put("Pinpoint Heading (deg)", parallelTurretAction.robotHeadingDeg);
////            packet.put("Turret Target", parallelTurretAction.debugSafeTarget);
////            packet.put("Virtual LL Dist (in)", parallelTurretAction.debugVirtualLLDist);
////        }
////
////        dash.sendTelemetryPacket(packet);
////    }
//////    public void indicatormath() {
//////        if (dist1.getDistance(DistanceUnit.INCH) < 10) {
//////            indicator = 1;
//////        } else if (dist2.getDistance(DistanceUnit.INCH) < 10) {
//////            indicator = 2;
//////        } else if (dist3.getDistance(DistanceUnit.INCH) < 10) {
//////            indicator = 3;
//////        } else if (dist4.getDistance(DistanceUnit.INCH) < 10) {
//////            indicator = 4;
//////        } else {
//////            indicator = 0; // Reset when no sensor detects an object under 10 inches
//////        }
//////    }
////
////    public void buildtelemetry() {
////        telemetry.addData("slowmode", slowmode);
//////        telemetry.addData("dist1",dist1.getDistance(DistanceUnit.INCH));
//////        telemetry.addData("dist2",dist2.getDistance(DistanceUnit.INCH));
//////        telemetry.addData("dist3",dist3.getDistance(DistanceUnit.INCH));
//////        telemetry.addData("dist4",dist4.getDistance(DistanceUnit.INCH));
////        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
////        telemetry.addData("Pinpoint Connected", (pinpoint != null) ? "YES" : "FALLBACK (drive.localizer)");
////        telemetry.addData("Aimbot", aimbot ? "ODOM + CAM RELOC ACTIVE" : "OFF (Press D-Pad Up)");
////
////        if (parallelTurretAction != null) {
////            telemetry.addLine("=== PINPOINT V2 ODOMETRY + CAMERA RELOCALIZATION ===");
////            telemetry.addData("Reloc State", parallelTurretAction.debugStatus);
////            telemetry.addData("Pinpoint Pose (X, Y, Head)", "(%.1f in, %.1f in, %.1f deg)",
////                    parallelTurretAction.robotX,
////                    parallelTurretAction.robotY,
////                    parallelTurretAction.robotHeadingDeg);
////            if (parallelTurretAction.hasRelocalizedOnce) {
////                telemetry.addData("Last Cam Reloc (X, Y)", "(%.1f in, %.1f in)",
////                        parallelTurretAction.lastCamX,
////                        parallelTurretAction.lastCamY);
////            }
////            telemetry.addData("Target Hive Face", parallelTurretAction.targetingEastFace
////                    ? "EAST FACE (+19.5, 0)"
////                    : "WEST FACE (-19.5, 0)");
////            telemetry.addData("Desired Turret Angle", "%.1f deg", parallelTurretAction.debugDesiredTurretDeg);
////            telemetry.addData("Turret Actual -> Safe Target", "%.1f -> %.1f (Raw: %.1f)",
////                    shootersub.getcurrentPosition(),
////                    parallelTurretAction.debugSafeTarget,
////                    parallelTurretAction.debugRawTarget);
////            telemetry.addData("Odom Shoot Dist / Entry Angle", "%.1f in (LL scale) | %.1f deg",
////                    parallelTurretAction.debugVirtualLLDist,
////                    parallelTurretAction.debugEntryAngleDeg);
////        }
////
////        cluster.telemetry(telemetry);
////        shootersub.telemetry(telemetry);
////        powersub.telemetry(telemetry);
////
////        telemetry.update();
////    }
////
////    boolean touchpadwpressed = false;
////
////    public void dobulk() {
////        imc.checkHasMovedOnInit();
////        cluster.update();
////
////        // Always update Pinpoint odometry every cycle, even when aimbot is off
////        if (parallelTurretAction != null) {
////            parallelTurretAction.updateOdometryAndRelocalize();
////        }
////
////        double y = -opMode.gamepad1.left_stick_y;
////        double x = opMode.gamepad1.left_stick_x * 1.1;
////        double rx = opMode.gamepad1.right_stick_x;
////        boolean touchpadpressed = opMode.gamepad1.touchpad;
////        if (touchpadpressed && !touchpadwpressed) {
////            slowmode = !slowmode;
////        }
////        touchpadwpressed = touchpadpressed;
////        double slowmodemultiplier = 0.5;
////
////        // 1. Alliance Toggle Button (Gamepad 2 Right Stick Click)
////        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
////        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
////            isRedAlliance = !isRedAlliance;
////        }
////        allianceButtonPreviouslyPressed = allianceButtonPressed;
////
////        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
////        double multiplier = 1;
////        if (slowmode) {
////            multiplier = slowmodemultiplier;
////        }
////        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
////        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
////        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
////        double backRightPower = ((y + x - rx) / denominator) * multiplier;
////
////        //indicatormath();
////
//////        if (indicator == 1) {
//////            ledred.on();
//////            ledamber.off();
//////            ledgreen.off();
//////        } else if (indicator == 2 || indicator == 3) {
//////            ledred.off();
//////            ledamber.on();
//////            ledgreen.off();
//////        } else if (indicator == 4) {
//////            ledred.off();
//////            ledamber.off();
//////            ledgreen.on();
//////        } else {
//////            ledred.off();
//////            ledamber.off();
//////            ledgreen.off();
//////        }
////
////
////
////        if (opMode.gamepad2.right_trigger > 0) {
////            powersub.extrapower();
////        } else if (opMode.gamepad2.left_trigger > 0) {
////            powersub.power();
////        } else {
////            powersub.gunidle();
////        }
////        if (opMode.gamepad1.left_trigger > 0) {
////            servos.setRampUP();
////        }
////        if (opMode.gamepad1.right_trigger > 0) {
////            servos.setRampDOWN();
////        }
////        if (opMode.gamepad2.right_bumper) {
////            powersub.allon();
////        } else if (opMode.gamepad1.right_bumper) {
////            powersub.fronton();
////        } else if (opMode.gamepad1.left_bumper) {
////            powersub.intakereverse();
////        } else if (opMode.gamepad2.left_bumper) {
////            powersub.intakereverse();
////        } else {
////            powersub.intakeidle();
////        }
////
////        // Manual Turret Presets (exits aimbot so manual buttons hold position)
////        if (opMode.gamepad2.dpad_down) {
////            aimbot = false;
////            shootersub.shootunlock();
////            shootersub.shootlock(280);
////        }
////        if (opMode.gamepad2.dpad_left) {
////            aimbot = false;
////            shootersub.shootunlock();
////            shootersub.shootlock(180.0);
////        }
////        if (opMode.gamepad2.dpad_right) {
////            aimbot = false;
////            shootersub.shootunlock();
////            shootersub.shootlock(350.0);
////        }
////        if (opMode.gamepad2.a) {
////            aimbot = false;
////            shootersub.shootunlock();
////            shootersub.shootlock(90.0);
////        }
////        if (opMode.gamepad2.x) {
////            servos.setVertBOTTOM();
////        }
////        if (opMode.gamepad2.y) {
////            servos.setVertTOP();
////        }
////
////        if (opMode.gamepad2.dpad_up) {
////            aimbot = true;
////        }
////
////        // 2. Execute Odometry-Driven Aiming (Turret, Hood & Flywheel)
////        if (aimbot && parallelTurretAction != null) {
////            parallelTurretAction.aimFromOdometry();
////        }
////
////        frontLeftMotor.setPower(frontLeftPower);
////        backLeftMotor.setPower(backLeftPower);
////        frontRightMotor.setPower(frontRightPower);
////        backRightMotor.setPower(backRightPower);
////
////        shootersub.update();
////        servos.update();
////        powersub.update();
////        buildtelemetry();
////        sendDashboardPacket();
////    }
////    public void dobulkalt() {
////        imc.checkHasMovedOnInit();
////
////        // Always update Pinpoint odometry every cycle, even when aimbot is off
////        if (parallelTurretAction != null) {
////            parallelTurretAction.updateOdometryAndRelocalize();
////        }
////
////        double y = -opMode.gamepad1.left_stick_y;
////        double x = opMode.gamepad1.left_stick_x * 1.1;
////        double rx = opMode.gamepad1.right_stick_x;
////        boolean touchpadpressed = opMode.gamepad1.touchpad;
////        if (touchpadpressed && !touchpadwpressed) {
////            slowmode = !slowmode;
////        }
////        touchpadwpressed = touchpadpressed;
////        double slowmodemultiplier = 0.5;
////
////        // 1. Alliance Toggle Button (Gamepad 2 Right Stick Click)
////
////        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
////        double multiplier = 1;
////        if (slowmode) {
////            multiplier = slowmodemultiplier;
////        }
////        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
////        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
////        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
////        double backRightPower = ((y + x - rx) / denominator) * multiplier;
////
////        // Manual Turret Presets (exits aimbot so manual buttons hold position)
////
////
////        // 2. Execute Odometry-Driven Aiming (Turret, Hood & Flywheel)
////        if (aimbot && parallelTurretAction != null) {
////            parallelTurretAction.aimFromOdometry();
////        }
////
////        frontLeftMotor.setPower(frontLeftPower);
////        backLeftMotor.setPower(backLeftPower);
////        frontRightMotor.setPower(frontRightPower);
////        backRightMotor.setPower(backRightPower);
////
////        buildtelemetry();
////        sendDashboardPacket();
////    }
////
////    public Action Turn(double angle) {
////        Scribe.getInstance().logData("here");
////        return drive.actionBuilder(drive.localizer.getPose())
////                .turnTo(Math.toRadians(angle + 15)).build();
////    }
////
////    public void lockit(double angle) {
////        TelemetryPacket p = new TelemetryPacket();
////
////        if (angle != 0 && Math.abs(angle) > 20) {
////            Action t = Turn(Math.toRadians(angle));
////
////            if (runningaction != null) {
////                Actions.runBlocking(runningaction);
////                runningaction = null;
////            } else {
////                runningaction = t;
////            }
////            dash.sendTelemetryPacket(p);
////        }
////    }
////
////    /**
////     * Odometry-Driven Turret Controller with Limelight AprilTag Relocalization:
////     * 1. Reads live pose from goBILDA Pinpoint v2 every loop.
////     * 2. Whenever the Limelight detects an alliance AprilTag, computes the robot's true
////     *    field (X, Y) from the known East/West Hive face and relocalizes the Pinpoint.
////     * 3. Aims the turret, sets the hood servo, and scales flywheel speed directly from
////     *    the relocalized Pinpoint pose (including automatic East/West face flipping at X = 0).
////     */
////    public class TurretTrackAction implements Action {
////        private final MecanumDrive rrDrive;
////
////        public double robotX = -48.0;
////        public double robotY = 0.0;
////        public double robotHeadingDeg = 0.0;
////
////        // Software correction offset in case drive.localizer is used without direct Pinpoint access
////        private double fallbackOffsetX = 0.0;
////        private double fallbackOffsetY = 0.0;
////
////        public boolean hasRelocalizedOnce = false;
////        public double lastCamX = 0.0;
////        public double lastCamY = 0.0;
////        public boolean targetingEastFace = false;
////
////        public String debugStatus = "ODOM ACTIVE (WAITING FOR TAG RELOC)";
////        public double debugDesiredTurretDeg = 0.0;
////        public double debugRawTarget = 180.0;
////        public double debugSafeTarget = 180.0;
////        public double debugVirtualLLDist = 85.0;
////        public double debugEntryAngleDeg = 0.0;
////
////        public TurretTrackAction(MecanumDrive rrDrive) {
////            this.rrDrive = rrDrive;
////        }
////
////        private double normalizeDeg(double deg) {
////            while (deg > 180.0) deg -= 360.0;
////            while (deg <= -180.0) deg += 360.0;
////            return deg;
////        }
////
////        // Converts Limelight telemetry distance (80-110 in) to physical floor distance from Hive face
////        private double limelightToPhysicalFaceDist(double llDist) {
////            return Math.max(12.0, PHYS_AT_FACE_IN + (llDist - LL_AT_FACE_IN) * LL_TO_PHYS_SLOPE);
////        }
////
////        // Converts physical floor distance from Hive face back to Limelight scale (80-110 in) for PowerSUB
////        private double physicalFaceToLimelightDist(double physDist) {
////            return Math.max(LL_AT_FACE_IN, LL_AT_FACE_IN + ((physDist - PHYS_AT_FACE_IN) / LL_TO_PHYS_SLOPE));
////        }
////
////        // Wraps +/- 360 if crossing wire limits, then clamps to [TURRET_MIN_POS, TURRET_MAX_POS]
////        private double getSafeTurretTarget(double target) {
////            if (TURRET_FULL_ROTATION > 0) {
////                while (target > TURRET_MAX_POS && (target - TURRET_FULL_ROTATION) >= TURRET_MIN_POS) {
////                    target -= TURRET_FULL_ROTATION;
////                }
////                while (target < TURRET_MIN_POS && (target + TURRET_FULL_ROTATION) <= TURRET_MAX_POS) {
////                    target += TURRET_FULL_ROTATION;
////                }
////            }
////            return Math.max(TURRET_MIN_POS, Math.min(target, TURRET_MAX_POS));
////        }
////
////        /**
////         * Step 1 (Runs every loop): Updates Pinpoint v2 pose and relocalizes (X, Y) whenever
////         * the Limelight sees an alliance AprilTag.
////         */
////        public void updateOdometryAndRelocalize() {
////            // A. Read current pose from goBILDA Pinpoint v2 (or fallback to RoadRunner localizer)
////            if (pinpoint != null) {
////                pinpoint.update();
////                Pose2D ppPose = pinpoint.getPosition();
////                robotX = ppPose.getX(DistanceUnit.INCH);
////                robotY = ppPose.getY(DistanceUnit.INCH);
////                robotHeadingDeg = ppPose.getHeading(AngleUnit.DEGREES);
////            } else if (rrDrive != null) {
////                rrDrive.localizer.update();
////                Pose2d rrPose = rrDrive.localizer.getPose();
////                robotX = rrPose.position.x + fallbackOffsetX;
////                robotY = rrPose.position.y + fallbackOffsetY;
////                robotHeadingDeg = Math.toDegrees(rrPose.heading.toDouble());
////            }
////
////            // B. CAMERA RELOCALIZATION: If Limelight sees alliance tags, correct Pinpoint (X, Y)
////            if (cluster.isAllianceTagDetected(isRedAlliance)) {
////                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
////                double llDist = cluster.getAllianceDistance(isRedAlliance);
////
////                if (llDist > 0) {
////                    double physDistToFace = limelightToPhysicalFaceDist(llDist);
////
////                    // Determine camera's facing angle relative to the robot front
////                    double camRelAngleDeg = CAMERA_YAW_OFFSET_DEG;
////                    if (IS_CAMERA_ON_TURRET) {
////                        double turretRelDeg = ((shootersub.getcurrentPosition() - TURRET_FORWARD_POS)
////                                / TURRET_TICKS_PER_DEG) * TURRET_SIGN;
////                        camRelAngleDeg += turretRelDeg;
////                    }
////
////                    // Field angle of the sight ray from the camera straight to the tag face
////                    double rayFieldAngleRad = Math.toRadians(robotHeadingDeg + camRelAngleDeg + tagBearing);
////
////                    // If ray points West (cos < 0), we are on the East side (+X) looking at the East Face (+19.5, 0).
////                    // If ray points East (cos > 0), we are on the West side (-X) looking at the West Face (-19.5, 0).
////                    boolean seenFaceIsEast = (Math.cos(rayFieldAngleRad) < 0);
////                    double activeFaceX = seenFaceIsEast ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
////                    double activeFaceY = 0.0;
////
////                    // Account for camera mounting offset from robot center
////                    double headingRad = Math.toRadians(robotHeadingDeg);
////                    double camOffsetFieldX = CAMERA_FORWARD_OFFSET_IN * Math.cos(headingRad)
////                            - CAMERA_LATERAL_OFFSET_IN * Math.sin(headingRad);
////                    double camOffsetFieldY = CAMERA_FORWARD_OFFSET_IN * Math.sin(headingRad)
////                            + CAMERA_LATERAL_OFFSET_IN * Math.cos(headingRad);
////
////                    // Compute true robot center (X, Y) on the field from the AprilTag
////                    double camRobotX = activeFaceX - physDistToFace * Math.cos(rayFieldAngleRad) - camOffsetFieldX;
////                    double camRobotY = activeFaceY - physDistToFace * Math.sin(rayFieldAngleRad) - camOffsetFieldY;
////
////                    lastCamX = camRobotX;
////                    lastCamY = camRobotY;
////
////                    // First tag sighting snaps immediately (alpha = 1.0); subsequent sightings blend smoothly
////                    double alpha = hasRelocalizedOnce ? Math.max(0.05, Math.min(1.0, RELOCALIZE_ALPHA)) : 1.0;
////                    double fusedX = robotX + alpha * (camRobotX - robotX);
////                    double fusedY = robotY + alpha * (camRobotY - robotY);
////
////                    // Write relocalized (X, Y) directly into the goBILDA Pinpoint v2 coprocessor
////                    if (pinpoint != null) {
////                        pinpoint.setPosition(new Pose2D(
////                                DistanceUnit.INCH,
////                                fusedX,
////                                fusedY,
////                                AngleUnit.DEGREES,
////                                robotHeadingDeg
////                        ));
////                    } else if (rrDrive != null) {
////                        Pose2d rawRR = rrDrive.localizer.getPose();
////                        fallbackOffsetX = fusedX - rawRR.position.x;
////                        fallbackOffsetY = fusedY - rawRR.position.y;
////                    }
////
////                    robotX = fusedX;
////                    robotY = fusedY;
////                    hasRelocalizedOnce = true;
////                    debugStatus = String.format("CAM RELOCALIZED (TagBrg: %.1f deg)", tagBearing);
////                }
////            } else {
////                debugStatus = hasRelocalizedOnce
////                        ? "PINPOINT ODOM TRACKING (CAM BLIND)"
////                        : "PINPOINT ODOM (UNCALIBRATED - SHOW TAG)";
////            }
////        }
////
////        /**
////         * Step 2 (Runs when aimbot is true): Aims the turret, hood, and flywheel
////         * 100% from the Pinpoint's relocalized (robotX, robotY, robotHeadingDeg).
////         */
////        public void aimFromOdometry() {
////            // 1. Automatically select East (+19.5, 0) or West (-19.5, 0) Hive face based on robotX
////            targetingEastFace = (robotX >= 0.0);
////            double targetFaceX = targetingEastFace ? HIVE_FACE_OFFSET_IN : -HIVE_FACE_OFFSET_IN;
////            double targetFaceY = 0.0;
////
////            // 2. Vector from robot to active Hive face
////            double dx = targetFaceX - robotX;
////            double dy = targetFaceY - robotY;
////
////            // 3. Calculate required turret angle relative to the front of the robot
////            double fieldAngleToTargetDeg = Math.toDegrees(Math.atan2(dy, dx));
////            double desiredTurretRelDeg = normalizeDeg(fieldAngleToTargetDeg - robotHeadingDeg + TURRET_TRIM_DEG);
////            debugDesiredTurretDeg = desiredTurretRelDeg;
////
////            // 4. Convert angle to turret encoder ticks and apply wire-limit wrap/clamp
////            debugRawTarget = TURRET_FORWARD_POS + (desiredTurretRelDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
////            debugSafeTarget = getSafeTurretTarget(debugRawTarget);
////            shootersub.shootlock(debugSafeTarget);
////
////            // 5. Compute distance & entry angle from odometry so shooting works even when camera is blind
////            double physDistToFace = Math.hypot(dx, dy);
////            debugVirtualLLDist = physicalFaceToLimelightDist(physDistToFace);
////            debugEntryAngleDeg = Math.toDegrees(Math.atan2(Math.abs(dy), Math.abs(dx)));
////
////            if (!opMode.gamepad2.x && !opMode.gamepad2.y) {
////                if (debugVirtualLLDist < 90.0) {
////                    servos.setVertMID();
////                } else {
////                    servos.setVertBOTTOM();
////                }
////            }
////
////            if (opMode.gamepad2.right_trigger > 0) {
////                powersub.setPowerByDistance(debugVirtualLLDist, debugEntryAngleDeg);
////            }
////        }
////
////        @Override
////        public boolean run(@NonNull TelemetryPacket packet) {
////            cluster.update();
////            updateOdometryAndRelocalize();
////            aimFromOdometry();
////            shootersub.update();
////            servos.update();
////            powersub.update();
////            return opMode.opModeIsActive();
////        }
////    }
////
////    public Action turretTrackAction() {
////        return parallelTurretAction;
////    }
////
////    public Action turretTrackAction(MecanumDrive rrDrive) {
////        return new TurretTrackAction(rrDrive);
////    }
////}
////!!!
//
//
////package org.firstinspires.ftc.teamcode.HARDWARES;
////
////import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
////import static org.firstinspires.ftc.teamcode.HARDWARES.UPPERPOWERFILE.upperpowerbound;
////
////import com.acmerobotics.dashboard.FtcDashboard;
////import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
////import com.acmerobotics.roadrunner.Action;
////import com.acmerobotics.roadrunner.Pose2d;
////import com.acmerobotics.roadrunner.ftc.Actions;
////import com.qualcomm.hardware.limelightvision.LLResult;
////import com.qualcomm.hardware.limelightvision.Limelight3A;
////import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
////import com.qualcomm.robotcore.hardware.DcMotor;
////import com.qualcomm.robotcore.hardware.DcMotorSimple;
////import com.qualcomm.robotcore.hardware.HardwareMap;
////import com.qualcomm.robotcore.hardware.IMU;
////import com.qualcomm.robotcore.util.ElapsedTime;
////
////import org.firstinspires.ftc.robotcore.external.Telemetry;
////import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
////import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
////import org.firstinspires.ftc.teamcode.SUBS.SHOOTERSUB;
////import org.firstinspires.ftc.teamcode.SUBS.Servosub;
////import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
////import org.firstinspires.ftc.vision.VisionPortal;
////import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
////import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
////import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;
////
////public class HARDWARECONFIG {
////    LLcluster cluster = new LLcluster();
////    //Cluster cluster = new Cluster();
////    boolean slowmode = false;
////    Telemetry telemetry = null;
////    LinearOpMode opMode = null;
////    public SHOOTERSUB shootersub = null;
////    public PowerSUB powersub = null;
////    public Servosub servos = null;
////    //public org.firstinspires.ftc.teamcode.SUBS.ARMSUB armSub = null;
////    DcMotor frontLeftMotor = null;
////    DcMotor backLeftMotor = null;
////    DcMotor frontRightMotor = null;
////    DcMotor backRightMotor = null;
////    Limelight3A limelight = null;
////    public boolean isRedAlliance = true; // Default to Red
////    private boolean allianceButtonPreviouslyPressed = false;
////
////    public LLResult limelightResult = null;
////
////
////    double heading = 0;
////    double distance = 0;
////    Pose2d startPose = null;
////    private IMU imu = null;      // Control/Expansion Hub IMU
////    MecanumDrive drive = null;
////    FtcDashboard dash = null;
////    double x = 0;
////    double y = 0;
////    double indicator = 0;
////    public boolean aimbot = false;
////
////
////    double color = 0;
////
////    //private VisionPortal visionPortal;
////    //private AprilTagProcessor aprilTag;
////    private VisionPortal visionPortal;
////    private AprilTagProcessor aprilTag;
////    private InitMovementController imc = null;
////
////    ElapsedTime elapsedTime = null;
////
////    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
////        initrobot(hwmap, om, auto);
////
////        powersub = new PowerSUB(hwmap);
////
////        shootersub = new SHOOTERSUB();
////        shootersub.init(hwmap);
////
////    }
////
////
////    Action t = null;
////
////    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
////        opMode = om;//
////        telemetry = om.telemetry;
////        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
////        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
////        // armSub = new org.firstinspires.ftc.teamcode.SUBS.ARMSUB(hwmap, auto);
////        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
////        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
////        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
////        backRightMotor = hwmap.dcMotor.get("backRightMotor");
////
////
////        dash = FtcDashboard.getInstance();
////
//////        gunmotorR.setDirection(DcMotorSimple.Direction.REVERSE);
//////        gunmotorL.setDirection(DcMotorSimple.Direction.FORWARD);
////
////        drive = new MecanumDrive(hwmap, (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(0, 0, 0)));
////
////        // t = Turn(1.7);
////
////
////        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
////        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//////        intakeL.setDirection(DcMotorSimple.Direction.REVERSE);
//////        intakeR.setDirection(DcMotorSimple.Direction.FORWARD);
////
////        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////
////        cluster.init(hwmap);
////        cluster.sendToDash();
////
////
//////
////
////        elapsedTime = new ElapsedTime();
////    }
////
////
////    public static String currentpose = "currentpose";
////
////
////    Action runningaction = null;
////
////
////    public void indicatormath() {
////        if (heading <= 0) {
////            indicator = 1;
////        } else if (heading > -0.6) {
////            indicator = 0;
////        }
////    }
////
////    public double getrange() {
////        return cluster.getDistance();
////    }
////
////    public void sendDashboardPacket() {
////        TelemetryPacket packet = new TelemetryPacket();
////
////        // Pass numerical variables to the packet for live graphing
////        packet.put("Limelight Distance (in)", cluster.getDistance());
////        packet.put("Limelight Bearing (deg)", cluster.getBearing());
////        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
////
////        // Dispatch the packet to the dashboard server
////        dash.sendTelemetryPacket(packet);
////    }
////
////
////    public void buildtelemetry() {
////        telemetry.addData("slowmode", slowmode);
////        telemetry.addData("heading", heading);
////        telemetry.addData("distance", distance);
////        telemetry.addData("Power", upperpowerbound);
////        telemetry.addData("x", x);
////        telemetry.addData("y", y);
////        telemetry.addData("indicator", indicator);
////        telemetry.addData("bearing", cluster.getBearing());
////        // --- Limelight Telemetry Section ---
////
////        cluster.telemetry(telemetry); // Calls LLcluster's built-in telemetry!
////        shootersub.telemetry(telemetry);
////        powersub.telemetry(telemetry);
////
////        telemetry.update();
////    }
////
////    boolean touchpadwpressed = false;
////
////
////    public void dobulk() {//
////        imc.checkHasMovedOnInit();
////        cluster.update();
////        //heading = getheadingfromAT();
////        // distance = getrangefromAT();
////        double y = -opMode.gamepad1.left_stick_y; // Remember, Y stick value is reversed
////        double x = opMode.gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
////        double rx = opMode.gamepad1.right_stick_x;
////        boolean touchpadpressed = opMode.gamepad1.touchpad;
////        if (touchpadpressed && !touchpadwpressed) {
////            slowmode = !slowmode;
////        }
////        touchpadwpressed = touchpadpressed;
////        double slowmodemultiplier = 0.5;
////        // 1. Alliance Toggle Button (Press Gamepad 1 Back button to switch Red <-> Blue)
////        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
////        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
////            isRedAlliance = !isRedAlliance;
////        }
////        allianceButtonPreviouslyPressed = allianceButtonPressed;
////
////        // Display current alliance on Driver Station telemetry
////        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
////
////
////        touchpadwpressed = touchpadpressed;
////
////
////        // Denominator is the largest motor power (absolute value) or 1
////        // This ensures all the powers maintain the same ratio,
////        // but only if at least one is out of the range [-1, 1]
////        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
////        double multiplier = 1;
////        if (slowmode) {
////            multiplier = slowmodemultiplier;
////        }
////        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
////        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
////        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
////        double backRightPower = ((y + x - rx) / denominator) * multiplier;
//////        double gunmotorPower = Range.clip(opMode.gamepad1.right_trigger, -1, 1);
//////        double gunmotorPowerL = gunmotorPower;
////
////
////        double armpower = 0;
////
////
//////
//////! -0.65, -0.4 0.5, 0.4 FIX
////        if (heading >= -0.65 && heading <= -0.4) {
////            indicator = 1;
////        } else if (heading >= 0.4 && heading <= 0.5) {
////            indicator = 1;
////        } else {
////            indicator = 0;
////        }
////        if (opMode.gamepad2.right_trigger > 0) {
////            powersub.extrapower();
////        } else if (opMode.gamepad2.left_trigger > 0) {
////            powersub.power();
////        } else {
////            powersub.gunidle();
////        }
////        if (opMode.gamepad1.left_trigger > 0) {
////            servos.setRampUP();
////        }
////        if (opMode.gamepad1.right_trigger > 0) {
////            servos.setRampDOWN();
////        }
////        if (opMode.gamepad2.right_bumper) {
////            powersub.allon();
////        } else if (opMode.gamepad1.right_bumper) {
////            powersub.fronton();
////        } else if (opMode.gamepad1.left_bumper) {
////            powersub.intakereverse();
////        } else if (opMode.gamepad2.left_bumper) {
////            powersub.intakereverse();
////        }else {
////            powersub.intakeidle();
////        }
//////        if (opMode.gamepad1.dpad_up) {
//////            shootersub.shootlock(cluster.getRange());
//////        }
////        if (opMode.gamepad2.dpad_down) {
////            shootersub.shootunlock();
////            shootersub.shootlock(280);
////        }
////        if (opMode.gamepad2.dpad_left) {
////            shootersub.shootunlock();
////            shootersub.shootlock(180.0);
////        }
////        if (opMode.gamepad2.dpad_right) {
////            shootersub.shootunlock();
////            shootersub.shootlock(350.0);
////        }
////        if (opMode.gamepad2.a) {
////            shootersub.shootunlock();
////            shootersub.shootlock(90.0);
////        }
////        if (opMode.gamepad2.x) {
////            servos.setVertBOTTOM();
////        }
////
////
//////        if (opMode.gamepad1.left_stick_button){
//////            shootersub.setVert(-0.5);
//////        }else if (opMode.gamepad1.right_stick_button){
//////            shootersub.setVert(0.5);
//////        }
////
////
////        if (opMode.gamepad2.y) {
////            servos.setVertTOP();
////        }
//////        if (opMode.gamepad1.b) { // Hold button to auto-aim
//////
//////            // Check if the camera actually sees the tag right now
//////            if (cluster.isTagDetected()) {
//////
//////                // Get the horizontal offset (you must add this method to your Cluster class)
//////                if (cluster.getDistance() > 5) {
//////                    double newupTarget = cluster.getDistance() + 100;
//////                    shootersub.uplock(newupTarget);
//////                }
//////
//////                // Calculate the new absolute target: Current Position + Offset
//////
//////                // Command the PIDF to hold this new position
//////
//////            } else {
//////                // Optional: If it loses sight of the tag, stay where it is,
//////                // or return to a default center position (e.g., 0.0)
//////                shootersub.uplock(100.0);
//////            }
//////        }
////        if (opMode.gamepad2.dpad_up) {
////            aimbot = true;
////        }
////        // 2. Unified Aimbot Loop using Alliance Filtering
////        if (aimbot) {
////            // Check specifically for tags matching our alliance
////            if (cluster.isAllianceTagDetected(isRedAlliance)) {
////
////                // A. Horizontal Turret Tracking
////                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
////                if (Math.abs(tagBearing) > 0.0) {
////                    double newTarget = shootersub.getcurrentPosition() - (tagBearing * 0.9);//0.7
////                    shootersub.shootlock(newTarget);
////                }
////
////                // B. Distance-Based Hood Servo Adjustment
////                double currentDist = cluster.getAllianceDistance(isRedAlliance);
////                double entryAngle = cluster.getAllianceEntryAngle(isRedAlliance); // <-- ADD THIS LINE
////
//////                if (currentDist >= 100) {
//////                    servos.setVertBOTTOM();
//////                } else if (currentDist >= 90) {
//////                    servos.setVertBOTTOM();
//////                } else if (currentDist >= 80){
//////                    servos.setVertMID();
//////                }
////                if (currentDist <90){
////                    servos.setVertMID();
////                } else{
////                    servos.setVertBOTTOM();
////                }
////
////                if (opMode.gamepad2.right_trigger > 0) {
////                    powersub.setPowerByDistance(currentDist, entryAngle); // Scales power based on Limelight distance
////                } else {
////                    powersub.gunidle(); // Turns off/idles the flywheels when you let go
////                }
////            }
////        }
////
////        frontLeftMotor.setPower(frontLeftPower);
////        backLeftMotor.setPower(backLeftPower);
////        frontRightMotor.setPower(frontRightPower);
////        backRightMotor.setPower(backRightPower);
////
////        //if (imc.hasMovedOnInit()){
////        //  shootersub.update();
////
////        //}
////        shootersub.update();
////        servos.update();
////        powersub.update();
////        buildtelemetry();
////        sendDashboardPacket();
////
////    }
////
////    public Action Turn(double angle) {
////        Scribe.getInstance().logData("here");
////        return drive.actionBuilder(drive.localizer.getPose())
////                .turnTo(Math.toRadians(angle + 15)).build();
////    }
////
////    public void lockit(double angle) {
////        TelemetryPacket p = new TelemetryPacket();
////
////
//////        Scribe.getInstance().logData(angle);
////        if (angle != 0 && Math.abs(angle) > 20) {
////            Action t = Turn(Math.toRadians(angle));
////
////
////            if (runningaction != null) {
//////                runningaction.preview(p.fieldOverlay());
////                Actions.runBlocking(runningaction);
////                runningaction = null;
//////                runningaction.run(p);
//////                if (!runningaction.run(p)) {
//////                    Scribe.getInstance().logData("true");
//////                    runningaction = null;
//////                }
////
////            } else {
////                runningaction = t;
////            }
////            dash.sendTelemetryPacket(p);
////        }
////    }
////}
////
