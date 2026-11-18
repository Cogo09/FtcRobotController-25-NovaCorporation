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
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
import org.firstinspires.ftc.teamcode.SUBS.SHOOTERSUB;
import org.firstinspires.ftc.teamcode.SUBS.Servosub;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;

@Config
public class HARDWARECONFIG {
    LLcluster cluster = new LLcluster();
    boolean slowmode = false;
    Telemetry telemetry = null;
    LinearOpMode opMode = null;
    public SHOOTERSUB shootersub = null;
    public PowerSUB powersub = null;
    public Servosub servos = null;
    DcMotor frontLeftMotor = null;
    DcMotor backLeftMotor = null;
    DcMotor frontRightMotor = null;
    DcMotor backRightMotor = null;
    Limelight3A limelight = null;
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
    // TUNABLE TURRET & ODOMETRY VARIABLES (Editable live in FTC Dashboard)
    // =========================================================================
    public static double TURRET_TICKS_PER_DEG = 0.9;    // Your proven 0.9 gain
    public static double TURRET_MIN_POS = 0.0;          // Lower wire limit (keep 0.0 so 90-180 isn't blocked)
    public static double TURRET_MAX_POS = 425.0;        // Upper wire limit
    public static double TURRET_FULL_ROTATION = 360.0;  // Ticks in 1 full 360-deg turret rotation
    public static double TURRET_FORWARD_POS = 180.0;    // Turret pos when facing robot front (used for 2D drive compensation)
    public static int ODOM_ROTATION_SIGN = -1;          // Flip between -1 and 1 if blind rotation turns the wrong way
    public static boolean ENABLE_2D_DRIVE_COMP = true;  // True = compensates for driving/under-Hive; False = spin hold only
    public static double HIVE_CROSS_DIST_IN = 45.0;     // Forward inches from last tag sight to trigger under-Hive flip

    private TurretTrackAction parallelTurretAction = null;

    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
        initrobot(hwmap, om, auto);

        powersub = new PowerSUB(hwmap);

        shootersub = new SHOOTERSUB();
        shootersub.init(hwmap);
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

        // 1. Initialize MecanumDrive FIRST (matches your original working initrobot order!)
        drive = new MecanumDrive(hwmap, (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(0, 0, 0)));
        parallelTurretAction = new TurretTrackAction(drive);

        // 2. Set motor directions AFTER MecanumDrive so TeleOp directions are never overwritten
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

    public static String currentpose = "currentpose";

    Action runningaction = null;

    public void indicatormath() {
        if (heading <= 0) {
            indicator = 1;
        } else if (heading > -0.6) {
            indicator = 0;
        }
    }

    public double getrange() {
        return cluster.getDistance();
    }

    public void sendDashboardPacket() {
        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Limelight Distance (in)", cluster.getDistance());
        packet.put("Limelight Bearing (deg)", cluster.getBearing());
        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
        if (parallelTurretAction != null) {
            packet.put("Turret Target", parallelTurretAction.debugTarget);
            packet.put("RR Heading Deg", parallelTurretAction.debugHeadingDeg);
        }

        dash.sendTelemetryPacket(packet);
    }

    public void buildtelemetry() {
        telemetry.addData("slowmode", slowmode);
        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
        telemetry.addData("Aimbot", aimbot ? "ACTIVE" : "OFF");

        if (parallelTurretAction != null) {
            telemetry.addData("Tracker State", parallelTurretAction.debugStatus);
            telemetry.addData("Turret Actual -> Target", "%.1f -> %.1f",
                    shootersub.getcurrentPosition(),
                    parallelTurretAction.debugTarget);
            telemetry.addData("RR Pose (X, Y, Head)", "(%.1f, %.1f, %.1f deg)",
                    parallelTurretAction.debugPosX,
                    parallelTurretAction.debugPosY,
                    parallelTurretAction.debugHeadingDeg);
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

        double y = -opMode.gamepad1.left_stick_y;
        double x = opMode.gamepad1.left_stick_x * 1.1;
        double rx = opMode.gamepad1.right_stick_x;
        boolean touchpadpressed = opMode.gamepad1.touchpad;
        if (touchpadpressed && !touchpadwpressed) {
            slowmode = !slowmode;
        }
        touchpadwpressed = touchpadpressed;
        double slowmodemultiplier = 0.5;

        // 1. Alliance Toggle Button
        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
            isRedAlliance = !isRedAlliance;
            if (parallelTurretAction != null) {
                parallelTurretAction.resetAnchor();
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

        if (heading >= -0.65 && heading <= -0.4) {
            indicator = 1;
        } else if (heading >= 0.4 && heading <= 0.5) {
            indicator = 1;
        } else {
            indicator = 0;
        }

        if (opMode.gamepad2.right_trigger > 0) {
            powersub.extrapower();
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

        // Manual D-Pad Turret Presets (turns off aimbot so manual buttons aren't overwritten)
        if (opMode.gamepad2.dpad_down) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(280);
        }
        if (opMode.gamepad2.dpad_left) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(180.0);
        }
        if (opMode.gamepad2.dpad_right) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(350.0);
        }
        if (opMode.gamepad2.a) {
            aimbot = false;
            shootersub.shootunlock();
            shootersub.shootlock(90.0);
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

        // 2. Unified Aimbot Loop (Proven Camera Lock + Relative Odometry Fallback)
        if (aimbot) {
            if (parallelTurretAction != null) {
                parallelTurretAction.step();
            }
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
     * Uses your exact proven camera lock when tags are visible, and seamlessly holds the
     * turret on target using relative RoadRunner odometry changes when tags are out of view.
     */
    public class TurretTrackAction implements Action {
        private final MecanumDrive rrDrive;

        private boolean hasAnchor = false;
        private double lockedTurretPos = 180.0;
        private double lockedPosX = 0.0;
        private double lockedPosY = 0.0;
        private double lockedHeadingDeg = 0.0;
        private double lockedSightFieldAngleRad = 0.0;
        private double lastDist = 85.0;
        private double lastEntryAngle = 0.0;

        public String debugStatus = "WAITING FOR TAG";
        public double debugTarget = 180.0;
        public double debugPosX = 0.0;
        public double debugPosY = 0.0;
        public double debugHeadingDeg = 0.0;

        public TurretTrackAction(MecanumDrive rrDrive) {
            this.rrDrive = rrDrive;
        }

        public void resetAnchor() {
            hasAnchor = false;
            debugStatus = "ANCHOR RESET";
        }

        private double normalizeDeg(double deg) {
            while (deg > 180.0) deg -= 360.0;
            while (deg <= -180.0) deg += 360.0;
            return deg;
        }

        // Wraps +/- 360 if crossing wire limits, then clamps to [TURRET_MIN_POS, TURRET_MAX_POS]
        private double getSafeTurretTarget(double target) {
            if (TURRET_FULL_ROTATION > 0) {
                while (target > TURRET_MAX_POS && (target - TURRET_FULL_ROTATION) >= TURRET_MIN_POS) {
                    target -= TURRET_FULL_ROTATION;
                }
                while (target < TURRET_MIN_POS && (target + TURRET_FULL_ROTATION) <= TURRET_MAX_POS) {
                    target += TURRET_FULL_ROTATION;
                }
            }
            return Math.max(TURRET_MIN_POS, Math.min(target, TURRET_MAX_POS));
        }

        public void step() {
            // 1. Update RoadRunner odometry pose
            if (rrDrive != null) {
                rrDrive.localizer.update();
                Pose2d pose = rrDrive.localizer.getPose();
                debugPosX = pose.position.x;
                debugPosY = pose.position.y;
                debugHeadingDeg = Math.toDegrees(pose.heading.toDouble());
            }

            // 2A. CAMERA SEES ALLIANCE TAG: Run your EXACT original working camera lock!
            if (cluster.isAllianceTagDetected(isRedAlliance)) {
                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
                double newTarget = shootersub.getcurrentPosition();

                if (Math.abs(tagBearing) > 0.0) {
                    newTarget = shootersub.getcurrentPosition() - (tagBearing * TURRET_TICKS_PER_DEG);
                    debugTarget = getSafeTurretTarget(newTarget);
                    shootersub.shootlock(debugTarget);
                }

                double currentDist = cluster.getAllianceDistance(isRedAlliance);
                double entryAngle = cluster.getAllianceEntryAngle(isRedAlliance);
                lastDist = currentDist;
                lastEntryAngle = entryAngle;

                // Save snapshot of where the robot & turret were at this exact camera lock
                lockedTurretPos = debugTarget;
                lockedPosX = debugPosX;
                lockedPosY = debugPosY;
                lockedHeadingDeg = debugHeadingDeg;

                double turretRelAngleDeg = ((lockedTurretPos - TURRET_FORWARD_POS) / TURRET_TICKS_PER_DEG) * ODOM_ROTATION_SIGN;
                lockedSightFieldAngleRad = Math.toRadians(lockedHeadingDeg + turretRelAngleDeg);
                hasAnchor = true;

                debugStatus = String.format("CAM LOCK (Brg: %.1f)", tagBearing);

                if (currentDist < 90) {
                    servos.setVertMID();
                } else {
                    servos.setVertBOTTOM();
                }

                if (opMode.gamepad2.right_trigger > 0) {
                    powersub.setPowerByDistance(currentDist, entryAngle);
                }
            }
            // 2B. CAMERA CANNOT SEE TAG: Hold target using relative odometry change since last lock
            else if (hasAnchor) {
                // How much did the robot chassis rotate since the camera last saw the tag?
                double deltaHeadingDeg = normalizeDeg(debugHeadingDeg - lockedHeadingDeg);
                double translationAngleOffsetDeg = 0.0;

                if (ENABLE_2D_DRIVE_COMP) {
                    // How many inches did the robot drive along vs. sideways to the sightline?
                    double dx = debugPosX - lockedPosX;
                    double dy = debugPosY - lockedPosY;

                    double forwardAlongSight = dx * Math.cos(lockedSightFieldAngleRad) + dy * Math.sin(lockedSightFieldAngleRad);
                    double strafeAcrossSight = -dx * Math.sin(lockedSightFieldAngleRad) + dy * Math.cos(lockedSightFieldAngleRad);

                    double remainingDistToHive = HIVE_CROSS_DIST_IN - forwardAlongSight;
                    translationAngleOffsetDeg = Math.toDegrees(Math.atan2(-strafeAcrossSight, remainingDistToHive));
                }

                // Move turret from its last verified camera lock by the exact odometry angle change
                double totalAngleChangeDeg = normalizeDeg(translationAngleOffsetDeg - deltaHeadingDeg);
                double blindTarget = lockedTurretPos + (totalAngleChangeDeg * TURRET_TICKS_PER_DEG * ODOM_ROTATION_SIGN);

                debugTarget = getSafeTurretTarget(blindTarget);
                shootersub.shootlock(debugTarget);
                debugStatus = String.format("BLIND HOLD (dHead: %.1f)", deltaHeadingDeg);

                if (lastDist < 90) {
                    servos.setVertMID();
                } else {
                    servos.setVertBOTTOM();
                }

                if (opMode.gamepad2.right_trigger > 0) {
                    powersub.setPowerByDistance(lastDist, lastEntryAngle);
                }
            } else {
                debugStatus = "WAITING FOR FIRST TAG";
            }
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            cluster.update();
            step();
            shootersub.update();
            servos.update();
            powersub.update();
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
//!!!


//package org.firstinspires.ftc.teamcode.HARDWARES;
//
//import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
//import static org.firstinspires.ftc.teamcode.HARDWARES.UPPERPOWERFILE.upperpowerbound;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.Action;
//import com.acmerobotics.roadrunner.Pose2d;
//import com.acmerobotics.roadrunner.ftc.Actions;
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.hardware.limelightvision.Limelight3A;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.IMU;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.teamcode.SUBS.LLcluster;
//import org.firstinspires.ftc.teamcode.SUBS.PowerSUB;
//import org.firstinspires.ftc.teamcode.SUBS.SHOOTERSUB;
//import org.firstinspires.ftc.teamcode.SUBS.Servosub;
//import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;
//import org.gentrifiedApps.gentrifiedAppsUtil.controllers.initMovement.InitMovementController;
//
//public class HARDWARECONFIG {
//    LLcluster cluster = new LLcluster();
//    //Cluster cluster = new Cluster();
//    boolean slowmode = false;
//    Telemetry telemetry = null;
//    LinearOpMode opMode = null;
//    public SHOOTERSUB shootersub = null;
//    public PowerSUB powersub = null;
//    public Servosub servos = null;
//    //public org.firstinspires.ftc.teamcode.SUBS.ARMSUB armSub = null;
//    DcMotor frontLeftMotor = null;
//    DcMotor backLeftMotor = null;
//    DcMotor frontRightMotor = null;
//    DcMotor backRightMotor = null;
//    Limelight3A limelight = null;
//    public boolean isRedAlliance = true; // Default to Red
//    private boolean allianceButtonPreviouslyPressed = false;
//
//    public LLResult limelightResult = null;
//
//
//    double heading = 0;
//    double distance = 0;
//    Pose2d startPose = null;
//    private IMU imu = null;      // Control/Expansion Hub IMU
//    MecanumDrive drive = null;
//    FtcDashboard dash = null;
//    double x = 0;
//    double y = 0;
//    double indicator = 0;
//    public boolean aimbot = false;
//
//
//    double color = 0;
//
//    //private VisionPortal visionPortal;
//    //private AprilTagProcessor aprilTag;
//    private VisionPortal visionPortal;
//    private AprilTagProcessor aprilTag;
//    private InitMovementController imc = null;
//
//    ElapsedTime elapsedTime = null;
//
//    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
//        initrobot(hwmap, om, auto);
//
//        powersub = new PowerSUB(hwmap);
//
//        shootersub = new SHOOTERSUB();
//        shootersub.init(hwmap);
//
//    }
//
//
//    Action t = null;
//
//    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
//        opMode = om;//
//        telemetry = om.telemetry;
//        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
//        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
//        // armSub = new org.firstinspires.ftc.teamcode.SUBS.ARMSUB(hwmap, auto);
//        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
//        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
//        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
//        backRightMotor = hwmap.dcMotor.get("backRightMotor");
//
//
//        dash = FtcDashboard.getInstance();
//
////        gunmotorR.setDirection(DcMotorSimple.Direction.REVERSE);
////        gunmotorL.setDirection(DcMotorSimple.Direction.FORWARD);
//
//        drive = new MecanumDrive(hwmap, (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(0, 0, 0)));
//
//        // t = Turn(1.7);
//
//
//        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
////        intakeL.setDirection(DcMotorSimple.Direction.REVERSE);
////        intakeR.setDirection(DcMotorSimple.Direction.FORWARD);
//
//        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        cluster.init(hwmap);
//        cluster.sendToDash();
//
//
////
//
//        elapsedTime = new ElapsedTime();
//    }
//
//
//    public static String currentpose = "currentpose";
//
//
//    Action runningaction = null;
//
//
//    public void indicatormath() {
//        if (heading <= 0) {
//            indicator = 1;
//        } else if (heading > -0.6) {
//            indicator = 0;
//        }
//    }
//
//    public double getrange() {
//        return cluster.getDistance();
//    }
//
//    public void sendDashboardPacket() {
//        TelemetryPacket packet = new TelemetryPacket();
//
//        // Pass numerical variables to the packet for live graphing
//        packet.put("Limelight Distance (in)", cluster.getDistance());
//        packet.put("Limelight Bearing (deg)", cluster.getBearing());
//        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);
//
//        // Dispatch the packet to the dashboard server
//        dash.sendTelemetryPacket(packet);
//    }
//
//
//    public void buildtelemetry() {
//        telemetry.addData("slowmode", slowmode);
//        telemetry.addData("heading", heading);
//        telemetry.addData("distance", distance);
//        telemetry.addData("Power", upperpowerbound);
//        telemetry.addData("x", x);
//        telemetry.addData("y", y);
//        telemetry.addData("indicator", indicator);
//        telemetry.addData("bearing", cluster.getBearing());
//        // --- Limelight Telemetry Section ---
//
//        cluster.telemetry(telemetry); // Calls LLcluster's built-in telemetry!
//        shootersub.telemetry(telemetry);
//        powersub.telemetry(telemetry);
//
//        telemetry.update();
//    }
//
//    boolean touchpadwpressed = false;
//
//
//    public void dobulk() {//
//        imc.checkHasMovedOnInit();
//        cluster.update();
//        //heading = getheadingfromAT();
//        // distance = getrangefromAT();
//        double y = -opMode.gamepad1.left_stick_y; // Remember, Y stick value is reversed
//        double x = opMode.gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
//        double rx = opMode.gamepad1.right_stick_x;
//        boolean touchpadpressed = opMode.gamepad1.touchpad;
//        if (touchpadpressed && !touchpadwpressed) {
//            slowmode = !slowmode;
//        }
//        touchpadwpressed = touchpadpressed;
//        double slowmodemultiplier = 0.5;
//        // 1. Alliance Toggle Button (Press Gamepad 1 Back button to switch Red <-> Blue)
//        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
//        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
//            isRedAlliance = !isRedAlliance;
//        }
//        allianceButtonPreviouslyPressed = allianceButtonPressed;
//
//        // Display current alliance on Driver Station telemetry
//        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");
//
//
//        touchpadwpressed = touchpadpressed;
//
//
//        // Denominator is the largest motor power (absolute value) or 1
//        // This ensures all the powers maintain the same ratio,
//        // but only if at least one is out of the range [-1, 1]
//        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
//        double multiplier = 1;
//        if (slowmode) {
//            multiplier = slowmodemultiplier;
//        }
//        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
//        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
//        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
//        double backRightPower = ((y + x - rx) / denominator) * multiplier;
////        double gunmotorPower = Range.clip(opMode.gamepad1.right_trigger, -1, 1);
////        double gunmotorPowerL = gunmotorPower;
//
//
//        double armpower = 0;
//
//
////
////! -0.65, -0.4 0.5, 0.4 FIX
//        if (heading >= -0.65 && heading <= -0.4) {
//            indicator = 1;
//        } else if (heading >= 0.4 && heading <= 0.5) {
//            indicator = 1;
//        } else {
//            indicator = 0;
//        }
//        if (opMode.gamepad2.right_trigger > 0) {
//            powersub.extrapower();
//        } else if (opMode.gamepad2.left_trigger > 0) {
//            powersub.power();
//        } else {
//            powersub.gunidle();
//        }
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
//        }else {
//            powersub.intakeidle();
//        }
////        if (opMode.gamepad1.dpad_up) {
////            shootersub.shootlock(cluster.getRange());
////        }
//        if (opMode.gamepad2.dpad_down) {
//            shootersub.shootunlock();
//            shootersub.shootlock(280);
//        }
//        if (opMode.gamepad2.dpad_left) {
//            shootersub.shootunlock();
//            shootersub.shootlock(180.0);
//        }
//        if (opMode.gamepad2.dpad_right) {
//            shootersub.shootunlock();
//            shootersub.shootlock(350.0);
//        }
//        if (opMode.gamepad2.a) {
//            shootersub.shootunlock();
//            shootersub.shootlock(90.0);
//        }
//        if (opMode.gamepad2.x) {
//            servos.setVertBOTTOM();
//        }
//
//
////        if (opMode.gamepad1.left_stick_button){
////            shootersub.setVert(-0.5);
////        }else if (opMode.gamepad1.right_stick_button){
////            shootersub.setVert(0.5);
////        }
//
//
//        if (opMode.gamepad2.y) {
//            servos.setVertTOP();
//        }
////        if (opMode.gamepad1.b) { // Hold button to auto-aim
////
////            // Check if the camera actually sees the tag right now
////            if (cluster.isTagDetected()) {
////
////                // Get the horizontal offset (you must add this method to your Cluster class)
////                if (cluster.getDistance() > 5) {
////                    double newupTarget = cluster.getDistance() + 100;
////                    shootersub.uplock(newupTarget);
////                }
////
////                // Calculate the new absolute target: Current Position + Offset
////
////                // Command the PIDF to hold this new position
////
////            } else {
////                // Optional: If it loses sight of the tag, stay where it is,
////                // or return to a default center position (e.g., 0.0)
////                shootersub.uplock(100.0);
////            }
////        }
//        if (opMode.gamepad2.dpad_up) {
//            aimbot = true;
//        }
//        // 2. Unified Aimbot Loop using Alliance Filtering
//        if (aimbot) {
//            // Check specifically for tags matching our alliance
//            if (cluster.isAllianceTagDetected(isRedAlliance)) {
//
//                // A. Horizontal Turret Tracking
//                double tagBearing = cluster.getAllianceBearing(isRedAlliance);
//                if (Math.abs(tagBearing) > 0.0) {
//                    double newTarget = shootersub.getcurrentPosition() - (tagBearing * 0.9);//0.7
//                    shootersub.shootlock(newTarget);
//                }
//
//                // B. Distance-Based Hood Servo Adjustment
//                double currentDist = cluster.getAllianceDistance(isRedAlliance);
//                double entryAngle = cluster.getAllianceEntryAngle(isRedAlliance); // <-- ADD THIS LINE
//
////                if (currentDist >= 100) {
////                    servos.setVertBOTTOM();
////                } else if (currentDist >= 90) {
////                    servos.setVertBOTTOM();
////                } else if (currentDist >= 80){
////                    servos.setVertMID();
////                }
//                if (currentDist <90){
//                    servos.setVertMID();
//                } else{
//                    servos.setVertBOTTOM();
//                }
//
//                if (opMode.gamepad2.right_trigger > 0) {
//                    powersub.setPowerByDistance(currentDist, entryAngle); // Scales power based on Limelight distance
//                } else {
//                    powersub.gunidle(); // Turns off/idles the flywheels when you let go
//                }
//            }
//        }
//
//        frontLeftMotor.setPower(frontLeftPower);
//        backLeftMotor.setPower(backLeftPower);
//        frontRightMotor.setPower(frontRightPower);
//        backRightMotor.setPower(backRightPower);
//
//        //if (imc.hasMovedOnInit()){
//        //  shootersub.update();
//
//        //}
//        shootersub.update();
//        servos.update();
//        powersub.update();
//        buildtelemetry();
//        sendDashboardPacket();
//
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
//
////        Scribe.getInstance().logData(angle);
//        if (angle != 0 && Math.abs(angle) > 20) {
//            Action t = Turn(Math.toRadians(angle));
//
//
//            if (runningaction != null) {
////                runningaction.preview(p.fieldOverlay());
//                Actions.runBlocking(runningaction);
//                runningaction = null;
////                runningaction.run(p);
////                if (!runningaction.run(p)) {
////                    Scribe.getInstance().logData("true");
////                    runningaction = null;
////                }
//
//            } else {
//                runningaction = t;
//            }
//            dash.sendTelemetryPacket(p);
//        }
//    }
//}
//
