package org.firstinspires.ftc.teamcode.HARDWARES;

import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
import static org.firstinspires.ftc.teamcode.HARDWARES.UPPERPOWERFILE.upperpowerbound;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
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

public class HARDWARECONFIG {
    LLcluster cluster = new LLcluster();
    //Cluster cluster = new Cluster();
    boolean slowmode = false;
    Telemetry telemetry = null;
    LinearOpMode opMode = null;
    public SHOOTERSUB shootersub = null;
    public PowerSUB powersub = null;
    public Servosub servos = null;
    //public org.firstinspires.ftc.teamcode.SUBS.ARMSUB armSub = null;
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
    private IMU imu = null;      // Control/Expansion Hub IMU
    MecanumDrive drive = null;
    FtcDashboard dash = null;
    double x = 0;
    double y = 0;
    double indicator = 0;
    public boolean aimbot = false;


    double color = 0;

    //private VisionPortal visionPortal;
    //private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private InitMovementController imc = null;

    ElapsedTime elapsedTime = null;

    // RoadRunner + Limelight parallel turret tracking constants
    public static double TURRET_TICKS_PER_DEG = 0.9;
    public static double CAMERA_LATENCY_SEC = 0.025;
    public static int TURRET_SIGN = -1;                  // Flip to -1 if blind odometry tracking turns the wrong way
    public static double HIVE_FACE_OFFSET_IN = 19.5;    // Physical distance from Hive center (0,0) to East/West Cell face

    // Turret wire-protection soft limits (tune to match your physical hard stops)
    public static double TURRET_MIN_POS = 0;          // Lowest safe turret position before wire stop
    public static double TURRET_MAX_POS = 190;        // Highest safe turret position before wire stop
    public static double TURRET_FULL_ROTATION = 360;  // Turret units per 1 full 360-degree revolution

    private TurretTrackAction parallelTurretAction = null;

    public HARDWARECONFIG(LinearOpMode om, HardwareMap hwmap, Boolean auto) {
        initrobot(hwmap, om, auto);

        powersub = new PowerSUB(hwmap);

        shootersub = new SHOOTERSUB();
        shootersub.init(hwmap);

    }


    Action t = null;

    void initrobot(HardwareMap hwmap, LinearOpMode om, Boolean auto) {
        opMode = om;//
        telemetry = om.telemetry;
        imc = new InitMovementController(opMode.gamepad2, opMode.gamepad1);
        servos = new org.firstinspires.ftc.teamcode.SUBS.Servosub(hwmap);
        // armSub = new org.firstinspires.ftc.teamcode.SUBS.ARMSUB(hwmap, auto);
        frontLeftMotor = hwmap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hwmap.dcMotor.get("backLeftMotor");
        frontRightMotor = hwmap.dcMotor.get("frontRightMotor");
        backRightMotor = hwmap.dcMotor.get("backRightMotor");


        dash = FtcDashboard.getInstance();

//        gunmotorR.setDirection(DcMotorSimple.Direction.REVERSE);
//        gunmotorL.setDirection(DcMotorSimple.Direction.FORWARD);

        drive = new MecanumDrive(hwmap, (Pose2d) blackboard.getOrDefault(currentpose, new Pose2d(0, 0, 0)));
        parallelTurretAction = new TurretTrackAction(drive);

        // t = Turn(1.7);


        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeL.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeR.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        cluster.init(hwmap);
        cluster.sendToDash();


//

        elapsedTime = new ElapsedTime();
    }


    public static String currentpose = "currentpose";


    Action runningaction = null;




    public double getrange() {
        return cluster.getDistance();
    }

    public void sendDashboardPacket() {
        TelemetryPacket packet = new TelemetryPacket();

        // Pass numerical variables to the packet for live graphing
        packet.put("Limelight Distance (in)", cluster.getDistance());
        packet.put("Limelight Bearing (deg)", cluster.getBearing());
        packet.put("Target Tag Detected", cluster.isTagDetected() ? 1 : 0);

        // Dispatch the packet to the dashboard server
        dash.sendTelemetryPacket(packet);
    }


    public void buildtelemetry() {
        telemetry.addData("slowmode", slowmode);
        telemetry.addData("heading", heading);
        telemetry.addData("distance", distance);
        telemetry.addData("Power", upperpowerbound);
        telemetry.addData("x", x);
        telemetry.addData("y", y);
        telemetry.addData("indicator", indicator);
        telemetry.addData("bearing", cluster.getBearing());
        // --- Limelight Telemetry Section ---

        cluster.telemetry(telemetry); // Calls LLcluster's built-in telemetry!
        shootersub.telemetry(telemetry);
        powersub.telemetry(telemetry);

        telemetry.update();
    }

    boolean touchpadwpressed = false;


    public void dobulk() {//
        imc.checkHasMovedOnInit();
        cluster.update();
        //heading = getheadingfromAT();
        // distance = getrangefromAT();
        double y = -opMode.gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = opMode.gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
        double rx = opMode.gamepad1.right_stick_x;
        boolean touchpadpressed = opMode.gamepad1.touchpad;
        if (touchpadpressed && !touchpadwpressed) {
            slowmode = !slowmode;
        }
        touchpadwpressed = touchpadpressed;
        double slowmodemultiplier = 0.5;
        // 1. Alliance Toggle Button (Press Gamepad 1 Back button to switch Red <-> Blue)
        boolean allianceButtonPressed = opMode.gamepad2.rightStickButtonWasPressed();
        if (allianceButtonPressed && !allianceButtonPreviouslyPressed) {
            isRedAlliance = !isRedAlliance;
            if (parallelTurretAction != null) {
                parallelTurretAction.resetAnchor();
            }
        }
        allianceButtonPreviouslyPressed = allianceButtonPressed;

        // Display current alliance on Driver Station telemetry
        telemetry.addData("Alliance Mode", isRedAlliance ? "RED ALLIANCE" : "BLUE ALLIANCE");


        touchpadwpressed = touchpadpressed;


        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio,
        // but only if at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double multiplier = 1;
        if (slowmode) {
            multiplier = slowmodemultiplier;
        }
        double frontLeftPower = ((y + x + rx) / denominator) * multiplier;
        double backLeftPower = ((y - x + rx) / denominator) * multiplier;
        double frontRightPower = ((y - x - rx) / denominator) * multiplier;
        double backRightPower = ((y + x - rx) / denominator) * multiplier;
//        double gunmotorPower = Range.clip(opMode.gamepad1.right_trigger, -1, 1);
//        double gunmotorPowerL = gunmotorPower;


        double armpower = 0;


//
//! -0.65, -0.4 0.5, 0.4 FIX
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
        }else {
            powersub.intakeidle();
        }
//        if (opMode.gamepad1.dpad_up) {
//            shootersub.shootlock(cluster.getRange());
//        }
        if (opMode.gamepad2.dpad_down) {
            shootersub.shootunlock();
            shootersub.shootlock(280);
        }
        if (opMode.gamepad2.dpad_left) {
            shootersub.shootunlock();
            shootersub.shootlock(180.0);
        }
        if (opMode.gamepad2.dpad_right) {
            shootersub.shootunlock();
            shootersub.shootlock(350.0);
        }
        if (opMode.gamepad2.a) {
            shootersub.shootunlock();
            shootersub.shootlock(90.0);
        }
        if (opMode.gamepad2.x) {
            servos.setVertBOTTOM();
        }


//        if (opMode.gamepad1.left_stick_button){
//            shootersub.setVert(-0.5);
//        }else if (opMode.gamepad1.right_stick_button){
//            shootersub.setVert(0.5);
//        }


        if (opMode.gamepad2.y) {
            servos.setVertTOP();
        }
//        if (opMode.gamepad1.b) { // Hold button to auto-aim
//
//            // Check if the camera actually sees the tag right now
//            if (cluster.isTagDetected()) {
//
//                // Get the horizontal offset (you must add this method to your Cluster class)
//                if (cluster.getDistance() > 5) {
//                    double newupTarget = cluster.getDistance() + 100;
//                    shootersub.uplock(newupTarget);
//                }
//
//                // Calculate the new absolute target: Current Position + Offset
//
//                // Command the PIDF to hold this new position
//
//            } else {
//                // Optional: If it loses sight of the tag, stay where it is,
//                // or return to a default center position (e.g., 0.0)
//                shootersub.uplock(100.0);
//            }
//        }
        if (opMode.gamepad2.dpad_up) {
            aimbot = true;
        }
        // 2. Unified Aimbot Loop using Alliance Filtering + RoadRunner Parallel Tracking
        if (aimbot) {
            if (parallelTurretAction != null) {
                parallelTurretAction.step();
            }
        }


        frontLeftMotor.setPower(frontLeftPower);
        backLeftMotor.setPower(backLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backRightMotor.setPower(backRightPower);

        //if (imc.hasMovedOnInit()){
        //  shootersub.update();

        //}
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


//        Scribe.getInstance().logData(angle);
        if (angle != 0 && Math.abs(angle) > 20) {
            Action t = Turn(Math.toRadians(angle));


            if (runningaction != null) {
//                runningaction.preview(p.fieldOverlay());
                Actions.runBlocking(runningaction);
                runningaction = null;
//                runningaction.run(p);
//                if (!runningaction.run(p)) {
//                    Scribe.getInstance().logData("true");
//                    runningaction = null;
//                }

            } else {
                runningaction = t;
            }
            dash.sendTelemetryPacket(p);
        }
    }

    /**
     * RoadRunner Action that tracks the Hive using the Limelight when visible, falls back
     * to RoadRunner odometry when blind or driving under the Hive to the opposite side,
     * and wraps/clamps turret targets so the turret never twists past its physical wire limits.
     */
    public class TurretTrackAction implements Action {
        private final MecanumDrive rrDrive;
        private final ElapsedTime loopTimer = new ElapsedTime();

        private boolean hasAnchor = false;
        private double anchoredTurretPos = 0.0;
        private double anchoredAngleToHiveDeg = 0.0;
        private double anchoredHiveCenterX = 0.0;
        private double anchoredHiveCenterY = 0.0;
        private double initialApproachDirX = 1.0;
        private double lastEntryAngle = 0.0;

        private double prevHeadingDeg = 0.0;
        private boolean firstLoop = true;

        public TurretTrackAction(MecanumDrive rrDrive) {
            this.rrDrive = rrDrive;
        }

        public void resetAnchor() {
            hasAnchor = false;
        }

        public void flipToOppositeHiveSide() {
            initialApproachDirX = -initialApproachDirX;
        }

        private double normalizeDeg(double deg) {
            while (deg > 180.0) deg -= 360.0;
            while (deg <= -180.0) deg += 360.0;
            return deg;
        }

        /**
         * Wraps the target by +/- 1 full turret rotation if it crosses a wire limit,
         * then hard-clamps to [TURRET_MIN_POS, TURRET_MAX_POS].
         */
        private double getSafeTurretTarget(double target) {
            // 1. If target exceeds max limit, wrap -360 deg the other way if it lands inside bounds
            while (target > TURRET_MAX_POS && (target - TURRET_FULL_ROTATION) >= TURRET_MIN_POS) {
                target -= TURRET_FULL_ROTATION;
            }
            // 2. If target drops below min limit, wrap +360 deg the other way if it lands inside bounds
            while (target < TURRET_MIN_POS && (target + TURRET_FULL_ROTATION) <= TURRET_MAX_POS) {
                target += TURRET_FULL_ROTATION;
            }
            // 3. Hard clamp so the turret can never over-rotate its wires
            return Math.max(TURRET_MIN_POS, Math.min(target, TURRET_MAX_POS));
        }

        // Converts Limelight telemetry distance (80 to 110 in) to true physical floor distance (20 to 95 in)
        private double limelightToPhysicalCenterDist(double llDist) {
            double clamped = Math.max(80.0, Math.min(llDist, 115.0));
            return 20.0 + ((clamped - 80.0) / 30.0) * 75.0;
        }

        // Converts physical floor distance back to Limelight distance scale (80 to 110 in) for PowerSUB
        private double physicalToLimelightDist(double physDist) {
            return Math.max(80.0, 80.0 + ((physDist - 20.0) / 75.0) * 30.0);
        }

        // Called automatically inside dobulk() when aimbot is true
        public void step() {
            if (rrDrive != null) {
                rrDrive.localizer.update();
                Pose2d pose = rrDrive.localizer.getPose();

                double posX = pose.position.x;
                double posY = pose.position.y;
                double robotHeadingDeg = Math.toDegrees(pose.heading.toDouble());

                double dt = loopTimer.seconds();
                loopTimer.reset();
                if (firstLoop || dt <= 0.0001) {
                    prevHeadingDeg = robotHeadingDeg;
                    firstLoop = false;
                    dt = 0.02;
                }
                double headingRateDegPerSec = normalizeDeg(robotHeadingDeg - prevHeadingDeg) / dt;
                prevHeadingDeg = robotHeadingDeg;

                double currentDist = 0.0;
                double entryAngle = 0.0;

                if (cluster.isAllianceTagDetected(isRedAlliance)) {
                    // A. Camera sees the tags: lock with velocity feedforward + wire-safe wrap/clamp
                    double tagBearing = cluster.getAllianceBearing(isRedAlliance);
                    double latencyLeadDeg = headingRateDegPerSec * CAMERA_LATENCY_SEC * TURRET_SIGN;
                    double totalBearingError = tagBearing + latencyLeadDeg;

                    if (Math.abs(totalBearingError) > 0.0) {
                        double rawTarget = shootersub.getcurrentPosition() - (totalBearingError * TURRET_TICKS_PER_DEG);
                        double safeTarget = getSafeTurretTarget(rawTarget);
                        shootersub.shootlock(safeTarget);
                    }

                    currentDist = cluster.getAllianceDistance(isRedAlliance);
                    entryAngle = cluster.getAllianceEntryAngle(isRedAlliance);
                    lastEntryAngle = entryAngle;

                    // Project physical center of the Hive so driving under it flips at the true center
                    double physDistToCenter = limelightToPhysicalCenterDist(currentDist);
                    double fieldAngleToHiveRad = Math.toRadians(robotHeadingDeg + tagBearing);

                    anchoredHiveCenterX = posX + physDistToCenter * Math.cos(fieldAngleToHiveRad);
                    anchoredHiveCenterY = posY + physDistToCenter * Math.sin(fieldAngleToHiveRad);

                    initialApproachDirX = Math.signum(posX - anchoredHiveCenterX);
                    if (initialApproachDirX == 0) initialApproachDirX = 1.0;

                    anchoredAngleToHiveDeg = normalizeDeg(
                            Math.toDegrees(Math.atan2(anchoredHiveCenterY - posY, anchoredHiveCenterX - posX)) - robotHeadingDeg
                    );
                    anchoredTurretPos = getSafeTurretTarget(
                            shootersub.getcurrentPosition() - (tagBearing * TURRET_TICKS_PER_DEG)
                    );
                    hasAnchor = true;
                } else if (hasAnchor) {
                    // B. Camera is blind (e.g., driving under the Hive to the unseen opposite side)
                    double currentSideDirX = Math.signum(posX - anchoredHiveCenterX);
                    boolean crossedUnderHive = (currentSideDirX != 0 && currentSideDirX != initialApproachDirX);

                    double faceOffset = crossedUnderHive
                            ? (-initialApproachDirX * HIVE_FACE_OFFSET_IN)
                            : (initialApproachDirX * HIVE_FACE_OFFSET_IN);

                    double targetFaceX = anchoredHiveCenterX + faceOffset;
                    double targetFaceY = anchoredHiveCenterY;

                    double dx = targetFaceX - posX;
                    double dy = targetFaceY - posY;

                    double physDistToCenter = Math.hypot(anchoredHiveCenterX - posX, anchoredHiveCenterY - posY);
                    currentDist = physicalToLimelightDist(physDistToCenter);
                    entryAngle = Math.toDegrees(Math.atan2(Math.abs(dy), Math.abs(dx)));

                    double currentAngleToHiveDeg = normalizeDeg(
                            Math.toDegrees(Math.atan2(dy, dx)) - robotHeadingDeg
                    );
                    double deltaAngleDeg = normalizeDeg(currentAngleToHiveDeg - anchoredAngleToHiveDeg);

                    // Wrap and clamp blindTurretTarget so swinging 180 deg never twists past wire stops
                    double rawBlindTarget = anchoredTurretPos - (deltaAngleDeg * TURRET_TICKS_PER_DEG * TURRET_SIGN);
                    double safeBlindTarget = getSafeTurretTarget(rawBlindTarget);
                    shootersub.shootlock(safeBlindTarget);
                }

                // C. Hood Servo & Flywheel Scaling
                if (currentDist > 0) {
                    if (currentDist < 90) {
                        servos.setVertMID();
                    } else {
                        servos.setVertBOTTOM();
                    }

                    if (opMode.gamepad2.right_trigger > 0) {
                        powersub.setPowerByDistance(currentDist, entryAngle);
                    } else {
                        powersub.gunidle();
                    }
                }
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
