package org.firstinspires.ftc.teamcode.AUTONOMOUS;

import static org.firstinspires.ftc.teamcode.HARDWARES.HARDWARECONFIG.currentpose;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.HARDWARES.AUTOHARDWARE;


@Autonomous
public class BLUE2bot extends LinearOpMode {
    AUTOHARDWARE robot = null;
    ///
    ///
    ///
    ///
    ///
    ///
    ///THIS FILE IS ONLY FOR TESTING AUTONOMOUS OUT NO AUTO RUNS ARE TO BE STORED HERE!!!!!!!!!
    ///
    ///
    ///
    ///
    ///
    @Override//
    public void runOpMode() throws InterruptedException {
        robot = new AUTOHARDWARE(this, hardwareMap, new Pose2d(70, -14, Math.toRadians(90)));
        waitForStart();
        if (opModeIsActive()){
            robot.BLUE2bot();

            blackboard.put(currentpose,robot.drive.localizer.getPose());
        }
    }
}

