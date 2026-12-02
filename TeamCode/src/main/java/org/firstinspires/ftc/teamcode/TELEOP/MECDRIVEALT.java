package org.firstinspires.ftc.teamcode.TELEOP;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.HARDWARES.HARDWARECONFIG;

@TeleOp
public class MECDRIVEALT    extends LinearOpMode {
    HARDWARECONFIG robot = null;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new HARDWARECONFIG(this, hardwareMap, false);
        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            robot.dobulkalt();
        }
    }
}
