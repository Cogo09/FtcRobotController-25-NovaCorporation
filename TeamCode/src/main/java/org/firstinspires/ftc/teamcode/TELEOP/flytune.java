package org.firstinspires.ftc.teamcode.TELEOP;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.UTILITIES.FlyUTIL;


@TeleOp(name = "flytune")
public class flytune extends LinearOpMode {
    public DcMotorEx shooter;

    public enum Velocity {High, Low}

    private Velocity VelocityStateVar = Velocity.High;

    double currenttargetvelo = FlyUTIL.highvelo;


    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooterR");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(FlyUTIL.p, 0, 0, FlyUTIL.f);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        waitForStart();
        while (opModeIsActive()) {
            if (VelocityStateVar == Velocity.High && gamepad2.crossWasPressed()) {
                VelocityStateVar = Velocity.Low;
                currenttargetvelo = FlyUTIL.lowvelo;
            } else if (VelocityStateVar == Velocity.Low && gamepad2.crossWasPressed()) {
                VelocityStateVar = Velocity.High;
                currenttargetvelo = FlyUTIL.highvelo;
            }

            PIDFCoefficients pidfCoefficients2 = new PIDFCoefficients(FlyUTIL.p, 0, 0, FlyUTIL.f);
            shooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients2);
            shooter.setVelocity(currenttargetvelo);

            double currentVelo = shooter.getVelocity();
            telemetry.addData("targetvelo", currenttargetvelo);
            telemetry.addData("currentVelo", currentVelo);
            telemetry.addData("current Velo", currentVelo);
            telemetry.update();
        }
    }
}
