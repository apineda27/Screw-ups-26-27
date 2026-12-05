package org.firstinspires.ftc.teamcode.pedro.procedures.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Shooter Full Power", group = "Debug")
public class ShooterFullPower extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addData("Status", "Ready — Start to run shooter at power 1.0");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        shooter.setPower(1.0);

        while (opModeIsActive()) {
            double velocityTPS = shooter.getVelocity();
            double rpm = Math.abs(velocityTPS) * 60.0 / TICKS_PER_REV;

            telemetry.addData("Power", shooter.getPower());
            telemetry.addData("Velocity TPS", velocityTPS);
            telemetry.addData("RPM (abs)", rpm);
            telemetry.update();
        }

        shooter.setPower(0.0);
    }
}