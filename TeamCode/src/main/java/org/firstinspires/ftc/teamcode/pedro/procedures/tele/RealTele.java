package org.firstinspires.ftc.teamcode.pedro.procedures.tele;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.Shooter;

@TeleOp(name = "Comp Tele", group = "Tele")
public class RealTele extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.05;

    private DcMotor frontLeft;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor backRight;

    private IntakeTransfer intakeTransfer;
    private Shooter shooter;

    @Override
    public void runOpMode() throws InterruptedException {
        frontLeft = hardwareMap.dcMotor.get("frontL");
        backLeft = hardwareMap.dcMotor.get("backL");
        frontRight = hardwareMap.dcMotor.get("frontR");
        backRight = hardwareMap.dcMotor.get("backR");

        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);

        waitForStart();
        if (isStopRequested()) return;

        shooter.start();

        while (opModeIsActive()) {
            drive(gamepad1);
            runMechanisms(gamepad1);
        }
    }

    private void drive(Gamepad gamepad) {
        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x;
        double rx = gamepad.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);
    }

    private void runMechanisms(Gamepad gamepad) {
        boolean intakeForward = gamepad.left_trigger > TRIGGER_THRESHOLD;
        boolean intakeReverse = gamepad.right_trigger > TRIGGER_THRESHOLD;

        if (intakeForward) {
            intakeTransfer.setGrabPower();
        } else if (intakeReverse || gamepad.a) {
            intakeTransfer.setLaunchPower();
        } else {
            intakeTransfer.stop();
        }

        if (gamepad.right_bumper) {
            shooter.update(Shooter.SHOOT_RPM, false, true);
        } else {
            shooter.update(0, false, false);
        }
    }
}
