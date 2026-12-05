package org.firstinspires.ftc.teamcode.pedro.procedures.tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.Shooter;

@Config
@TeleOp(name = "Test Tele", group = "Test")
public class BasicTele extends LinearOpMode {

    public static double TARGET_RPM = Shooter.SHOOT_RPM;

    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 0.4;
    private static final double SHOOTER_RPM_STEP = 50.0;
    private static final double TRIGGER_THRESHOLD = 0.05;

    private DcMotor frontLeft;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor backRight;
    private DcMotor intake;
    private DcMotor transfer;
    private Shooter shooter;

    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        frontLeft = hardwareMap.dcMotor.get("frontL");
        backLeft = hardwareMap.dcMotor.get("backL");
        frontRight = hardwareMap.dcMotor.get("frontR");
        backRight = hardwareMap.dcMotor.get("backR");
        intake = hardwareMap.dcMotor.get("intake");
        transfer = hardwareMap.dcMotor.get("transfer");
        shooter = new Shooter(hardwareMap);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();
        if (isStopRequested()) return;

        shooter.start();

        while (opModeIsActive()) {
            drive(gamepad1);
            runMechanisms(gamepad1);

            telemetry.addData("Target RPM", TARGET_RPM);
            telemetry.addData("Actual RPM", shooter.getCurrentRPM());
            telemetry.addData("Flywheel ready", shooter.isReady());
            telemetry.addData("Boost", shooter.getActiveBoostState());
            telemetry.addData("Transfer", transfer.getPower());
            telemetry.addData("Intake", intake.getPower());
            telemetry.update();
        }
    }

    private void drive(Gamepad gamepad) {
        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x;
        double rx = gamepad.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);
    }

    private void runMechanisms(Gamepad gamepad) {
        boolean dpadUp = gamepad.dpad_up;
        boolean dpadDown = gamepad.dpad_down;

        if (dpadUp && !dpadUpWasPressed) {
            TARGET_RPM += SHOOTER_RPM_STEP;
        }
        if (dpadDown && !dpadDownWasPressed) {
            TARGET_RPM = Math.max(0.0, TARGET_RPM - SHOOTER_RPM_STEP);
        }
        dpadUpWasPressed = dpadUp;
        dpadDownWasPressed = dpadDown;

        boolean intakeForward = gamepad.left_trigger > TRIGGER_THRESHOLD;
        boolean intakeReverse = gamepad.right_trigger > TRIGGER_THRESHOLD;

        if (intakeForward) {
            intake.setPower(INTAKE_POWER);
        } else if (intakeReverse) {
            intake.setPower(-INTAKE_POWER);
        } else {
            intake.setPower(0);
        }

        // Right bumper: PIDF spool to target RPM. Left bumper: reverse unjam.
        if (gamepad.right_bumper) {
            shooter.update(TARGET_RPM, false, true);
        } else if (gamepad.left_bumper) {
            shooter.setPower(-0.5);
        } else {
            shooter.update(0, false, false);
        }

        // Transfer follows intake direction while intake runs; otherwise A/X hold.
        if (intakeForward) {
            transfer.setPower(TRANSFER_POWER);
        } else if (intakeReverse) {
            transfer.setPower(-TRANSFER_POWER);
        } else if (gamepad.a) {
            transfer.setPower(TRANSFER_POWER);
        } else if (gamepad.x) {
            transfer.setPower(-(0.5 * TRANSFER_POWER));
        } else {
            transfer.setPower(0);
        }
    }
}
