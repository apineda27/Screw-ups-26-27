package org.firstinspires.ftc.teamcode.pedro.procedures.tele;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

@TeleOp(name = "Basic Tele", group = "Tele")
public class BasicTele extends LinearOpMode {

    private static final double INTAKE_POWER = 1;
    private static final double TRANSFER_POWER = 0.6;
    private static final double SHOOTER_POWER_STEP = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.05;
    private static final double TRANSFER_PULSE_ON_SEC = 0.15;
    private static final double TRANSFER_PULSE_OFF_SEC = 0.9;
    private static final double INTAKE_OFF_REVERSE_SEC = 0.3;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private DcMotor frontLeft;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor backRight;
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx shooter;

    private double shooterPower = 1;
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;
    private boolean transferPulseOn = true;
    private double lastTransferPulseTime = 0;
    private boolean bWasHeld = false;
    private boolean intakeWasForward = false;
    private double intakeOffReverseUntil = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        frontLeft = hardwareMap.dcMotor.get("frontL");
        backLeft = hardwareMap.dcMotor.get("backL");
        frontRight = hardwareMap.dcMotor.get("frontR");
        backRight = hardwareMap.dcMotor.get("backR");
        intake = hardwareMap.dcMotor.get("intake");
        transfer = hardwareMap.dcMotor.get("transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        // Left side reversed to match chassis mounting / Pedro Constants / ftc-sim.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            drive(gamepad1);
            runMechanisms(gamepad1);

            telemetry.addData("Shooter power", shooterPower);
            telemetry.addData("Transfer", transfer.getPower());
            telemetry.addData("Shooter", shooter.getPower());
            telemetry.addData("Intake", intake.getPower());
            telemetry.addData("Shooter RPM", getShooterRpm());
            telemetry.update();
        }
    }

    private double getShooterRpm() {
        return (shooter.getVelocity() * 60.0) / SHOOTER_TICKS_PER_REV;
    }

    private void drive(Gamepad gamepad) {
        // Left stick: forward/back (y) and strafe (x). Right stick: rotate (x).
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

        // Dpad up/down tunes shooter power in steps (clamped 0–1).
        if (dpadUp && !dpadUpWasPressed) {
            shooterPower = Math.min(1.0, shooterPower + SHOOTER_POWER_STEP);
        }
        if (dpadDown && !dpadDownWasPressed) {
            shooterPower = Math.max(0.0, shooterPower - SHOOTER_POWER_STEP);
        }
        dpadUpWasPressed = dpadUp;
        dpadDownWasPressed = dpadDown;

        boolean intakeForward = gamepad.left_trigger > TRIGGER_THRESHOLD;
        boolean intakeReverse = gamepad.right_trigger > TRIGGER_THRESHOLD;

        // When LT intake releases, reverse transfer + shooter briefly to clear jams.
        if (intakeWasForward && !intakeForward) {
            intakeOffReverseUntil = getRuntime() + INTAKE_OFF_REVERSE_SEC;
        }
        if (intakeForward) {
            intakeOffReverseUntil = 0;
        }
        intakeWasForward = intakeForward;
        boolean intakeOffReversing = getRuntime() < intakeOffReverseUntil;

        if (intakeForward) {
            intake.setPower(INTAKE_POWER);
        } else if (intakeReverse) {
            intake.setPower(-INTAKE_POWER);
        } else {
            intake.setPower(0);
        }

        if (intakeOffReversing) {
            shooter.setPower(-(0.8*shooterPower));
        } else if (gamepad.right_bumper) {
            shooter.setPower(shooterPower);
        } else if (gamepad.left_bumper) {
            shooter.setPower(-shooterPower);
        } else {
            shooter.setPower(0);
        }

        // Transfer follows intake; B pulses while shooting so the flywheel can recover.
        boolean shooterForward = gamepad.right_bumper;
        boolean feedTransfer = gamepad.b;

        if (intakeOffReversing) {
            transfer.setPower(-(0.5*TRANSFER_POWER));
            bWasHeld = false;
        } else if (intakeForward) {
            transfer.setPower(TRANSFER_POWER);
            bWasHeld = false;
        } else if (intakeReverse) {
            transfer.setPower(-TRANSFER_POWER);
            bWasHeld = false;
        } else if (feedTransfer && shooterForward) {
            if (!bWasHeld) {
                transferPulseOn = true;
                lastTransferPulseTime = getRuntime();
            }
            double pulseDuration = transferPulseOn ? TRANSFER_PULSE_ON_SEC : TRANSFER_PULSE_OFF_SEC;
            if (getRuntime() - lastTransferPulseTime >= pulseDuration) {
                transferPulseOn = !transferPulseOn;
                lastTransferPulseTime = getRuntime();
            }
            transfer.setPower(transferPulseOn ? TRANSFER_POWER : 0);
            bWasHeld = true;
        } else if (feedTransfer) {
            transfer.setPower(TRANSFER_POWER);
            bWasHeld = true;
        } else if (gamepad.x) {
            transfer.setPower(-(0.5 * TRANSFER_POWER));
            bWasHeld = false;
        } else {
            transfer.setPower(0);
            bWasHeld = false;
        }
    }
}
