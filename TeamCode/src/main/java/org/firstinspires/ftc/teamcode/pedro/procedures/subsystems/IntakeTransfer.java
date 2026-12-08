package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class IntakeTransfer {

    private static final double LAUNCH_INTAKE_POWER = 0.4;
    private static final double LAUNCH_TRANSFER_POWER = -0.4;
    private static final double TRANSFER_PULSE_ON_SEC = 0.15;
    private static final double TRANSFER_PULSE_OFF_SEC = 0.75;

    private static final double LAUNCH2_INTAKE_POWER = 0.4;
    private static final double LAUNCH2_TRANSFER_POWER = -0.5;
    private static final double TRANSFER_PULSE2_ON_SEC = 0.15;
    private static final double TRANSFER_PULSE2_OFF_SEC = 0.9;

    private final DcMotor intake;
    private final DcMotor transfer;

    public IntakeTransfer(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    public Command launch() {
        return Command.build()
                .setStart(this::setLaunchPower)
                .setEnd(endCondition -> stop())
                .requiring(this);
    }

    /** Intake continuous; transfer pulses so the shooter can recover. */
    public Command launchPulsed() {
        return pulsedLaunch(
                LAUNCH_INTAKE_POWER,
                LAUNCH_TRANSFER_POWER,
                TRANSFER_PULSE_ON_SEC,
                TRANSFER_PULSE_OFF_SEC);
    }

    /** Same as launchPulsed, but with separate power/timing variables. */
    public Command launchPulse2() {
        return pulsedLaunch(
                LAUNCH2_INTAKE_POWER,
                LAUNCH2_TRANSFER_POWER,
                TRANSFER_PULSE2_ON_SEC,
                TRANSFER_PULSE2_OFF_SEC);
    }

    private Command pulsedLaunch(
            double intakePower,
            double transferPower,
            double pulseOnSec,
            double pulseOffSec) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] transferOn = {true};
        double[] lastToggleSec = {0.0};

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    transferOn[0] = true;
                    lastToggleSec[0] = 0.0;
                    intake.setPower(intakePower);
                    transfer.setPower(transferPower);
                })
                .setExecute(() -> {
                    double duration = transferOn[0] ? pulseOnSec : pulseOffSec;
                    if (timer.seconds() - lastToggleSec[0] >= duration) {
                        transferOn[0] = !transferOn[0];
                        lastToggleSec[0] = timer.seconds();
                    }
                    intake.setPower(intakePower);
                    transfer.setPower(transferOn[0] ? transferPower : 0.0);
                })
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
    public Command grab() {
        return Command.build()
                .setStart(this::setGrabPower)
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
    public void setLaunchPower() {
        intake.setPower(0.4);
        transfer.setPower(-0.4);
    }
    public void setGrabPower() {
        intake.setPower(0.4);
        transfer.setPower(0.0);
    }
    public void stop() {
        intake.setPower(0.0);
        transfer.setPower(0.0);
    }
}
