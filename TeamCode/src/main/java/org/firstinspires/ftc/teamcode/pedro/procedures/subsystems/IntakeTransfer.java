package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IntakeTransfer {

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
