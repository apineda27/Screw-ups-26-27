package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;


public class Robot {

    public final IntakeTransfer intake;
    public final Shooter shooter;

    public Robot(HardwareMap hardwareMap) {

        shooter = new Shooter(hardwareMap);
        intake = new IntakeTransfer(hardwareMap);

    }



}