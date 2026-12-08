package org.firstinspires.ftc.teamcode.pedro.procedures.auton;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.procedures.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.Robot;
import org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.auton.UPoses;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "T1Full")
public class OneTipFull extends OpMode {

    private Robot robot;
    private Follower follower;
    private final UPoses p = new UPoses(false);

    private Command shoot() {
        return race(
                robot.shooter.runPower(1),
                sequential(
                        waitMs(4000),
                        race(robot.intake.launchPulsed(), waitMs(4000))
                )
        );
    }

    private Command autoRoutine() {
        return sequential(
                shoot(),
                follow(follower, p.park())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(p.startU);
        follower.update();
        robot = new Robot(hardwareMap);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}