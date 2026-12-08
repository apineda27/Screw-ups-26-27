package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.auton;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Arrays;
import java.util.List;

public class UPoses {
    public final Pose startU,shootU,grabSide1,grabSide2,grabMid1,grabMid2,parkU,parkCU;

    public UPoses(boolean mirror) {
        PoseFactory poseFactory = PoseFactory.degrees();
        if (mirror) {
            poseFactory = poseFactory.mirrorX(70.75).mirrorY(70.75);
        }

        startU = poseFactory.of(56, 9.5, 90);
        shootU = poseFactory.of(56, 9.5, 90);
        grabSide1 = poseFactory.of(10,30,270);
        grabSide2 = poseFactory.of(10,10,270);
        grabMid1 = poseFactory.of(28,62,270);
        grabMid2 = poseFactory.of(10,62,270);
        parkU = poseFactory.of(14, 92, 90);
        parkCU = poseFactory.of(13, 56, 90);
    }

    public Path shoot() {
        return line(startU, shootU).linear(startU, shootU);
    }
    public Path grabSide1() {
        return line(shootU, grabSide1).linear(shootU, grabSide1);
    }
    public Path grabSide2() {
        return line(grabSide1, grabSide2).linear(grabSide1, grabSide2);
    }
    public Path grabSide3() {
        return line(grabSide2, grabSide1).linear(grabSide2, grabSide1);
    }
    public Path shoot2() {
        return line(grabSide1, shootU).linear(grabSide1, shootU);
    }
    public Path shoot3() {
        return line(startU, shootU).linear(startU, shootU);
    }
    public Path park() {
        return curve(shootU, parkCU, parkU).linear(shootU, parkU);
    }
    public List<Path> paths() {
        return Arrays.asList(
                park(),
                shoot(),
                shoot2(),
                shoot3(),
                grabSide1(),
                grabSide2(),
                grabSide3()
        );
    }

}
