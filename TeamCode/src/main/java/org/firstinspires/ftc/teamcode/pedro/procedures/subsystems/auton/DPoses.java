package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems.auton;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Arrays;
import java.util.List;

public class DPoses {
    public final Pose startD,parkD;

    public DPoses(boolean mirror) {
        PoseFactory poseFactory = PoseFactory.degrees();
        if (mirror) {
            poseFactory = poseFactory.mirrorX(70.75).mirrorY(70.75);
        }


        startD = poseFactory.of(12, 132, 270);
        parkD = poseFactory.of(12, 120, 270);
    }

    public Path shoot() {
        return line(startD, parkD).linear(startD, parkD);
    }
    public Path park() {
        return line(startD, parkD).linear(startD, parkD);
    }
    public List<Path> paths() {
        return Arrays.asList(
                park(),
                shoot()

        );
    }

}